"""PX4 offboard navigator: fly to a goal while steering around lidar obstacles.

State machine:

    WAIT  -> position estimate valid, scans arriving
    ARM   -> stream setpoints, request offboard, arm
    CLIMB -> position setpoint at cruise altitude over the start point
    NAV   -> VFH velocity control toward the goal
    DONE  -> hold, then land
    ABORT -> safety envelope violated; land in place

Setpoints stream at 20 Hz in every state. PX4 drops out of offboard if the
stream gaps for ~0.5 s, so the timer publishes unconditionally and the state
machine only decides *what* to send.
"""

import math

import rclpy
from rclpy.node import Node
from rclpy.qos import QoSProfile, ReliabilityPolicy, DurabilityPolicy, HistoryPolicy
from sensor_msgs.msg import LaserScan
from px4_msgs.msg import (
    OffboardControlMode,
    TrajectorySetpoint,
    VehicleCommand,
    VehicleLocalPosition,
    VehicleStatus,
)

from uav_obstacle_nav.vfh import (
    VfhParams,
    bearing_to_lidar_angle,
    compute_steering,
    lidar_angle_to_bearing,
    wrap_pi,
)

WAIT, ARM, CLIMB, NAV, DONE, LAND, ABORT = (
    "WAIT", "ARM", "CLIMB", "NAV", "DONE", "LAND", "ABORT")

# PX4 custom mode pair for offboard, used with VEHICLE_CMD_DO_SET_MODE.
PX4_CUSTOM_MAIN_MODE_OFFBOARD = 6.0


class OffboardNavigator(Node):

    def __init__(self):
        super().__init__("offboard_navigator")
        p = self.declare_parameter

        p("goal_x", 18.0)              # NED north, metres from origin
        p("goal_y", 0.0)               # NED east
        p("cruise_altitude", 3.0)      # metres above start (published as -z)
        p("goal_tolerance", 1.5)
        p("control_rate", 20.0)
        p("yaw_slew_rate", 1.2)        # rad/s cap on commanded yaw change
        p("max_radius", 60.0)          # geofence from origin
        p("mission_timeout", 240.0)
        p("scan_timeout", 1.0)         # treat lidar as failed after this gap
        p("stuck_speed", 0.15)         # below this counts as not progressing
        p("stuck_time", 6.0)           # ... for this long => escape turn
        p("escape_time", 2.5)
        # VFH tunables, mirrored from VfhParams so they are launch-file visible.
        p("robot_radius", 0.30)
        p("safety_margin", 0.55)
        p("max_detect_range", 8.0)
        p("repel_range", 3.5)
        p("w_repel", 1.1)
        p("v_max", 2.0)
        p("stop_range", 1.30)
        p("slow_range", 4.0)

        g = lambda n: self.get_parameter(n).value  # noqa: E731
        self.goal = (float(g("goal_x")), float(g("goal_y")))
        self.cruise_alt = float(g("cruise_altitude"))
        self.goal_tol = float(g("goal_tolerance"))
        self.rate = float(g("control_rate"))
        self.yaw_slew = float(g("yaw_slew_rate"))
        self.max_radius = float(g("max_radius"))
        self.mission_timeout = float(g("mission_timeout"))
        self.scan_timeout = float(g("scan_timeout"))
        self.stuck_speed = float(g("stuck_speed"))
        self.stuck_time = float(g("stuck_time"))
        self.escape_time = float(g("escape_time"))

        self.vfh = VfhParams(
            robot_radius=float(g("robot_radius")),
            safety_margin=float(g("safety_margin")),
            max_detect_range=float(g("max_detect_range")),
            v_max=float(g("v_max")),
            stop_range=float(g("stop_range")),
            slow_range=float(g("slow_range")),
            repel_range=float(g("repel_range")),
            w_repel=float(g("w_repel")),
        )

        px4_qos = QoSProfile(depth=5,
                             reliability=ReliabilityPolicy.BEST_EFFORT,
                             durability=DurabilityPolicy.TRANSIENT_LOCAL,
                             history=HistoryPolicy.KEEP_LAST)
        scan_qos = QoSProfile(depth=5,
                              reliability=ReliabilityPolicy.BEST_EFFORT,
                              history=HistoryPolicy.KEEP_LAST)

        self.pub_ocm = self.create_publisher(
            OffboardControlMode, "/fmu/in/offboard_control_mode", px4_qos)
        self.pub_sp = self.create_publisher(
            TrajectorySetpoint, "/fmu/in/trajectory_setpoint", px4_qos)
        self.pub_cmd = self.create_publisher(
            VehicleCommand, "/fmu/in/vehicle_command", px4_qos)

        self.create_subscription(VehicleLocalPosition,
                                 "/fmu/out/vehicle_local_position_v1",
                                 self._on_pos, px4_qos)
        self.create_subscription(VehicleStatus, "/fmu/out/vehicle_status_v4",
                                 self._on_status, px4_qos)
        self.create_subscription(LaserScan, "/uav/scan", self._on_scan, scan_qos)

        self.pos = None
        self.status = None
        self.scan = None
        self.scan_time = None
        self.start_xy = None

        self.state = WAIT
        self.ticks = 0
        self.state_ticks = 0
        self.mission_ticks = 0
        self.prev_steer = 0.0
        self.cmd_yaw = None
        self.slow_ticks = 0
        self.escape_ticks = 0
        self.escape_dir = 1.0
        self.min_clearance_seen = math.inf
        self.last_repel = 0.0

        self.create_timer(1.0 / self.rate, self._tick)
        self.create_timer(2.0, self._telemetry)
        self.get_logger().info(
            "Navigator up. Goal N=%.1f E=%.1f at %.1f m." %
            (self.goal[0], self.goal[1], self.cruise_alt))

    # ---------------- subscriptions ----------------

    def _on_pos(self, msg):
        self.pos = msg

    def _on_status(self, msg):
        self.status = msg

    def _on_scan(self, msg):
        self.scan = msg
        self.scan_time = self.get_clock().now()

    # ---------------- helpers ----------------

    def _now_s(self):
        return self.get_clock().now().nanoseconds / 1e9

    def _stamp(self):
        return int(self.get_clock().now().nanoseconds / 1000)

    def _send_cmd(self, command, p1=0.0, p2=0.0):
        msg = VehicleCommand()
        msg.timestamp = self._stamp()
        msg.command = command
        msg.param1 = p1
        msg.param2 = p2
        msg.target_system = 1
        msg.target_component = 1
        msg.source_system = 1
        msg.source_component = 1
        msg.from_external = True
        self.pub_cmd.publish(msg)

    def _publish_mode(self, velocity):
        m = OffboardControlMode()
        m.timestamp = self._stamp()
        # Z is always position-controlled (altitude hold); XY switches between
        # position (climb/hold) and velocity (navigation).
        m.position = True
        m.velocity = velocity
        m.acceleration = False
        m.attitude = False
        m.body_rate = False
        self.pub_ocm.publish(m)

    def _publish_position_sp(self, north, east, yaw):
        sp = TrajectorySetpoint()
        sp.timestamp = self._stamp()
        sp.position = [float(north), float(east), float(-self.cruise_alt)]
        sp.velocity = [math.nan] * 3
        sp.acceleration = [math.nan] * 3
        sp.jerk = [math.nan] * 3
        sp.yaw = float(yaw)
        sp.yawspeed = math.nan
        self.pub_sp.publish(sp)

    def _publish_velocity_sp(self, vn, ve, yaw):
        sp = TrajectorySetpoint()
        sp.timestamp = self._stamp()
        # NaN on x/y means "don't position-control these"; z stays a position
        # setpoint so the vehicle holds cruise altitude while translating.
        sp.position = [math.nan, math.nan, float(-self.cruise_alt)]
        sp.velocity = [float(vn), float(ve), math.nan]
        sp.acceleration = [math.nan] * 3
        sp.jerk = [math.nan] * 3
        sp.yaw = float(yaw)
        sp.yawspeed = math.nan
        self.pub_sp.publish(sp)

    def _slew_yaw(self, target):
        if self.cmd_yaw is None:
            self.cmd_yaw = target
            return self.cmd_yaw
        step = self.yaw_slew / self.rate
        err = float(wrap_pi(target - self.cmd_yaw))
        self.cmd_yaw = float(wrap_pi(self.cmd_yaw + max(-step, min(step, err))))
        return self.cmd_yaw

    def _goto(self, state):
        if state != self.state:
            self.get_logger().info("%s -> %s" % (self.state, state))
            self.state = state
            self.state_ticks = 0

    def _scan_fresh(self):
        if self.scan is None or self.scan_time is None:
            return False
        age = (self.get_clock().now() - self.scan_time).nanoseconds / 1e9
        return age <= self.scan_timeout

    def _dist_to_goal(self):
        return math.hypot(self.goal[0] - self.pos.x, self.goal[1] - self.pos.y)

    # ---------------- main loop ----------------

    def _tick(self):
        self.ticks += 1
        self.state_ticks += 1

        # Always keep the offboard stream alive.
        self._publish_mode(velocity=(self.state == NAV))

        if self.pos is None:
            self._publish_position_sp(0.0, 0.0, 0.0)
            return

        if self.state in (NAV, CLIMB):
            self.mission_ticks += 1
            if self.mission_ticks / self.rate > self.mission_timeout:
                self.get_logger().error("Mission timeout - aborting.")
                self._goto(ABORT)

        handler = {
            WAIT: self._do_wait,
            ARM: self._do_arm,
            CLIMB: self._do_climb,
            NAV: self._do_nav,
            DONE: self._do_done,
            LAND: self._do_land,
            ABORT: self._do_abort,
        }[self.state]
        handler()

    def _do_wait(self):
        self._publish_position_sp(self.pos.x, self.pos.y, self.pos.heading)
        if not (self.pos.xy_valid and self.pos.z_valid):
            return
        if not self._scan_fresh():
            if self.state_ticks % int(self.rate * 3) == 0:
                self.get_logger().warn("Waiting for /uav/scan ...")
            return
        self.start_xy = (self.pos.x, self.pos.y)
        self._goto(ARM)

    def _do_arm(self):
        self._publish_position_sp(self.start_xy[0], self.start_xy[1],
                                  self.pos.heading)
        # PX4 wants a live setpoint stream before it will accept offboard.
        if self.state_ticks < int(self.rate * 1.0):
            return
        if self.state_ticks == int(self.rate * 1.0):
            self._send_cmd(VehicleCommand.VEHICLE_CMD_DO_SET_MODE,
                           1.0, PX4_CUSTOM_MAIN_MODE_OFFBOARD)
            self._send_cmd(VehicleCommand.VEHICLE_CMD_COMPONENT_ARM_DISARM, 1.0)
            return

        if self.status is None:
            return
        armed = self.status.arming_state == VehicleStatus.ARMING_STATE_ARMED
        offboard = self.status.nav_state == VehicleStatus.NAVIGATION_STATE_OFFBOARD
        if armed and offboard:
            self._goto(CLIMB)
        elif self.state_ticks % int(self.rate * 2) == 0:
            # Retry; arming can be rejected while preflight checks settle.
            self._send_cmd(VehicleCommand.VEHICLE_CMD_DO_SET_MODE,
                           1.0, PX4_CUSTOM_MAIN_MODE_OFFBOARD)
            self._send_cmd(VehicleCommand.VEHICLE_CMD_COMPONENT_ARM_DISARM, 1.0)

    def _do_climb(self):
        goal_bearing = math.atan2(self.goal[1] - self.pos.y,
                                  self.goal[0] - self.pos.x)
        yaw = self._slew_yaw(goal_bearing)
        self._publish_position_sp(self.start_xy[0], self.start_xy[1], yaw)
        if abs(-self.pos.z - self.cruise_alt) < 0.35:
            self._goto(NAV)

    def _do_nav(self):
        if not self._check_safety():
            return
        if self._dist_to_goal() <= self.goal_tol:
            self._goto(DONE)
            return

        if not self._scan_fresh():
            self.get_logger().warn("Lidar stale - holding position.")
            self._publish_velocity_sp(0.0, 0.0, self.cmd_yaw or self.pos.heading)
            return

        scan = self.scan
        goal_bearing = math.atan2(self.goal[1] - self.pos.y,
                                  self.goal[0] - self.pos.x)
        goal_angle = bearing_to_lidar_angle(goal_bearing, self.pos.heading)

        res = compute_steering(scan.ranges, scan.angle_min,
                               scan.angle_increment, goal_angle,
                               self.vfh, self.prev_steer)
        self.min_clearance_seen = min(self.min_clearance_seen, res.min_range)
        self.last_repel = res.repel_strength

        if self.escape_ticks > 0:
            self._do_escape()
            return

        if not res.ok:
            self.get_logger().warn("Fully blocked - rotating to look for a gap.")
            self._begin_escape()
            return

        self.prev_steer = res.steer
        bearing = lidar_angle_to_bearing(res.steer, self.pos.heading)
        yaw = self._slew_yaw(bearing)

        speed = res.speed
        vn = speed * math.cos(bearing)
        ve = speed * math.sin(bearing)
        self._publish_velocity_sp(vn, ve, yaw)

        self._track_progress(speed)

    def _track_progress(self, commanded_speed):
        actual = math.hypot(self.pos.vx, self.pos.vy)
        if commanded_speed > self.stuck_speed and actual < self.stuck_speed:
            self.slow_ticks += 1
        else:
            self.slow_ticks = 0
        if self.slow_ticks / self.rate > self.stuck_time:
            self.get_logger().warn("No progress - escaping local minimum.")
            self._begin_escape()

    def _begin_escape(self):
        # Turn toward whichever side currently has more room.
        self.escape_ticks = int(self.escape_time * self.rate)
        self.slow_ticks = 0
        self.escape_dir = 1.0
        if self.scan is not None:
            n = len(self.scan.ranges)
            if n:
                half = n // 2
                left = [r for r in self.scan.ranges[half:] if math.isfinite(r)]
                right = [r for r in self.scan.ranges[:half] if math.isfinite(r)]
                if left and right and sum(right) / len(right) > sum(left) / len(left):
                    self.escape_dir = -1.0

    def _do_escape(self):
        self.escape_ticks -= 1
        target = float(wrap_pi((self.cmd_yaw or self.pos.heading)
                               + self.escape_dir * 0.9))
        yaw = self._slew_yaw(target)
        self._publish_velocity_sp(0.0, 0.0, yaw)
        if self.escape_ticks <= 0:
            self.prev_steer = 0.0

    def _check_safety(self):
        if math.hypot(self.pos.x, self.pos.y) > self.max_radius:
            self.get_logger().error("Geofence breached - aborting.")
            self._goto(ABORT)
            return False
        return True

    def _do_done(self):
        self._publish_position_sp(self.pos.x, self.pos.y,
                                  self.cmd_yaw or self.pos.heading)
        if self.state_ticks == 1:
            self.get_logger().info(
                "Goal reached. Closest approach this run: %.2f m."
                % self.min_clearance_seen)
        if self.state_ticks > int(self.rate * 3):
            self._goto(LAND)

    def _do_land(self):
        # Reached on success. PX4 flies the descent; we just stop commanding
        # translation and keep the stream alive until touchdown.
        if self.state_ticks == 1:
            self._send_cmd(VehicleCommand.VEHICLE_CMD_NAV_LAND)
            self.get_logger().info("Landing.")
        self._publish_position_sp(self.pos.x, self.pos.y,
                                  self.cmd_yaw or self.pos.heading)

    def _do_abort(self):
        # Reached on failure only: geofence breach, timeout, or lost estimate.
        if self.state_ticks == 1:
            self._send_cmd(VehicleCommand.VEHICLE_CMD_NAV_LAND)
            self.get_logger().error("Aborted - landing in place.")
        self._publish_position_sp(self.pos.x, self.pos.y,
                                  self.cmd_yaw or self.pos.heading)

    def _telemetry(self):
        if self.pos is None:
            self.get_logger().info("[%s] waiting for position" % self.state)
            return
        self.get_logger().info(
            "[%s] pos N%.1f E%.1f alt%.1f | goal %.1f m | closest %.2f m "
            "| repel %.2f" % (
                self.state, self.pos.x, self.pos.y, -self.pos.z,
                self._dist_to_goal() if self.pos else -1.0,
                self.min_clearance_seen, self.last_repel))


def main(argv=None):
    rclpy.init(args=argv)
    node = OffboardNavigator()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == "__main__":
    main()
