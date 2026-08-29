"""Minimal Gazebo Transport -> ROS 2 bridge for a single 2-D lidar.

Exists because Humble's binary ``ros-humble-ros-gz-bridge`` (0.244.x) is built
against Gazebo Fortress while this machine runs Harmonic. Rather than a source
build of ros_gz just to move one topic, we subscribe to gz-transport directly
with the ``gz.transport13`` Python bindings.

Gazebo delivers callbacks on its own thread, so the incoming scan is stashed
under a lock and republished from a ROS timer instead of being published from
the Gazebo thread.
"""

import math
import subprocess
import threading

import rclpy
from rclpy.node import Node as RosNode
from rclpy.qos import QoSProfile, ReliabilityPolicy, HistoryPolicy
from sensor_msgs.msg import LaserScan

try:
    from gz.transport13 import Node as GzNode
    from gz.msgs10.laserscan_pb2 import LaserScan as GzLaserScan
except ImportError as exc:  # pragma: no cover - environment problem, not logic
    raise SystemExit(
        "Gazebo Python bindings unavailable (%s).\n"
        "Expected gz.transport13 + gz.msgs10 from Gazebo Harmonic." % exc
    )


def discover_scan_topic(timeout=5.0):
    """Ask `gz topic -l` for something that looks like our lidar.

    The sensor in lidar_2d_v2 has no explicit <topic>, so Gazebo derives one
    from the scoped sensor name and it changes with the world and model
    instance. Discovering beats hardcoding.
    """
    try:
        out = subprocess.run(["gz", "topic", "-l"], capture_output=True,
                             text=True, timeout=timeout).stdout
    except (OSError, subprocess.SubprocessError):
        return None

    topics = [t.strip() for t in out.splitlines() if t.strip()]
    # Prefer a lidar scan that is not the "points" variant.
    ranked = [t for t in topics
              if t.endswith("/scan") and "lidar" in t.lower()]
    if not ranked:
        ranked = [t for t in topics if t.endswith("/scan")]
    return ranked[0] if ranked else None


class GzLidarBridge(RosNode):

    def __init__(self):
        super().__init__("gz_lidar_bridge")

        self.declare_parameter("gz_topic", "")
        self.declare_parameter("ros_topic", "/uav/scan")
        self.declare_parameter("frame_id", "lidar_link")
        self.declare_parameter("publish_rate", 30.0)

        gz_topic = self.get_parameter("gz_topic").value
        ros_topic = self.get_parameter("ros_topic").value
        self.frame_id = self.get_parameter("frame_id").value
        rate = float(self.get_parameter("publish_rate").value)

        if not gz_topic:
            gz_topic = discover_scan_topic()
            if not gz_topic:
                raise SystemExit(
                    "No Gazebo lidar topic found. Is the simulator running with "
                    "an x500_lidar_2d model? Otherwise pass gz_topic explicitly."
                )
            self.get_logger().info("Discovered lidar topic: %s" % gz_topic)

        self._lock = threading.Lock()
        self._latest = None
        self._count = 0

        qos = QoSProfile(depth=5, reliability=ReliabilityPolicy.BEST_EFFORT,
                         history=HistoryPolicy.KEEP_LAST)
        self._pub = self.create_publisher(LaserScan, ros_topic, qos)

        self._gz = GzNode()
        if not self._gz.subscribe(GzLaserScan, gz_topic, self._on_scan):
            raise SystemExit("Failed to subscribe to Gazebo topic %s" % gz_topic)

        self.create_timer(1.0 / rate, self._republish)
        self.create_timer(5.0, self._report)
        self.get_logger().info("Bridging %s -> %s" % (gz_topic, ros_topic))

    def _on_scan(self, msg):
        # Runs on a Gazebo thread.
        with self._lock:
            self._latest = msg
            self._count += 1

    def _republish(self):
        with self._lock:
            msg = self._latest
            self._latest = None
        if msg is None:
            return

        out = LaserScan()
        out.header.stamp = self.get_clock().now().to_msg()
        out.header.frame_id = self.frame_id
        out.angle_min = float(msg.angle_min)
        out.angle_max = float(msg.angle_max)
        count = int(msg.count) if msg.count else len(msg.ranges)
        if count > 1:
            out.angle_increment = (out.angle_max - out.angle_min) / (count - 1)
        else:
            out.angle_increment = float(msg.angle_step)
        out.time_increment = 0.0
        out.scan_time = 0.0
        out.range_min = float(msg.range_min)
        out.range_max = float(msg.range_max)
        # Gazebo reports out-of-range as +/-inf; ROS consumers expect that too,
        # so pass it through untouched rather than clamping.
        out.ranges = [float(r) for r in msg.ranges]
        out.intensities = [float(i) for i in msg.intensities]
        self._pub.publish(out)

    def _report(self):
        if self._count == 0:
            self.get_logger().warn("No lidar messages received from Gazebo yet.")
        else:
            self.get_logger().info("Lidar scans forwarded: %d" % self._count)


def main(argv=None):
    rclpy.init(args=argv)
    node = GzLidarBridge()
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
