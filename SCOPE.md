# Project Scope — Lidar Obstacle Navigation for PX4 UAV

## Objective

A quadrotor that flies autonomously from a start pose to a goal position in a
known-bounded world, using a 2-D lidar to detect and steer around obstacles it
was not told about in advance. Simulated in PX4 SITL + Gazebo Harmonic,
controlled from ROS 2 Humble over uXRCE-DDS.

The deliverable is the **guidance layer**. Attitude/rate control stays with PX4;
we command velocity setpoints in offboard mode.

## In scope

| Area | Decision |
|---|---|
| Airframe | `gz_x500_lidar_2d` (PX4 airframe `4013`) — stock, no custom model |
| Sensor | `lidar_2d_v2`: 1080 beams, ±135° (270° FOV), 0.1–30 m, 30 Hz, σ=0.001 m |
| World | `walls.sdf` (ships with PX4); `forest.sdf` as a harder second case |
| Flight regime | Constant-altitude 2-D navigation. Fixed cruise height, no vertical avoidance |
| Control mode | PX4 offboard, velocity XY + position Z, yaw slaved to travel direction |
| Algorithm | Vector Field Histogram (VFH-style) reactive avoidance |
| Interface | uXRCE-DDS (`px4_msgs`) for flight data; custom Python bridge for lidar |

## Explicitly out of scope (for now)

- **3-D / vertical avoidance** — the 2-D lidar sees one horizontal plane only.
  Anything below or above that plane is invisible. Flying over obstacles needs a
  depth camera (`x500_depth`) and is a later phase.
- **Mapping / SLAM.** This is purely reactive: no persistent occupancy grid, no
  global planner. Consequence is stated under Known limitations.
- **`ros_gz` bridge.** Humble's binary `ros-humble-ros-gz-bridge` (0.244.x) targets
  Gazebo **Fortress**, but this system runs **Harmonic**. Rather than a source
  build, `gz_lidar_bridge.py` subscribes to Gazebo Transport directly via the
  `gz.transport13` Python bindings and republishes `sensor_msgs/LaserScan`.
  ~100 lines, no version conflict, one less thing to maintain.
- Hardware deployment, wind/failure injection, multi-vehicle.

## Architecture

```
Gazebo Harmonic                    ROS 2 Humble                     PX4 SITL
─────────────────                  ────────────────                 ─────────
lidar_2d_v2 sensor
   │ gz-transport (protobuf)
   ▼
gz_lidar_bridge  ──► /uav/scan (sensor_msgs/LaserScan)
                            │
                            ▼
                     offboard_navigator ──► /fmu/in/trajectory_setpoint
                            ▲                /fmu/in/offboard_control_mode
                            │                /fmu/in/vehicle_command
                            └──────────────  /fmu/out/vehicle_local_position_v1
                                             /fmu/out/vehicle_status_v4
                                                     │ uXRCE-DDS :8888
                                                     ▼
                                              MicroXRCEAgent
```

## Frame conventions (the usual source of sign bugs)

- **Lidar** is FLU: beam angle `θ` measured from nose, **positive = left / CCW**.
- **PX4** is NED: `x`=North, `y`=East, `z`=Down; heading `ψ` from North toward East.
- Therefore: `world_bearing = heading − θ_lidar` and `θ_lidar = heading − bearing`.
  Both directions are implemented in `vfh.py` / `offboard_navigator.py` and
  covered by unit tests.
- Altitude is **negative z**. Cruise at 3 m means `position[2] = −3.0`.

## Phases

1. **Plumbing** — bridge publishes `/uav/scan`; navigator arms, takes off, holds. *(this commit)*
2. **Reactive avoidance** — VFH steering toward a goal in `walls.sdf`. *(this commit)*
3. **Tuning** — clearance, speed schedule, cost weights against repeatable runs.
4. **Evaluation** — success rate, min clearance, path length vs. straight line, time-to-goal.
5. **Later** — global planner over a local map to fix the limitation below; 3-D sensing.

## Known limitations (by design, not defects)

- **Local minima.** A purely reactive planner can stall in a deep concave
  obstacle (U-shaped trap) because it has no memory. Mitigated by a
  progress watchdog that triggers an escape turn; solved properly only by
  Phase 5's global planner.
- **Rear blind arc.** 270° FOV leaves ±45° behind the vehicle unsensed, so the
  navigator never commands motion into that arc.
- **Thin//transparent geometry** below lidar height is invisible.

## Success criteria for Phase 2

- Reaches a goal ≥15 m away in `walls.sdf` without collision, 8 runs out of 10.
- Maintains ≥0.6 m minimum clearance from any obstacle surface.
- No offboard-mode dropouts (setpoint stream never gaps >100 ms).
