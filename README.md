# uav_obstacle_nav

Lidar-based reactive obstacle navigation for a PX4 quadrotor in Gazebo.

A ROS 2 node flies an x500 quadrotor from a start pose to a goal position while
steering around obstacles it was not told about in advance, using a 270° 2-D
lidar. Guidance only — attitude and rate control stay with PX4, driven through
offboard velocity setpoints.

Verified flying in PX4 SITL: reaches a goal 18 m away in the `walls` world,
avoids the obstacle en route, and lands autonomously.

## Stack

| Component | Version |
|---|---|
| ROS 2 | Humble |
| PX4-Autopilot | v1.18.0-beta1 |
| Gazebo | Harmonic (gz-sim 8) |
| Airframe | `gz_x500_lidar_2d` (PX4 `4013`) |
| Lidar | `lidar_2d_v2` — 1080 beams, ±135°, 0.1–30 m, 30 Hz |

## Nodes

**`gz_lidar_bridge`** — subscribes to Gazebo Transport directly via the
`gz.transport13` Python bindings and republishes `sensor_msgs/LaserScan` on
`/uav/scan`.

This deliberately replaces `ros_gz`. Humble's binary `ros-humble-ros-gz-bridge`
(0.244.x) is built against Gazebo **Fortress**, while this stack runs
**Harmonic** — so the packaged bridge is unusable and a source build would be
needed just to move one topic. Talking to gz-transport directly is ~100 lines
and has no version coupling.

**`offboard_navigator`** — the guidance loop. State machine:

```
WAIT -> ARM -> CLIMB -> NAV -> DONE -> LAND
                         |
                         +-> ABORT   (geofence / timeout / lost estimate)
```

Setpoints stream at 20 Hz in every state, because PX4 drops out of offboard if
the stream gaps for ~0.5 s. Publishes velocity in XY with position hold in Z,
so the vehicle translates while keeping cruise altitude.

## Steering

`vfh.py` implements Vector Field Histogram style avoidance, as pure functions
with no ROS or Gazebo imports — so the geometry is unit-testable without
starting a simulator.

1. Bin the scan into angular sectors.
2. Enlarge each return by `asin(clearance / range)`, the angular half-width the
   vehicle needs to pass it. This turns a point return into a no-go wedge and
   is what makes sub-clearance gaps get refused rather than attempted.
3. Score the surviving sectors against goal direction, continuity, and a mild
   preference for flying straight.
4. Scale speed by forward clearance, capped by proximity to anything in the
   FOV, with a hard stop inside `emergency_range`.

### Frame conventions

The usual source of sign bugs, so it lives in one place with tests on it:

- Lidar is **FLU** — beam angle measured from the nose, **positive = left**.
- PX4 is **NED** — heading measured from North toward East.

The two run in opposite senses, hence `world_bearing = heading − θ_lidar`.
See `bearing_to_lidar_angle()` / `lidar_angle_to_bearing()`.

Altitude is negative Z: cruising at 3 m means `position[2] = −3.0`.

## Build

Requires `px4_msgs` in the same workspace.

```bash
cd ~/ws_px4
colcon build --packages-select uav_obstacle_nav --symlink-install
```

## Test

The steering core needs no simulator:

```bash
cd ~/ws_px4/src/uav_obstacle_nav && python3 -m pytest test/ -q
```

## Run

Four processes. PX4 must be launched from an interactive terminal — its console
reprints its prompt in a tight loop if stdin is not a tty.

```bash
MicroXRCEAgent udp4 -p 8888
```

```bash
cd ~/PX4-Autopilot && PX4_GZ_WORLD=walls make px4_sitl gz_x500_lidar_2d
```

```bash
ros2 run uav_obstacle_nav gz_lidar_bridge
```

```bash
ros2 launch uav_obstacle_nav obstacle_nav.launch.py goal_x:=18.0 goal_y:=0.0
```

### PX4 parameters

SITL refuses to arm with no RC transmitter and no ground station. The airframe
needs these defaults (see `SCOPE.md`):

```
param set-default COM_RC_IN_MODE 4
param set-default NAV_RCL_ACT 0
param set-default NAV_DLL_ACT 0
param set-default COM_ARM_ODID 0
```

Diagnose arming refusals from `/fmu/out/failsafe_flags`, not the console.

## Status and known limitations

Phase 2 of `SCOPE.md` is complete: it flies, avoids, and lands reliably.

**Clearance tuning is unfinished.** Measured closest approach across
configurations ranged 0.58–1.10 m. Strong mid-range repulsion buys clearance
but can induce a potential-field limit cycle; weakening it removes the
oscillation and the clearance together. The intended fix is to restore full
mid-range repulsion and separately forbid negative goal-progress headings, so
repulsion shapes the path laterally without being able to reverse.

**No memory.** Purely reactive — no map, no global planner — so a deep concave
obstacle can trap it. A progress watchdog triggers an escape turn as a
mitigation, not a solution.

**2-D only.** The lidar sees one horizontal plane; obstacles above or below it
are invisible, and flying over something is not possible. That needs a depth
camera (`x500_depth`).

**Rear blind arc.** 270° FOV leaves ±45° behind the vehicle unsensed, so motion
is never commanded into that arc.
