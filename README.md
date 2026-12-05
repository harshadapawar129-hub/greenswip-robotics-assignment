# GreenSwip Robotics Assignment: ROS 2 Localization, Vision Control, Nav2

**Environment:** Ubuntu 24.04, ROS 2 Jazzy, RViz2. Vehicle: Ackermann, 0.8 m x 0.6 m, 1.2 m min turning radius.
**Demo video:** https://drive.google.com/drive/folders/1Fg69iujrmmb3FniqKwrRZzPQ9Z5Kervz?usp=drive_link  |  **AI workflow log:** [DEBUG_LOG.md](DEBUG_LOG.md)

## Results at a glance

| Module | Problem | Fix | Measured result |
|---|---|---|---|
| A: EKF / TF | `imu_link` not in TF tree; EKF yaw stuck near 0.03 rad while x/y moved on a circle | Static TF `base_link -> imu_link`; fuse velocities only (`vx`, `vyaw`) plus IMU yaw rate; `sensor_timeout` 0.01 -> 0.2 | `imu_link` resolves; yaw grows ~0.2 rad/s |
| B: Vision control | Starter computed the error but always published zero Twist | Deadband, P-steering, turn slowdown, `/manual_override`, watchdog | Watchdog stops at 0.419 s |
| C: Nav2 | Blank plugins, circular footprint | RPP + SmacPlannerHybrid + rectangular footprint; 3-waypoint commander with `/pause_nav` abort | Mid-run abort confirmed on commander, server and RViz |

## Run commands (each in its own terminal, after `source /opt/ros/jazzy/setup.bash`)

### Module A: localization
```bash
python3 mock_sensors.py
ros2 launch ./localization.launch.py
rviz2 -d localization.rviz            # Fixed Frame: odom
ros2 topic hz /odometry/filtered
ros2 run tf2_ros tf2_echo base_link imu_link
```

### Module B: vision control
```bash
python3 vision_control.py
ros2 topic echo /cmd_vel
ros2 topic pub --once /manual_override std_msgs/msg/Bool "{data: true}"    # immediate 0.0 / 0.0
ros2 topic pub --once /manual_override std_msgs/msg/Bool "{data: false}"   # resumes
# Let the 15 s video end: the watchdog stops the vehicle (logs "Watchdog fired").
```

### Module C: Nav2 mock mission
```bash
python3 mock_nav2_server.py
ros2 run tf2_ros static_transform_publisher --frame-id map --child-frame-id odom
rviz2          # Fixed Frame: map; add Polygon /local_costmap/published_footprint and MarkerArray /nav2_visual_markers
python3 nav2_commander_task.py
ros2 topic pub --once /pause_nav std_msgs/msg/Bool "{data: true}"          # aborts mid-run
```

## Module A: measured before vs. after

| | Before (`ekf_buggy.yaml`) | After (`ekf_fixed.yaml`) |
|---|---|---|
| EKF terminal warning | None at default or debug log level | None |
| `tf2_echo base_link imu_link` | `Invalid frame ID "imu_link" passed to canTransform argument source_frame - frame does not exist` | Translation `[0, 0, 0.100]` |
| `/odometry/filtered` rate | 30.00 Hz (min 0.033 s, max 0.034 s) | 20.00 Hz (min 0.050 s, max 0.051 s) |
| EKF yaw | ~0.03 rad, never follows motion | Grows ~0.2 rad/s |
| TF tree | `frames_before.pdf` (no `imu_link`) | `frames_after.pdf` |

Notes:
- **The rate went down on purpose.** The old 30 Hz was partly an artifact of `sensor_timeout: 0.01`, which made the filter publish a prediction every tick. With a sane timeout and a 30 Hz filter on 20 Hz sensors, I measured 19.8 Hz with 0.067 s gaps. Setting `frequency: 20.0` removed the gaps.
- **Likely cause of the yaw error (not proven in isolation):** the mock odometry never sets an orientation quaternion, and the buggy config fused odometry pose and yaw.
- **Trade-off:** with pose not fused, the EKF yaw starts at 0 at launch and is not aligned with the mock's own position circle. Over one lap in RViz the trail closed cleanly.

## Module B: design

- **Error:** `(cx - w/2) / (w/2)` from the green-target centroid, range -1..+1.
- **Deadband:** |error| < 0.05 (about 16 px) gives exactly 0.0 angular velocity. Measured: 120 consecutive `0.5, 0.0` samples with the target centered.
- **Steering:** `angular.z = -error`, low-pass filtered, clamped to 0.8 rad/s. Sign verified: target on the left gives positive `angular.z`.
- **Turn slowdown:** `linear = 0.5 * (1 - 0.7 * |angular| / 0.8)`, floor 10%. At full turn: 0.15 m/s.
- **Override:** True publishes an explicit zero Twist and blocks autonomous output until False. Verified: 126 zero samples, then autonomous control resumed (`module_b_override_evidence.txt`).
- **Watchdog:** checked every 0.02 s, timeout 0.4 s. The first version (0.5 s timeout) measured 0.519 s, which exceeded the requirement. The final measurement is **0.419 s** (`module_b_watchdog_evidence.txt`).

## Module C: design and assumptions

- **Controller:** Regulated Pure Pursuit, no reversing, no rotate-in-place (Ackermann).
- **Planner:** SmacPlannerHybrid, `DUBIN`, `minimum_turning_radius: 1.2`, `allow_unknown: false`.
- **Footprint:** `[[0.4,0.3],[0.4,-0.3],[-0.4,-0.3],[-0.4,0.3]]` replaces `robot_radius`. Assumption: 0.8 m along x, centered on the robot.
- **Commander:** `BasicNavigator.followWaypoints()` with 3 poses in `map`: (2,0), (4,3), (1,5). Watches `/pause_nav` and calls `cancelTask()` with a logged warning. `waitUntilNav2Active()` is skipped because the mock is not a full Nav2 stack.
- **Evidence:** `module_c_evidence.txt` (commander cancel, then server `GOAL CANCELED`).
- **Not tested on a real Nav2 stack.** The mock server only reads the plugin names and footprint, so the tuning values are reasoned, not validated.

## Changes to provided files (please read)

- `mock_nav2_server.py` was patched to use a `MultiThreadedExecutor` and reentrant callback groups. The original blocks in `time.sleep()` and so the rectangle only jumped to the end, and cancel could not run mid-mission. The unmodified copy is `mock_nav2_server.orig.py`.
- `nav2_params_snippet.orig.yaml` is the original params file.
- The static `map -> odom` transform (identity) is an assumption so RViz has a `map` frame.

## Files

`ekf_buggy.yaml` / `ekf_fixed.yaml` / `localization.launch.py` / `localization.rviz` (A) | `vision_control.py` (B; `Vision_control_starter.py` is the original) | `nav2_params_snippet.yaml` / `nav2_commander_task.py` / `mock_nav2_server.py` (C) | `before_*`, `after_*`, `frames_*.pdf`, `cmd_vel_test.txt`, `module_*_evidence.txt` (measurements)
