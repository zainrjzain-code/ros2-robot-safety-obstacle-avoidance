# Debugging History & Root-Cause Analysis

This document records real engineering issues encountered during development, simulation, and verification of the ROS 2 Robot Safety & Obstacle Avoidance system.

---

## Issue 1: Custom Message Directory Misplaced (`src/msg/` vs `msg/`)

1. **Problem**: `colcon build --packages-select robot_safety_interfaces` failed to generate `ObstacleStatus` Python/C++ bindings.
2. **Symptoms**: `ros2 interface show robot_safety_interfaces/msg/ObstacleStatus` reported that the interface could not be found after building.
3. **Root Cause**: `ObstacleStatus.msg` was initially created inside `robot_safety_interfaces/src/msg/ObstacleStatus.msg` instead of `robot_safety_interfaces/msg/ObstacleStatus.msg`, while `CMakeLists.txt` referenced `"msg/ObstacleStatus.msg"`.
4. **How It Was Investigated**: Inspected the package layout with `ls -la ~/ros2_ws/src/robot_safety_interfaces/msg/` and `src/msg/`.
5. **Actual Solution**: Moved `src/msg` to `robot_safety_interfaces/msg/`, cleaned `build/robot_safety_interfaces` and `install/robot_safety_interfaces`, and rebuilt with `colcon build`.
6. **Verification Result**: `ros2 interface show robot_safety_interfaces/msg/ObstacleStatus` displayed all message fields cleanly.
7. **What Was Learned**: `rosidl_generate_interfaces` paths are relative to the package root, and stale `build/`/`install/` directories should be cleared when moving interface files.

---

## Issue 2: `robot_safety_interfaces/package.xml` Missing Interface Group & Build Metadata

1. **Problem**: Interface generation and package parsing failed or lacked required `rosidl` runtime declarations.
2. **Symptoms**: `colcon build` rejected or failed to expose `robot_safety_interfaces` to downstream Python nodes (`ModuleNotFoundError` / missing `rosidl_interface_packages` group).
3. **Root Cause**: `package.xml` required `<build_depend>rosidl_default_generators</build_depend>`, `<exec_depend>rosidl_default_runtime</exec_depend>`, and `<member_of_group>rosidl_interface_packages</member_of_group>`. In addition, `robot_safety_system/package.xml` still contained default `TODO` placeholders.
4. **How It Was Investigated**: Inspected both `package.xml` files and `colcon build` output.
5. **Actual Solution**: Rewrote `robot_safety_interfaces/package.xml` with complete format-3 `rosidl` dependencies and cleaned up `robot_safety_system/package.xml` metadata and dependencies (`launch`, `launch_ros`, `ament_index_python`).
6. **Verification Result**: Clean build of both packages with zero XML or dependency errors.
7. **What Was Learned**: Every ROS 2 custom interface package must belong to `rosidl_interface_packages` and declare both generator and runtime dependencies.

---

## Issue 3: LiDAR `/scan` QoS Mismatch & REP-117 `+inf` Readings

1. **Problem**: Gazebo Classic LiDAR scans were either dropped by default reliable subscriptions or treated as invalid when pointing into open space.
2. **Symptoms**: No obstacle updates on `/obstacle_status`, or false `sensor_data_valid = false` on clear road segments where LiDAR rays hit nothing within `12.0 m`.
3. **Root Cause**:
   - Gazebo Classic's `libgazebo_ros_ray_sensor.so` publishes `/scan` with `BEST_EFFORT` reliability (`qos_profile_sensor_data`).
   - Per ROS REP-117, rays that hit no object within `range_max` report `+inf`, whereas invalid/blind readings report `NaN`.
4. **How It Was Investigated**: Checked `/scan` QoS with `ros2 topic info /scan -v` and inspected raw range arrays on clear road segments.
5. **Actual Solution**: Subscribed to `/scan` using `rclpy.qos.qos_profile_sensor_data`, explicitly separated finite hits (`range_min <= d <= range_max`), clear `+inf` rays (valid clear space, reported as `min_distance = -1.0` with `data_valid = true`), and `NaN`/invalid rays (`data_valid = false`).
6. **Verification Result**: Live Gazebo `/obstacle_status` reliably reports `sensor_data_valid: true` on open roads (`front_min_distance: -1.0`) and exact finite distances when obstacles appear.
7. **What Was Learned**: Never treat `+inf` as an error in `LaserScan` processing, and always match sensor QoS profiles.

---

## Issue 4: Teleoperation Bypassing Safety Controller & noVNC Arrow-Key Glitches

1. **Problem**: Standard `ros2 run teleop_twist_keyboard teleop_twist_keyboard` drove the robot directly into obstacles, and arrow keys over browser-based noVNC could split ANSI escape sequences (`ESC [ A` / `ESC [ D`) into stray characters.
2. **Symptoms**:
   - Robot moved even when `safety_controller` commanded `STOP`.
   - Over noVNC, split escape sequences could misinterpret characters as turn commands.
3. **Root Cause**:
   - `teleop_twist_keyboard` publishes directly to `/cmd_vel` by default, bypassing `safety_controller` completely.
   - Browser-to-noVNC key forwarding occasionally splits multi-byte ANSI arrow sequences across reads.
4. **How It Was Investigated**: Checked `ros2 topic info /cmd_vel -v` and tested keyboard input in the noVNC terminal.
5. **Actual Solution**: Created `arrow_teleop.py` publishing exclusively to `/cmd_vel_raw` with multi-byte ANSI escape-sequence buffering (`select.select` with 0.10 s follow-up reads) and filtering of stray `[` / `A` / `B` / `C` / `D` fragments.
6. **Verification Result**: `/cmd_vel` has only `safety_controller` as publisher; `arrow_teleop` publishes only to `/cmd_vel_raw`.
7. **What Was Learned**: Safety-critical velocity topics must be isolated behind a dedicated raw command topic (`/cmd_vel_raw -> safety_controller -> /cmd_vel`).

---

## Issue 5: Duplicate Publisher Endpoints on `/safety_status` and `/cmd_vel`

1. **Problem**: During live testing, `ros2 topic info /safety_status -v` and `/cmd_vel -v` showed **two publisher endpoints** both named `safety_controller`, and `/safety_status` showed **two `safety_status_reporter` subscribers**.
2. **Symptoms**: Conflicting velocity commands and duplicated status publications; `ros2 node list` printed `WARNING: Be aware that there are nodes in the graph that share an exact name`.
3. **Root Cause**: Process inspection (`ps aux`) revealed that `ros2 launch robot_safety_system safety_system.launch.py` had been started in the background (PID `201719`, spawning `obstacle_detector`, `safety_controller`, and `safety_status_reporter`), and then the user **also** manually ran `ros2 run robot_safety_system obstacle_detector`, `safety_controller`, and `safety_status_reporter` in separate terminals simultaneously. Similarly, a second `sim.launch.py` instance had been launched while `gzserver` was already running.
4. **How It Was Investigated**: Ran `ps aux | grep -E 'ros|gazebo|safety'` and `ros2 topic info /safety_status -v`, matching the two distinct DDS GIDs to the two active PIDs.
5. **Actual Solution**: Terminated all duplicate background processes (`safety_system.launch.py` and duplicate `ros2 run` nodes), restarted the `ros2` CLI daemon (`ros2 daemon stop && ros2 daemon start`), and standardized launching through a single `ros2 launch robot_safety_system safety_system.launch.py` command (documented clearly in `README.md` so users never mix `ros2 launch` and individual `ros2 run` at the same time).
6. **Verification Result**: Verified via `ros2 topic info /safety_status -v` and `/cmd_vel -v` â€” both report `Publisher count: 1` (`safety_controller`). Captured in `screenshots/06_ros2_node_graph.png`.
7. **What Was Learned**: Always check running ROS 2 processes (`ps aux` / `ros2 node list`) before launching nodes manually, and never run `safety_system.launch.py` concurrently with individual `ros2 run` commands.

---

## Issue 6: Robot Could Reverse Into Rear Obstacles

1. **Problem**: The robot stopped reliably for front obstacles, but could reverse directly into an obstacle behind it. Additionally, a front obstacle blocked *all* motion (preventing the robot from reversing away from the front obstacle).
2. **Symptoms**: Reversing toward a rear obstacle produced `ALLOW: Path is clear` and caused a collision in Gazebo.
3. **Root Cause**:
   - `obstacle_detector.py` only inspected `|angle| <= 30Â°` (front sector), ignoring the rear half of the 360-degree LiDAR scan.
   - `ObstacleStatus.msg` had no rear distance or separate front/rear validity fields.
   - `safety_controller.py` applied `front_min_distance` regardless of whether `requested_cmd.linear.x` was positive (forward) or negative (reverse).
4. **How It Was Investigated**: Inspected `my_mobile_robot/urdf/gazebo_plugins.xacro` and `properties.xacro` to confirm the LiDAR genuinely provides an unobstructed 360-degree scan (`-3.14159` to `+3.14159` rad, 360 samples).
5. **Actual Solution**:
   - Extended `ObstacleStatus.msg` with `front_data_valid`, `front_obstacle_detected`, `front_min_distance`, `rear_data_valid`, `rear_obstacle_detected`, and `rear_min_distance`.
   - Updated `obstacle_detector.py` with angle normalization (`[-Ï€, Ï€]`) and independent front (`Â±30Â°`) and rear (`Â±30Â°` around `Â±180Â°`) sector evaluation.
   - Upgraded `safety_controller.py` to direction-aware logic: forward checks front sector, reverse checks rear sector, and in-place turning checks the closest sector against `turn_stop_distance`.
6. **Verification Result**: Passed Test 3 (front obstacle blocks forward at `0.434 m`), Test 4 (rear obstacle blocks reverse at `0.436 m` while still allowing forward escape at `+0.60 m/s`), and verified visually in `screenshots/03_front_obstacle_stop.png`, `screenshots/04_rear_obstacle_stop.png`, and `media/robot_safety_demo.mp4`.
7. **What Was Learned**: Leveraging full sensor coverage with direction-aware safety logic both prevents rear collisions and enables safe escape maneuvers away from front hazards.

---

## Issue 7: Stale `gzserver` Process Causing Exit Code 255 on Relaunch

1. **Problem**: Relaunching `ros2 launch my_mobile_robot sim.launch.py` after stopping a previous session failed with `[ERROR] [gzserver-1]: process has died [exit code 255]`.
2. **Symptoms**: Gazebo GUI opened empty or `/scan` stopped publishing while `safety_controller` correctly entered `STOP: Sensor data missing or stale`.
3. **Root Cause**: An orphaned `gzserver` process from an earlier session remained bound to Gazebo's default master port (`11345`) after SIGTERM.
4. **How It Was Investigated**: Checked `/tmp/sim_clean.log` and `ps aux | grep gzserver`.
5. **Actual Solution**: Cleared lingering processes with `killall -9 gzserver gzclient` before launching a fresh simulation session.
6. **Verification Result**: Fresh `sim.launch.py` booted cleanly with 360Â° LiDAR publishing at 10 Hz on `/scan`.
7. **What Was Learned**: Always verify no stray `gzserver` process remains when restarting Gazebo Classic simulations in Docker/VNC environments.
