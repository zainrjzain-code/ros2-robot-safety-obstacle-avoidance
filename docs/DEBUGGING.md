# Debugging History & Root-Cause Analysis

## 1. Custom Message Directory Misplaced (`src/msg/` vs `msg/`)
- **Problem**: `colcon build` did not generate `ObstacleStatus` message bindings.
- **Root Cause**: `ObstacleStatus.msg` was created in `robot_safety_interfaces/src/msg/` instead of `robot_safety_interfaces/msg/`.
- **Solution**: Moved the directory to `robot_safety_interfaces/msg/`, cleared `build/` and `install/` for the interface package, and rebuilt.
- **Verification**: `ros2 interface show robot_safety_interfaces/msg/ObstacleStatus` displayed all 5 fields cleanly.

## 2. `package.xml` Missing `rosidl` Interface Group
- **Problem**: Downstream Python nodes failed to import `robot_safety_interfaces.msg`.
- **Root Cause**: `robot_safety_interfaces/package.xml` needed `<build_depend>rosidl_default_generators</build_depend>`, `<exec_depend>rosidl_default_runtime</exec_depend>`, and `<member_of_group>rosidl_interface_packages</member_of_group>`.
- **Solution**: Updated `package.xml` with complete format-3 interface declarations and removed `TODO` placeholders in `robot_safety_system/package.xml`.

## 3. LiDAR `/scan` QoS Mismatch & Open-Space `+inf` Readings
- **Problem**: Gazebo Classic LiDAR scans were dropped or falsely treated as invalid on clear roads.
- **Root Cause**: Gazebo publishes `/scan` using `BEST_EFFORT` QoS, and REP-117 represents open space beyond `range_max` as `+inf`.
- **Solution**: Subscribed with `qos_profile_sensor_data` and separated finite hits, `+inf` clear rays (`front_min_distance = -1.0`, `sensor_data_valid = True`), and invalid/NaN readings.

## 4. Teleoperation Bypassing `safety_controller` & noVNC Escape Sequences
- **Problem**: `teleop_twist_keyboard` drove directly into obstacles via `/cmd_vel`, and arrow keys over noVNC split ANSI escape sequences.
- **Solution**: Built `arrow_teleop.py` publishing only to `/cmd_vel_raw` with multi-byte escape buffering (`select.select`).

## 5. Duplicate Publisher Endpoints on `/safety_status` & `/cmd_vel`
- **Problem**: `ros2 topic info /safety_status -v` and `/cmd_vel -v` reported `Publisher count: 2` (`safety_controller` x 2).
- **Root Cause**: `ps aux` showed `ros2 launch robot_safety_system safety_system.launch.py` running in the background at the same time as manual `ros2 run robot_safety_system ...` nodes in separate terminals.
- **Solution**: Terminated duplicate background processes, restarted the `ros2` CLI daemon, and launched a single clean `safety_system.launch.py` instance.
- **Verification**: `ros2 topic info /safety_status -v` and `/cmd_vel -v` confirmed `Publisher count: 1` (see `screenshots/06_ros2_node_graph.png`).

## 6. Stale `gzserver` Exit Code 255
- **Problem**: Relaunching `sim.launch.py` failed with `gzserver` exit code 255.
- **Root Cause**: An orphaned `gzserver` process remained bound to Gazebo port 11345.
- **Solution**: Cleared stale processes with `killall -9 gzserver gzclient` before launching a fresh session.

## 7. Rear Obstacle Limitation Discovered During Testing
- **Observation**: The robot stops reliably for front obstacles, but because `obstacle_detector.py` only scans `-30 deg` to `+30 deg`, reversing toward a rear obstacle is not currently blocked.
- **Status**: Documented honestly in `README.md` under Known Limitations and planned in `docs/FUTURE_IMPROVEMENTS.md` as the next upgrade (extending `ObstacleStatus.msg` and `safety_controller` for 360-degree direction-aware protection).
