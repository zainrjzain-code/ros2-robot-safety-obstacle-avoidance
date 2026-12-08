# Engineering Decisions

This document explains the key architectural and safety trade-offs made in this project.

## 1. Dedicated Velocity Gate (`/cmd_vel_raw` -> `/cmd_vel`)
- **Decision**: Separate raw motion requests (`/cmd_vel_raw`) from actuator commands (`/cmd_vel`), with `safety_controller` as the sole publisher on `/cmd_vel`.
- **Rationale**: Ensures any upstream controller (keyboard teleop, joystick, or future Nav2 stack) is automatically protected by the same safety layer without duplicating obstacle checks.

## 2. Extending `ObstacleStatus.msg` for Front & Rear Sectors
- **Decision**: Added `front_data_valid`, `front_obstacle_detected`, `front_min_distance`, `rear_data_valid`, `rear_obstacle_detected`, and `rear_min_distance` to `robot_safety_interfaces/msg/ObstacleStatus.msg`.
- **Rationale**: Keeping front and rear distances and validity flags separate allows `safety_controller` to make direction-aware decisions and fail safely if either sector reports invalid readings.

## 3. Sensor-to-Bumper Offset Calibration (`stop_distance = 0.55 m`)
- **Decision**: Set default `stop_distance` to `0.55 m` and `slow_distance` to `1.10 m` (configurable in `config/safety_params.yaml`).
- **Rationale**: In `my_mobile_robot/urdf/properties.xacro`, the chassis is `0.60 m` long (`Â±0.30 m` from `base_link`) and `lidar_link` is mounted at `x = +0.05 m`. Therefore, the LiDAR is `0.25 m` from the front bumper and `0.35 m` from the rear bumper. A `0.55 m` stop threshold guarantees at least `0.30 m` front clearance and `0.20 m` rear clearance even accounting for 10 Hz control latency and deceleration inertia.

## 4. Direction-Aware State Machine (Including Safe Escape & In-Place Turn Guard)
- **Decision**:
  - `linear.x > 0` evaluates the **front** sector.
  - `linear.x < 0` evaluates the **rear** sector.
  - `linear.x == 0, angular.z != 0` evaluates the **closest** obstacle across front and rear against `turn_stop_distance = 0.45 m`.
- **Rationale**: A naive controller that halts all motion on a front obstacle traps the robot. Direction-aware gating blocks collision into the obstacle while permitting safe reverse escape when the rear is clear. Guarding in-place turns prevents rectangular chassis corners (half-diagonal `~0.36 m`) from clipping nearby obstacles.

## 5. Monotonic Clock Watchdogs (`time.monotonic()`)
- **Decision**: Use `time.monotonic()` for `sensor_timeout` (`1.0 s`) and `cmd_timeout` (`0.5 s`) instead of wall-clock `time.time()`.
- **Rationale**: Monotonic clocks cannot jump backward or forward due to NTP sync or container clock adjustments, making timeout watchdogs deterministic.

## 6. Externalized YAML Parameters (`config/safety_params.yaml`)
- **Decision**: Moved all hardcoded thresholds (`obstacle_threshold`, `front_angle_deg`, `rear_angle_deg`, `stop_distance`, `slow_distance`, `turn_stop_distance`, `slow_factor`, watchdogs, velocity clamps) into ROS 2 parameters loaded from `config/safety_params.yaml`.
- **Rationale**: Allows tuning safety margins for different robot footprints or environments without modifying Python source code or rebuilding.

## 7. Portable Self-Contained Simulation World
- **Decision**: Bundled `practice_road.world` inside `src/my_mobile_robot/worlds/` and updated `sim.launch.py` to resolve it via `get_package_share_directory('my_mobile_robot')`.
- **Rationale**: Removed the hardcoded `/home/ubuntu/ros2_ws/src/car_practice/...` path so any developer or recruiter can clone and run the full Gazebo simulation cleanly on any Ubuntu 22.04 + ROS 2 Humble machine.
