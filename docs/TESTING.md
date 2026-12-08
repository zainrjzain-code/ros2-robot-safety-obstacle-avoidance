# Testing & Verification Report

All 10 test scenarios below were executed live against the running Gazebo Classic 11 simulation (`my_mobile_robot` in `practice_road.world`) with `robot_safety_system/launch/safety_system.launch.py` active and verified using live `/obstacle_status`, `/cmd_vel`, `/safety_status`, and `/odom` topics.

## Test Configuration

- **ROS 2 Distribution**: ROS 2 Humble Hawksbill (Ubuntu 22.04)
- **Simulation**: Gazebo Classic 11 (`my_mobile_robot/launch/sim.launch.py`)
- **Safety Parameters (`config/safety_params.yaml`)**:
  - `obstacle_threshold = 1.00 m`
  - `front_angle_deg = 30.0Â°`, `rear_angle_deg = 30.0Â°`
  - `stop_distance = 0.55 m`, `slow_distance = 1.10 m`, `turn_stop_distance = 0.45 m`, `slow_factor = 0.30`
  - `sensor_timeout = 1.0 s`, `cmd_timeout = 0.5 s`

## Scenario Results Summary

| # | Test Scenario | Expected Result | Actual Measured Result | Status |
|---|---|---|---|---|
| 1 | Clear path â€” forward movement | `ALLOW`, `/cmd_vel.linear.x = +0.60`, robot moves forward (`+X`) | `ALLOW: Front path is clear`, `/cmd_vel.linear.x = +0.60 m/s`, `/odom dx = +0.472 m` | **PASS** |
| 2 | Clear path â€” reverse movement | `ALLOW`, `/cmd_vel.linear.x = -0.60`, robot moves backward (`-X`) | `ALLOW: Rear path is clear`, `/cmd_vel.linear.x = -0.60 m/s`, `/odom dx = -0.285 m` | **PASS** |
| 3 | Front obstacle â€” forward movement blocked | `STOP: Front obstacle too close`, `/cmd_vel.linear.x = 0.0` | `front_min_distance = 0.434 m`, `STOP: Front obstacle too close (0.43 m)`, `/cmd_vel.linear.x = 0.0` | **PASS** |
| 4 | Rear obstacle â€” reverse movement blocked | `STOP: Rear obstacle too close` on reverse; forward escape still allowed | `rear_min_distance = 0.436 m`, reverse: `STOP: Rear obstacle too close (0.44 m)` (`0.0 m/s`); forward: `ALLOW: Front path is clear` (`+0.60 m/s`) | **PASS** |
| 5 | Nearby obstacle â€” slow movement | `SLOW`, linear speed scaled to `0.60 Ã— 0.30 = 0.18 m/s` | `front_min_distance = 0.774 m`, `SLOW: Front obstacle nearby (0.77 m)`, `/cmd_vel.linear.x = 0.18 m/s` | **PASS** |
| 6 | Obstacle too close â€” immediate stop | Immediate transition to `STOP`, `/cmd_vel.linear.x = 0.0` | `front_min_distance = 0.434 m`, `STOP: Front obstacle too close (0.43 m)`, `/cmd_vel.linear.x = 0.0` | **PASS** |
| 7 | Movement command timeout â€” safe stop | After `> 0.5 s` without `/cmd_vel_raw`, `STOP` and `0.0 m/s` | `STOP: Command timeout (no recent /cmd_vel_raw)`, `/cmd_vel.linear.x = 0.0` | **PASS** |
| 8 | LiDAR data unavailable â€” safe behavior | Pausing `/obstacle_status` (`> 1.0 s`) triggers fail-safe `STOP` | `STOP: Sensor data missing or stale`, `/cmd_vel.linear.x = 0.0` | **PASS** |
| 9 | Obstacle removed â€” expected recovery | Deleting obstacle restores `ALLOW` and full requested speed | `front_min_distance = -1.0` (clear), `ALLOW: Front path is clear`, `/cmd_vel.linear.x = +0.60 m/s` | **PASS** |
| 10 | Keyboard teleoperation â€” correct topic connections | Single publisher (`safety_controller`) on `/cmd_vel` and `/safety_status`; teleop only on `/cmd_vel_raw` | `/cmd_vel` pub: `['safety_controller']`, sub: `['diff_drive_controller']`; `/safety_status` pub: `['safety_controller']`, sub: `['safety_status_reporter']` | **PASS** |

## Visual Evidence

- Gazebo Simulation: [`screenshots/01_gazebo_simulation.png`](../screenshots/01_gazebo_simulation.png)
- LiDAR Obstacle Detection (SLOW): [`screenshots/02_lidar_obstacle_detection.png`](../screenshots/02_lidar_obstacle_detection.png)
- Front Obstacle STOP: [`screenshots/03_front_obstacle_stop.png`](../screenshots/03_front_obstacle_stop.png)
- Rear Obstacle STOP: [`screenshots/04_rear_obstacle_stop.png`](../screenshots/04_rear_obstacle_stop.png)
- Safety Status Reporter Terminal: [`screenshots/05_safety_status_terminal.png`](../screenshots/05_safety_status_terminal.png)
- ROS 2 Single-Publisher Topic Graph: [`screenshots/06_ros2_node_graph.png`](../screenshots/06_ros2_node_graph.png)
- Successful Build: [`screenshots/07_successful_build.png`](../screenshots/07_successful_build.png)
- Full Live Demo Video: [`media/robot_safety_demo.mp4`](../media/robot_safety_demo.mp4)
