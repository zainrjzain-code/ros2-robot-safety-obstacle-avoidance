# System Architecture

## Overview

The **ROS 2 Robot Safety & Obstacle Avoidance System** implements a modular, fail-safe velocity-gating architecture for a 4-wheel differential-drive robot equipped with a 360-degree 2D LiDAR in Gazebo Classic 11 and ROS 2 Humble.

Instead of allowing a human operator or navigation planner to publish velocity commands directly to `/cmd_vel`, all motion requests enter the system on `/cmd_vel_raw`. The `safety_controller` node acts as a single, authoritative gatekeeper that inspects real-time front and rear obstacle distances from `obstacle_detector` before forwarding safe commands to `/cmd_vel`.

## Architectural Principles

1. **Single Authority on `/cmd_vel`**: Only `safety_controller` publishes to `/cmd_vel`. The Gazebo differential-drive plugin (`diff_drive_controller`) subscribes exclusively to `/cmd_vel`. No teleop or planner node can bypass the safety layer.
2. **Fail-Safe Defaults**: If LiDAR data stops arriving (`sensor_timeout = 1.0 s`), contains invalid/NaN readings (`sensor_data_valid = false`), or velocity commands stop arriving (`cmd_timeout = 0.5 s`), the controller immediately publishes zero velocity (`Twist()`).
3. **Direction-Aware Protection**: Because the robot has a top-mounted 360-degree LiDAR (`-180Â°` to `+180Â°`), `obstacle_detector` evaluates front (`Â±30Â°` around `+X`) and rear (`Â±30Â°` around `Â±180Â°`) sectors independently.
   - A front obstacle blocks forward motion (`linear.x > 0`), while still allowing safe reverse escape if the rear sector is clear.
   - A rear obstacle blocks reverse motion (`linear.x < 0`), while still allowing safe forward motion if the front sector is clear.
   - In-place rotation (`linear.x == 0, angular.z != 0`) checks the closest obstacle across both sectors against `turn_stop_distance`.
4. **Separation of Concerns**:
   - **Perception (`obstacle_detector`)**: Raw `LaserScan` filtering, angle normalization, sector minimum distance calculation, and validity checking.
   - **Decision & Control (`safety_controller`)**: Watchdogs, velocity sanitization, direction-aware STOP/SLOW/ALLOW state machine, and `/cmd_vel` output.
   - **Observability (`safety_status_reporter`)**: Deduplicated operator-facing safety transition logs.
   - **Teleoperation (`arrow_teleop`)**: Keyboard input mapped strictly to `/cmd_vel_raw`.

## Dataflow Diagram

```mermaid
flowchart LR
    subgraph SIM["Gazebo Classic Simulation (my_mobile_robot)"]
        LIDAR["360Â° 2D LiDAR<br/>(gazebo_ros_lidar)"]
        DIFF["4WD Diff Drive<br/>(diff_drive_controller)"]
        WHEELS["Robot Wheels & Chassis"]
        DIFF --> WHEELS
    end

    TELEOP["Keyboard Teleop<br/>(arrow_teleop)"]

    subgraph SAFETY["ROS 2 Safety Layer (robot_safety_system)"]
        N1["Node 1:<br/>obstacle_detector"]
        N2["Node 2:<br/>safety_controller"]
        N3["Node 3:<br/>safety_status_reporter"]
    end

    LIDAR -->|"/scan<br/>sensor_msgs/LaserScan<br/>(BEST_EFFORT QoS)"| N1
    N1 -->|"/obstacle_status<br/>robot_safety_interfaces/ObstacleStatus"| N2
    TELEOP -->|"/cmd_vel_raw<br/>geometry_msgs/Twist"| N2
    N2 -->|"/cmd_vel<br/>geometry_msgs/Twist"| DIFF
    N2 -->|"/safety_status<br/>std_msgs/String"| N3
```

## Sensor Geometry & Safety Margins

From `src/my_mobile_robot/urdf/properties.xacro`:

- Chassis length: `0.60 m` (front bumper at `+0.30 m`, rear bumper at `-0.30 m` from `base_link`)
- Chassis width: `0.40 m`
- LiDAR mount position (`lidar_link`): `x = +0.05 m`, `y = 0.0 m`, `z = chassis_top_z + 0.06 m` (unobstructed 360Â° view)
- Distance from `lidar_link` to **front bumper**: `0.25 m`
- Distance from `lidar_link` to **rear bumper**: `0.35 m`
- Configured `stop_distance = 0.55 m` -> guarantees at least **`0.30 m` front bumper clearance** and **`0.20 m` rear bumper clearance** when the robot halts.
- Configured `slow_distance = 1.10 m` -> begins decelerating (`0.30Ã—` linear speed) well before entering the stop zone.
