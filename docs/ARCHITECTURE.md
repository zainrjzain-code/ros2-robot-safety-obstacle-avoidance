# System Architecture

## Overview

The ROS 2 Robot Safety & Obstacle Avoidance System uses a velocity-gating architecture for a 4-wheel differential-drive robot simulated in Gazebo Classic 11 with ROS 2 Humble.

All operator velocity commands enter on `/cmd_vel_raw`. Only `safety_controller` publishes to `/cmd_vel`, ensuring no teleop or planner node can bypass obstacle protection.

## Core Nodes

1. **Node 1 - `obstacle_detector`**: Subscribes to `/scan` (`BEST_EFFORT` sensor QoS), evaluates laser rays within `-30 deg` to `+30 deg` around the robot's `+X` forward axis, handles REP-117 `+inf` open-space rays separately from `NaN` errors, and publishes `robot_safety_interfaces/msg/ObstacleStatus` on `/obstacle_status`.
2. **Node 2 - `safety_controller`**: Subscribes to `/obstacle_status` and `/cmd_vel_raw`. Runs a `10 Hz` control loop with monotonic watchdogs (`sensor_timeout = 1.0 s`, `cmd_timeout = 0.5 s`) and enforces `STOP` (`<= 0.5 m`), `SLOW` (`<= 1.0 m`, `0.3x` linear speed), and `ALLOW` decisions on `/cmd_vel` and `/safety_status`.
3. **Node 3 - `safety_status_reporter`**: Subscribes to `/safety_status` and prints deduplicated state transitions to the terminal.
4. **Teleoperation - `arrow_teleop`**: Reads Arrow/WASD keyboard input with ANSI escape buffering for noVNC and publishes strictly to `/cmd_vel_raw`.
