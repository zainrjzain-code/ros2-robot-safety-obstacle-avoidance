# ROS 2 Robot Safety & Obstacle Avoidance

A modular **ROS 2 Humble** safety layer for a 4-wheel differential-drive robot in **Gazebo Classic 11**. It intercepts raw teleoperation commands on `/cmd_vel_raw`, evaluates real-time front LiDAR obstacle distances (`-30 deg` to `+30 deg`), and outputs verified `STOP`, `SLOW`, or `ALLOW` velocity commands on `/cmd_vel`.

![ROS 2 Humble](https://img.shields.io/badge/ROS%202-Humble-22314E?style=flat-square&logo=ros&logoColor=white)
![Python 3.10](https://img.shields.io/badge/Python-3.10-3776AB?style=flat-square&logo=python&logoColor=white)
![Gazebo Classic 11](https://img.shields.io/badge/Gazebo-Classic%2011-F58113?style=flat-square)
![License: Apache 2.0](https://img.shields.io/badge/License-Apache%202.0-2ea44f?style=flat-square)

![Gazebo Robot Simulation with 2D LiDAR](screenshots/01_gazebo_simulation.png)

---

## Overview

When driving a mobile robot manually or autonomously, sending velocity commands directly to `/cmd_vel` creates a collision risk if an obstacle appears or if a sensor/teleop node fails.

This project inserts a dedicated **3-node ROS 2 safety pipeline** between velocity inputs and the robot wheels:

- **Front LiDAR Detection (`obstacle_detector`)**: Subscribes to `/scan` (`BEST_EFFORT` sensor QoS), inspects the `-30 deg` to `+30 deg` front sector, distinguishes clear REP-117 `+inf` rays from invalid `NaN` readings, and publishes a custom `ObstacleStatus` message.
- **Velocity Gatekeeper (`safety_controller`)**: Acts as the sole publisher on `/cmd_vel`. Applies `STOP` (`<= 0.5 m`), `SLOW` (`<= 1.0 m`, `0.3x` speed), and `ALLOW` rules at `10 Hz`, backed by monotonic sensor (`1.0 s`) and command (`0.5 s`) timeout watchdogs.
- **Status Monitoring (`safety_status_reporter`)**: Subscribes to `/safety_status` and prints clean, deduplicated state transitions without flooding the terminal.
- **Safe Keyboard Teleop (`arrow_teleop`)**: Arrow-key / WASD controller publishing strictly to `/cmd_vel_raw` so operator commands can never bypass the safety controller.

---

## System Architecture

![System Architecture Diagram](diagrams/system_architecture.svg)

### Front LiDAR Detection Cone

![Front LiDAR Detection Cone](diagrams/front_lidar_cone.svg)

### Safety Decision Logic

```mermaid
flowchart TD
    A["10 Hz Safety Loop"] --> B{"Sensor data fresh (<= 1.0 s)?"}
    B -- No --> S1["STOP: Sensor missing or stale"]
    B -- Yes --> C{"sensor_data_valid == true?"}
    C -- No --> S2["STOP: Sensor data invalid"]
    C -- Yes --> D{"Command fresh (<= 0.5 s)?"}
    D -- No --> S3["STOP: Command timeout"]
    D -- Yes --> E{"front_min_distance <= 0.5 m?"}
    E -- Yes --> S4["STOP: Obstacle too close (0.0 m/s)"]
    E -- No --> F{"front_min_distance <= 1.0 m?"}
    F -- Yes --> S5["SLOW: Linear speed x 0.3"]
    F -- No --> S6["ALLOW: Full requested velocity"]
    S1 & S2 & S3 & S4 & S5 & S6 --> P["Publish /cmd_vel and /safety_status"]
```

---

## Nodes & ROS 2 Topics

### Core Nodes

| Node | Role | Subscribes | Publishes |
|---|---|---|---|
| `obstacle_detector` | Evaluates front `-30 deg` to `+30 deg` LiDAR rays and computes `front_min_distance` | `/scan` | `/obstacle_status` |
| `safety_controller` | Enforces `STOP`/`SLOW`/`ALLOW` thresholds and sensor/command watchdogs at `10 Hz` | `/obstacle_status`, `/cmd_vel_raw` | `/cmd_vel`, `/safety_status` |
| `safety_status_reporter` | Logs readable safety state changes while suppressing repeated messages | `/safety_status` | Terminal logs |
| `arrow_teleop` | Sends keyboard Arrow/WASD commands without bypassing `/cmd_vel` | Keyboard stdin | `/cmd_vel_raw` |

### Topic Interface Table

| Topic | Message Type | Publisher | Subscriber | Purpose |
|---|---|---|---|---|
| `/scan` | `sensor_msgs/msg/LaserScan` | `gazebo_ros_lidar` | `obstacle_detector` | 2D LiDAR distance scans (`BEST_EFFORT` QoS) |
| `/obstacle_status` | `robot_safety_interfaces/msg/ObstacleStatus` | `obstacle_detector` | `safety_controller` | Front obstacle distance, validity flag, status text |
| `/cmd_vel_raw` | `geometry_msgs/msg/Twist` | `arrow_teleop` | `safety_controller` | Unverified velocity request from operator |
| `/cmd_vel` | `geometry_msgs/msg/Twist` | `safety_controller` | `diff_drive_controller` | Verified safe velocity sent to 4WD robot |
| `/safety_status` | `std_msgs/msg/String` | `safety_controller` | `safety_status_reporter` | Human-readable `STOP` / `SLOW` / `ALLOW` state |

Custom message (`robot_safety_interfaces/msg/ObstacleStatus.msg`):

```text
std_msgs/Header header
bool sensor_data_valid
bool obstacle_detected
float32 front_min_distance
string status_message
```

---

## Project Structure

```text
ros2-robot-safety-obstacle-avoidance/
|-- README.md
|-- LICENSE
|-- .gitignore
|-- src/
|   |-- robot_safety_interfaces/              # Custom ROS 2 message package (ament_cmake)
|   |   |-- CMakeLists.txt
|   |   |-- package.xml
|   |   \-- msg/
|   |       \-- ObstacleStatus.msg
|   |-- robot_safety_system/                  # Core safety nodes (ament_python)
|   |   |-- package.xml
|   |   |-- setup.py
|   |   |-- launch/
|   |   |   \-- safety_system.launch.py
|   |   \-- robot_safety_system/
|   |       |-- obstacle_detector.py          # Node 1: Front LiDAR detector (-30 to +30 deg)
|   |       |-- safety_controller.py          # Node 2: STOP / SLOW / ALLOW velocity gate
|   |       |-- safety_status_reporter.py     # Node 3: Deduplicated terminal reporter
|   |       \-- arrow_teleop.py               # Keyboard teleop -> /cmd_vel_raw
|   \-- my_mobile_robot/                      # 4WD Gazebo robot + LiDAR + road world
|       |-- CMakeLists.txt
|       |-- package.xml
|       |-- launch/sim.launch.py
|       |-- urdf/                             # Modular Xacro robot and sensor files
|       \-- worlds/practice_road.world
|-- docs/                                     # Detailed architecture, testing & debugging logs
|-- diagrams/                                 # SVG & Mermaid architecture diagrams
|-- screenshots/                              # Gazebo and ROS 2 verification captures
\-- media/
    \-- robot_safety_demo.mp4                 # Screen-recorded Gazebo demonstration
```

---

## Getting Started

### Prerequisites

- Ubuntu 22.04 LTS
- ROS 2 Humble Hawksbill (`ros-humble-desktop`)
- Gazebo Classic 11 (`ros-humble-gazebo-ros-pkgs`, `ros-humble-xacro`, `ros-humble-robot-state-publisher`)

### Build the Workspace

```bash
mkdir -p ~/ros2_safety_ws && cd ~/ros2_safety_ws
git clone https://github.com/zainrjzain-code/ros2-robot-safety-obstacle-avoidance.git .

source /opt/ros/humble/setup.bash
colcon build --packages-select robot_safety_interfaces robot_safety_system my_mobile_robot
source install/setup.bash
```

### Run the Simulation

Open **three terminals** and source `~/ros2_safety_ws/install/setup.bash` in each:

```bash
# Terminal 1: Launch Gazebo simulation
source /usr/share/gazebo/setup.sh
ros2 launch my_mobile_robot sim.launch.py

# Terminal 2: Launch the 3 safety nodes
ros2 launch robot_safety_system safety_system.launch.py

# Terminal 3: Drive the robot with Arrow Keys or WASD
ros2 run robot_safety_system arrow_teleop
```

> **Note**: Run either `safety_system.launch.py` or individual `ros2 run` commands, never both at the same time (running both creates duplicate publishers on `/cmd_vel` and `/safety_status`).

---

## Demo & Verification

- **Demo Video**: [Watch `media/robot_safety_demo.mp4`](media/robot_safety_demo.mp4) (31-second Gazebo screen recording with live safety monitor)
- **Full Test Report**: [`docs/TESTING.md`](docs/TESTING.md)

| Front Obstacle `STOP` (`<= 0.5 m`) | Single-Publisher Topic Verification |
|---|---|
| ![Front Obstacle STOP](screenshots/03_front_obstacle_stop.png) | ![ROS 2 Topic Graph](screenshots/06_ros2_node_graph.png) |

Additional screenshots: [LiDAR SLOW Zone](screenshots/02_lidar_obstacle_detection.png) | [Safety Reporter Terminal](screenshots/05_safety_status_terminal.png) | [Clean Colcon Build](screenshots/07_successful_build.png)

---

## Engineering Challenges & Documentation

Real issues investigated and documented during development:

- **Duplicate `/safety_status` & `/cmd_vel` Publishers**: Traced via `ps aux` and DDS GIDs to launching `safety_system.launch.py` in the background while simultaneously running manual `ros2 run` nodes.
- **LiDAR QoS & REP-117 `+inf` Handling**: Matched Gazebo's `BEST_EFFORT` sensor QoS and distinguished valid open-space `+inf` rays from `NaN` sensor errors.
- **Teleop Safety Bypass & noVNC Arrow Keys**: Replaced direct `/cmd_vel` teleop with `arrow_teleop` on `/cmd_vel_raw` with multi-byte ANSI escape buffering.
- **Custom Interface & Build Fixes**: Resolved misplaced `ObstacleStatus.msg` directory and `rosidl_interface_packages` declarations.

Detailed documentation:
- [`docs/ARCHITECTURE.md`](docs/ARCHITECTURE.md)
- [`docs/DEBUGGING.md`](docs/DEBUGGING.md)
- [`docs/ENGINEERING_DECISIONS.md`](docs/ENGINEERING_DECISIONS.md)
- [`docs/TESTING.md`](docs/TESTING.md)
- [`docs/INSTALLATION.md`](docs/INSTALLATION.md)
- [`docs/TOPICS_AND_INTERFACES.md`](docs/TOPICS_AND_INTERFACES.md)
- [`docs/FUTURE_IMPROVEMENTS.md`](docs/FUTURE_IMPROVEMENTS.md)

---

## Known Limitations & Future Work

- **Front-Only Detection Cone (`-30 deg` to `+30 deg`)**: The current implementation monitors only the front sector; obstacles directly behind the robot during reverse movement are not yet blocked. Extending `ObstacleStatus.msg` and `safety_controller` for 360-degree / rear-sector protection is the primary next improvement.
- **2D Planar LiDAR**: Obstacles above or below the horizontal LiDAR plane are not visible.
- **Static Thresholds**: `stop_distance` (`0.5 m`) and `slow_distance` (`1.0 m`) are fixed in code; externalizing them to YAML parameters and scaling them dynamically with velocity are planned next steps.

---

## AI Assistance & License

AI coding tools assisted with parts of code commenting, debugging investigation, and technical documentation structuring. The developer guided the architecture, reviewed each node's responsibilities, ran Gazebo tests, and verified system behavior.

Licensed under the [Apache 2.0 License](LICENSE).
