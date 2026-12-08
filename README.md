<div align="center">

# ROS 2 Robot Safety & Direction-Aware Obstacle Avoidance

**A fail-safe, direction-aware ROS 2 Humble velocity-gating and 360Â° LiDAR obstacle protection system for mobile robots in Gazebo Classic.**

[![ROS 2 Humble](https://img.shields.io/badge/ROS%202-Humble-22314E?style=for-the-badge&logo=ros&logoColor=white)](https://docs.ros.org/en/humble/)
[![Python 3.10](https://img.shields.io/badge/Python-3.10-3776AB?style=for-the-badge&logo=python&logoColor=white)](https://www.python.org/)
[![Gazebo Classic 11](https://img.shields.io/badge/Gazebo-Classic%2011-F58113?style=for-the-badge)](https://classic.gazebosim.org/)
[![License: Apache 2.0](https://img.shields.io/badge/License-Apache%202.0-green?style=for-the-badge)](LICENSE)
[![Live Tests](https://img.shields.io/badge/Gazebo%20Tests-10%2F10%20PASS-brightgreen?style=for-the-badge)](docs/TESTING.md)

[Architecture](#3-visual-architecture-flowchart) â€¢
[Safety Logic](#4-safety-decision-flowchart) â€¢
[Live Demo Video](#11-demo-video) â€¢
[Testing Results](#10-testing-and-results) â€¢
[Debugging Log](docs/DEBUGGING.md) â€¢
[How to Run](#9-how-to-run)

</div>

---

## 1. Project Overview

Mobile robots operating around people, furniture, or warehouse aisles must never collide with obstacles â€” even if a human operator holds the wrong key or a navigation planner sends an unsafe speed command.

This project solves that problem by placing a dedicated **ROS 2 Safety Layer** between velocity commands and the robot's wheels:

- **How LiDAR detects obstacles**: A top-mounted **360-degree 2D LiDAR** continuously scans the environment (`0.15 m â€“ 12.0 m` at `10 Hz`) and publishes distance measurements on `/scan`.
- **How the system prevents unsafe movement**: Instead of sending keyboard commands directly to `/cmd_vel`, all motion requests go to `/cmd_vel_raw`. The `safety_controller` node checks the requested direction (forward, reverse, or turning) against real-time front and rear LiDAR distances and outputs a verified safe velocity on `/cmd_vel`.
- **Why this matters**: It guarantees fail-safe stopping on close obstacles, missing sensor data, invalid LiDAR readings, or lost teleop commands â€” while still allowing safe escape maneuvers (for example, reversing away from a front obstacle when the rear path is clear).

---

## 2. Main Features

| Feature | Description |
|---|---|
| **360Â° LiDAR Obstacle Detection** | Processes `/scan` (`BEST_EFFORT` sensor QoS) with REP-117 `+inf` clear-space handling and `NaN` validation. |
| **Front Obstacle Protection** | Monitors `-30Â°` to `+30Â°` around `+X` and blocks forward motion within `0.55 m` (`STOP`) or scales speed within `1.10 m` (`SLOW`). |
| **Rear Obstacle Protection** | Monitors `Â±30Â°` around `Â±180Â°` (`-X`) and blocks reverse motion into rear obstacles while still allowing forward escape. |
| **Direction-Aware Velocity Control** | Evaluates the sector matching the requested motion direction (`linear.x > 0`, `linear.x < 0`, or in-place turning). |
| **STOP / SLOW / ALLOW Decisions** | Clear, deterministic state machine publishing both safe `/cmd_vel` and readable `/safety_status` updates. |
| **Fail-Safe Watchdogs** | Automatic `STOP` if `/obstacle_status` stops arriving (`> 1.0 s`) or `/cmd_vel_raw` times out (`> 0.5 s`). |
| **YAML-Configurable Thresholds** | All distances, angles, speed scaling, and timeouts are loaded from `config/safety_params.yaml`. |
| **Real-Time Status Monitoring** | Deduplicated terminal reporter (`safety_status_reporter`) displays clean state transitions without log spam. |
| **Self-Contained Gazebo Simulation** | Includes a 4WD differential-drive robot (`my_mobile_robot`) and road world (`practice_road.world`). |

---

## 3. Visual Architecture Flowchart

> **Interactive Explorer**: Open [`diagrams/architecture_viewer.html`](diagrams/architecture_viewer.html) in any browser to click on each ROS 2 node and inspect its inputs, outputs, message types, and connections.

```mermaid
flowchart LR
    subgraph SIM["Gazebo Classic 11 Simulation (my_mobile_robot)"]
        LIDAR["360Â° 2D LiDAR Sensor<br/>gazebo_ros_lidar"]
        DIFF["4WD Diff-Drive Controller<br/>diff_drive_controller"]
        WHEELS["Robot Wheels & Motion"]
        DIFF --> WHEELS
    end

    TELEOP["Keyboard Teleop<br/>arrow_teleop"]

    subgraph SAFETY["ROS 2 Safety System (robot_safety_system)"]
        N1["Node 1:<br/>obstacle_detector<br/>(Front Â±30Â° & Rear Â±30Â°)"]
        N2["Node 2:<br/>safety_controller<br/>(Direction-Aware Gate)"]
        N3["Node 3:<br/>safety_status_reporter<br/>(Deduplicated Logger)"]
    end

    LIDAR -->|"/scan<br/>sensor_msgs/LaserScan"| N1
    N1 -->|"/obstacle_status<br/>ObstacleStatus (Front + Rear)"| N2
    TELEOP -->|"/cmd_vel_raw<br/>geometry_msgs/Twist"| N2
    N2 -->|"/cmd_vel<br/>geometry_msgs/Twist (Safe)"| DIFF
    N2 -->|"/safety_status<br/>std_msgs/String"| N3

    style N1 fill:#122117,stroke:#3fb950,color:#e6edf3
    style N2 fill:#0d2239,stroke:#58a6ff,color:#e6edf3
    style N3 fill:#122117,stroke:#3fb950,color:#e6edf3
    style TELEOP fill:#2a2110,stroke:#d29922,color:#e6edf3
    style LIDAR fill:#20162d,stroke:#bc8cff,color:#e6edf3
    style DIFF fill:#20162d,stroke:#bc8cff,color:#e6edf3
```

### Front & Rear 360Â° LiDAR Protection Zones

<p align="center">
  <img src="diagrams/lidar_sectors.svg" alt="360-degree LiDAR Front and Rear Protection Zones" width="760"/>
</p>

---

## 4. Safety Decision Flowchart

```mermaid
flowchart TD
    START(["10 Hz Safety Loop<br/>safety_controller"]) --> S1{"LiDAR /obstacle_status<br/>fresh (â‰¤ 1.0 s)?"}
    S1 -- No --> STOP1["STOP (0.0 m/s)<br/>Sensor missing or stale"]
    S1 -- Yes --> S2{"sensor_data_valid<br/>== true?"}
    S2 -- No --> STOP2["STOP (0.0 m/s)<br/>Sensor data invalid"]
    S2 -- Yes --> S3{"/cmd_vel_raw<br/>fresh (â‰¤ 0.5 s)?"}
    S3 -- No --> STOP3["STOP (0.0 m/s)<br/>Command timeout"]
    S3 -- Yes --> DIR{"Requested Motion<br/>Direction?"}

    DIR -- "Forward (v > 0)" --> F1{"front_min_distance<br/>â‰¤ 0.55 m?"}
    F1 -- Yes --> F_STOP["STOP (0.0)<br/>Front obstacle too close"]
    F1 -- No --> F2{"front_min_distance<br/>â‰¤ 1.10 m?"}
    F2 -- Yes --> F_SLOW["SLOW (0.30 Ã— v)<br/>Front obstacle nearby"]
    F2 -- No --> F_ALLOW["ALLOW (full v)<br/>Front path is clear"]

    DIR -- "Reverse (v < 0)" --> R1{"rear_min_distance<br/>â‰¤ 0.55 m?"}
    R1 -- Yes --> R_STOP["STOP (0.0)<br/>Rear obstacle too close"]
    R1 -- No --> R2{"rear_min_distance<br/>â‰¤ 1.10 m?"}
    R2 -- Yes --> R_SLOW["SLOW (0.30 Ã— v)<br/>Rear obstacle nearby"]
    R2 -- No --> R_ALLOW["ALLOW (full v)<br/>Rear path is clear"]

    DIR -- "Turn in Place (v = 0, Ï‰ â‰  0)" --> T1{"min(front, rear)<br/>â‰¤ 0.45 m?"}
    T1 -- Yes --> T_STOP["STOP (0.0)<br/>Too close to turn"]
    T1 -- No --> T_ALLOW["ALLOW / SLOW Turn"]

    DIR -- "Zero (v = 0, Ï‰ = 0)" --> Z["ALLOW (0.0)<br/>Stationary"]

    STOP1 & STOP2 & STOP3 & F_STOP & F_SLOW & F_ALLOW & R_STOP & R_SLOW & R_ALLOW & T_STOP & T_ALLOW & Z --> PUB["Publish Safe /cmd_vel & /safety_status"]
```

---

## 5. Node-by-Node Explanation

### Node 1: `obstacle_detector`
- **Purpose**: Converts raw 360Â° 2D LiDAR scans into clean front and rear obstacle distances and validity flags.
- **Inputs**: `/scan` (`sensor_msgs/msg/LaserScan`, `BEST_EFFORT` sensor QoS)
- **Outputs**: `/obstacle_status` (`robot_safety_interfaces/msg/ObstacleStatus`)
- **Key Logic**: Validates scan metadata, normalizes beam angles into `[-Ï€, Ï€]`, separates finite hits from REP-117 `+inf` clear rays and `NaN` errors, and computes `front_min_distance` (`Â±30Â°`) and `rear_min_distance` (`Â±30Â°` around `Â±180Â°`).

### Node 2: `safety_controller`
- **Purpose**: Acts as the sole safety gatekeeper between `/cmd_vel_raw` and `/cmd_vel`.
- **Inputs**: `/obstacle_status` (`ObstacleStatus`), `/cmd_vel_raw` (`geometry_msgs/msg/Twist`)
- **Outputs**: `/cmd_vel` (`geometry_msgs/msg/Twist`), `/safety_status` (`std_msgs/msg/String`)
- **Key Logic**: Runs at `10 Hz` using `time.monotonic()` watchdogs (`sensor_timeout = 1.0 s`, `cmd_timeout = 0.5 s`), clamps non-finite/excessive velocities, applies direction-aware `STOP` (`â‰¤ 0.55 m`) / `SLOW` (`â‰¤ 1.10 m`, `0.30Ã—` speed) / `ALLOW` rules, and publishes zero velocity on any fault or shutdown.

### Node 3: `safety_status_reporter`
- **Purpose**: Displays clean, human-readable safety state changes for operators.
- **Inputs**: `/safety_status` (`std_msgs/msg/String`)
- **Outputs**: Deduplicated terminal logs (`WARN` for `[STOP]`, `INFO` for `[SLOW]` and `[ALLOW]`).

### Supporting Node: `arrow_teleop`
- **Purpose**: Beginner-friendly Arrow-Key / WASD keyboard controller that publishes **only** to `/cmd_vel_raw` (never directly to `/cmd_vel`), with ANSI escape-sequence buffering for smooth control over noVNC.

---

## 6. ROS 2 Topic Architecture

| Topic | Message Type | Publisher | Subscriber | Purpose |
|---|---|---|---|---|
| `/scan` | `sensor_msgs/msg/LaserScan` | `gazebo_ros_lidar` | `obstacle_detector` | 360Â° 2D LiDAR scan (`0.15â€“12.0 m`, `10 Hz`) |
| `/obstacle_status` | `robot_safety_interfaces/msg/ObstacleStatus` | `obstacle_detector` | `safety_controller` | Front & rear obstacle distances and validity flags |
| `/cmd_vel_raw` | `geometry_msgs/msg/Twist` | `arrow_teleop` | `safety_controller` | Unverified requested velocity from operator/planner |
| `/cmd_vel` | `geometry_msgs/msg/Twist` | `safety_controller` | `diff_drive_controller` | Verified safe velocity driving the 4WD robot |
| `/safety_status` | `std_msgs/msg/String` | `safety_controller` | `safety_status_reporter` | Human-readable `STOP` / `SLOW` / `ALLOW` decision |
| `/odom` | `nav_msgs/msg/Odometry` | `diff_drive_controller` | Evaluation tools | Simulated wheel odometry feedback |

See [`docs/TOPICS_AND_INTERFACES.md`](docs/TOPICS_AND_INTERFACES.md) for the complete `ObstacleStatus.msg` specification and QoS details.

---

## 7. Project Structure

```text
ros2-robot-safety-obstacle-avoidance/
â”œâ”€â”€ README.md
â”œâ”€â”€ LICENSE
â”œâ”€â”€ .gitignore
â”œâ”€â”€ src/
â”‚   â”œâ”€â”€ robot_safety_interfaces/          # Custom ROS 2 message package (ament_cmake)
â”‚   â”‚   â”œâ”€â”€ CMakeLists.txt
â”‚   â”‚   â”œâ”€â”€ package.xml
â”‚   â”‚   â””â”€â”€ msg/
â”‚   â”‚       â””â”€â”€ ObstacleStatus.msg        # Front + rear distances & validity fields
â”‚   â”œâ”€â”€ robot_safety_system/              # Core safety nodes (ament_python)
â”‚   â”‚   â”œâ”€â”€ package.xml
â”‚   â”‚   â”œâ”€â”€ setup.py
â”‚   â”‚   â”œâ”€â”€ config/
â”‚   â”‚   â”‚   â””â”€â”€ safety_params.yaml        # Tunable thresholds & watchdog timeouts
â”‚   â”‚   â”œâ”€â”€ launch/
â”‚   â”‚   â”‚   â””â”€â”€ safety_system.launch.py   # Launches Nodes 1, 2, and 3 with YAML config
â”‚   â”‚   â””â”€â”€ robot_safety_system/
â”‚   â”‚       â”œâ”€â”€ obstacle_detector.py      # Node 1: 360Â° LiDAR front/rear detector
â”‚   â”‚       â”œâ”€â”€ safety_controller.py      # Node 2: Direction-aware safety gatekeeper
â”‚   â”‚       â”œâ”€â”€ safety_status_reporter.py # Node 3: Deduplicated status monitor
â”‚   â”‚       â””â”€â”€ arrow_teleop.py           # Keyboard teleop -> /cmd_vel_raw
â”‚   â””â”€â”€ my_mobile_robot/                  # 4WD Gazebo robot + 360Â° LiDAR + road world
â”‚       â”œâ”€â”€ CMakeLists.txt
â”‚       â”œâ”€â”€ package.xml
â”‚       â”œâ”€â”€ launch/sim.launch.py
â”‚       â”œâ”€â”€ urdf/                         # Modular Xacro robot & sensor definitions
â”‚       â””â”€â”€ worlds/practice_road.world    # Portable Gazebo test road environment
â”œâ”€â”€ docs/                                 # Engineering & debugging documentation
â”‚   â”œâ”€â”€ ARCHITECTURE.md
â”‚   â”œâ”€â”€ DEBUGGING.md
â”‚   â”œâ”€â”€ ENGINEERING_DECISIONS.md
â”‚   â”œâ”€â”€ TESTING.md
â”‚   â”œâ”€â”€ INSTALLATION.md
â”‚   â”œâ”€â”€ TOPICS_AND_INTERFACES.md
â”‚   â””â”€â”€ FUTURE_IMPROVEMENTS.md
â”œâ”€â”€ diagrams/
â”‚   â”œâ”€â”€ architecture.mmd
â”‚   â”œâ”€â”€ safety_decision_flow.mmd
â”‚   â”œâ”€â”€ lidar_sectors.svg
â”‚   â””â”€â”€ architecture_viewer.html          # Standalone interactive HTML explorer
â”œâ”€â”€ screenshots/                          # Real Gazebo & ROS 2 verification screenshots
â””â”€â”€ media/
    â””â”€â”€ robot_safety_demo.mp4             # Real Gazebo screen-recorded demo video
```

---

## 8. Installation and Setup

Tested on **Ubuntu 22.04 LTS** with **ROS 2 Humble** and **Gazebo Classic 11**.

```bash
# 1. Install dependencies
sudo apt update
sudo apt install -y   ros-humble-gazebo-ros-pkgs   ros-humble-xacro   ros-humble-robot-state-publisher   python3-colcon-common-extensions

# 2. Clone into a ROS 2 workspace
mkdir -p ~/ros2_safety_ws && cd ~/ros2_safety_ws
git clone https://github.com/zainrjzain-code/ros2-robot-safety-obstacle-avoidance.git .

# 3. Build all packages
source /opt/ros/humble/setup.bash
colcon build --packages-select robot_safety_interfaces robot_safety_system my_mobile_robot

# 4. Source the workspace
source install/setup.bash
```

Full setup instructions are available in [`docs/INSTALLATION.md`](docs/INSTALLATION.md).

---

## 9. How to Run

Open **three separate terminals** (remember to run `source /opt/ros/humble/setup.bash && source ~/ros2_safety_ws/install/setup.bash` in each):

### Terminal 1 â€” Launch Gazebo Simulation
```bash
source /usr/share/gazebo/setup.sh
ros2 launch my_mobile_robot sim.launch.py
```

### Terminal 2 â€” Launch the Safety System (Nodes 1, 2 & 3 with YAML config)
```bash
ros2 launch robot_safety_system safety_system.launch.py
```

> **Important**: Use **either** `safety_system.launch.py` **or** individual `ros2 run` commands below â€” never run both at the same time, or you will create duplicate publishers on `/cmd_vel` and `/safety_status`.

<details>
<summary>Optional: Running Nodes 1, 2, and 3 individually in separate terminals</summary>

```bash
# Node 1: LiDAR Obstacle Detector
ros2 run robot_safety_system obstacle_detector

# Node 2: Safety Controller
ros2 run robot_safety_system safety_controller

# Node 3: Safety Status Reporter
ros2 run robot_safety_system safety_status_reporter
```
</details>

### Terminal 3 â€” Keyboard Teleoperation (`/cmd_vel_raw`)
```bash
ros2 run robot_safety_system arrow_teleop
```

Use **Arrow Keys** or **W / A / S / D** to drive, **Space** to stop, and **q / z** to adjust speed.

---

## 10. Testing and Results

All 10 test scenarios were executed live in Gazebo Classic 11 and verified via `/obstacle_status`, `/cmd_vel`, `/safety_status`, and `/odom`. Full details are in [`docs/TESTING.md`](docs/TESTING.md).

| # | Scenario | Measured Result | Status |
|---|---|---|---|
| 1 | Clear path â€” forward movement | `ALLOW: Front path is clear`, `/cmd_vel = +0.60 m/s`, `/odom dx = +0.472 m` | **PASS** |
| 2 | Clear path â€” reverse movement | `ALLOW: Rear path is clear`, `/cmd_vel = -0.60 m/s`, `/odom dx = -0.285 m` | **PASS** |
| 3 | Front obstacle â€” forward blocked | `front_min = 0.434 m`, `STOP: Front obstacle too close (0.43 m)`, `/cmd_vel = 0.0` | **PASS** |
| 4 | Rear obstacle â€” reverse blocked | `rear_min = 0.436 m`, `STOP: Rear obstacle too close (0.44 m)` (`0.0`); forward escape `ALLOW` (`+0.60`) | **PASS** |
| 5 | Nearby obstacle â€” slow movement | `front_min = 0.774 m`, `SLOW: Front obstacle nearby (0.77 m)`, `/cmd_vel = +0.18 m/s` (`0.30Ã—`) | **PASS** |
| 6 | Obstacle too close â€” immediate stop | `front_min = 0.434 m`, immediate `STOP`, `/cmd_vel = 0.0` | **PASS** |
| 7 | Movement command timeout | `STOP: Command timeout (no recent /cmd_vel_raw)`, `/cmd_vel = 0.0` | **PASS** |
| 8 | LiDAR data unavailable | `STOP: Sensor data missing or stale`, `/cmd_vel = 0.0` | **PASS** |
| 9 | Obstacle removed â€” recovery | `front_min = -1.0`, `ALLOW: Front path is clear`, `/cmd_vel = +0.60 m/s` | **PASS** |
| 10 | Teleop & topic wiring check | Sole publisher `safety_controller` on `/cmd_vel` & `/safety_status` | **PASS** |

### Visual Evidence (Real Gazebo & Terminal Captures)

| Front Obstacle Protection (`STOP`) | Rear Obstacle Protection (`STOP`) |
|---|---|
| ![Front Obstacle STOP](screenshots/03_front_obstacle_stop.png) | ![Rear Obstacle STOP](screenshots/04_rear_obstacle_stop.png) |
| **LiDAR Detection (`SLOW` Zone)** | **Single-Publisher Topic Verification** |
| ![LiDAR SLOW Zone](screenshots/02_lidar_obstacle_detection.png) | ![ROS 2 Topic Graph](screenshots/06_ros2_node_graph.png) |

Additional captures: [Gazebo Simulation](screenshots/01_gazebo_simulation.png) â€¢ [Safety Status Reporter](screenshots/05_safety_status_terminal.png) â€¢ [Successful Build](screenshots/07_successful_build.png)

---

## 11. Demo Video

A real 31-second screen recording (`1340Ã—626`, H.264) showing clear forward driving, front obstacle `SLOW` and `STOP` protection, safe reverse away from a front obstacle, rear obstacle `STOP` protection, obstacle removal recovery, and command timeout stopping:

- **Watch / Download**: [`media/robot_safety_demo.mp4`](media/robot_safety_demo.mp4)

---

## 12. Debugging and Engineering Decisions

Real engineering problems were investigated, solved, and verified during development â€” including:

- **Duplicate `/safety_status` & `/cmd_vel` Publishers**: Root-caused via `ps aux` and DDS GID inspection to running `safety_system.launch.py` concurrently with manual `ros2 run` processes.
- **Rear Collision Vulnerability**: Upgraded from front-only detection to 360Â° front + rear sector protection with extended `ObstacleStatus.msg` and direction-aware gating.
- **LiDAR QoS & REP-117 `+inf` Handling**: Matched Gazebo's `BEST_EFFORT` sensor QoS and distinguished clear `+inf` rays from `NaN` failures.
- **Teleop Bypass & noVNC Escape Sequences**: Built `arrow_teleop` targeting `/cmd_vel_raw` with multi-byte ANSI buffering.
- **Interface Build & `package.xml` Fixes**: Resolved misplaced `msg/ObstacleStatus.msg` and `rosidl_interface_packages` declarations.

Read the full logs in [`docs/DEBUGGING.md`](docs/DEBUGGING.md) and [`docs/ENGINEERING_DECISIONS.md`](docs/ENGINEERING_DECISIONS.md).

---

## 13. Known Limitations

- **2D Planar LiDAR Only**: Obstacles below or above the LiDAR scan plane (e.g., low curbs or overhanging tables) are not visible to a 2D planar laser scanner.
- **Front & Rear Cones Only (`Â±30Â°`)**: Side sectors (`+30Â°..+150Â°` and `-150Â°..-30Â°`) are not yet independently monitored for tight lateral grazing.
- **Static Distance Thresholds**: `stop_distance` (`0.55 m`) and `slow_distance` (`1.10 m`) are fixed rather than dynamically scaled to braking distance at very high speeds.
- **Simulation Only**: Validated in Gazebo Classic 11; physical robot deployment requires real-world braking calibration and a hardware E-stop.

---

## 14. Future Improvements

- Full 360Â° four-quadrant (front, rear, left, right) obstacle zones
- Speed-dependent dynamic braking zones
- 3D sensor fusion with the robot's depth camera and IMU
- Nav2 autonomous navigation routed through `/cmd_vel_raw`
- Automated ROS 2 `launch_testing` CI pipeline

See [`docs/FUTURE_IMPROVEMENTS.md`](docs/FUTURE_IMPROVEMENTS.md) for the complete roadmap.

---

## 15. AI Assistance & Development Transparency

AI coding tools assisted with parts of code drafting, refactoring, debugging investigation, and technical documentation structuring during this project. All system architecture decisions, node responsibilities, ROS 2 topic wiring, Gazebo simulation testing, debugging verification, and behavior evaluations were human-guided, reviewed, and tested directly in the live simulation environment.
