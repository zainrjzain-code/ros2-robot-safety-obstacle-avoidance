# Installation & Setup Guide

## Prerequisites

- **OS**: Ubuntu 22.04 LTS (Jammy Jellyfish)
- **ROS 2**: ROS 2 Humble Hawksbill (`ros-humble-desktop`)
- **Simulator**: Gazebo Classic 11 (`ros-humble-gazebo-ros-pkgs`)
- **Tools**: `colcon`, `xacro`, `robot_state_publisher`, Python 3.10+

## 1. Install ROS 2 Dependencies

```bash
sudo apt update
sudo apt install -y   ros-humble-gazebo-ros-pkgs   ros-humble-xacro   ros-humble-robot-state-publisher   python3-colcon-common-extensions
```

## 2. Clone the Repository

```bash
mkdir -p ~/ros2_safety_ws
cd ~/ros2_safety_ws
git clone https://github.com/zainrjzain-code/ros2-robot-safety-obstacle-avoidance.git .
```

## 3. Build All Packages

Build `robot_safety_interfaces` first (or all packages together â€” `colcon` resolves package order automatically):

```bash
source /opt/ros/humble/setup.bash
colcon build --packages-select robot_safety_interfaces robot_safety_system my_mobile_robot
```

## 4. Source the Workspace

```bash
source install/setup.bash
```

Verify that the custom message interface is registered:

```bash
ros2 interface show robot_safety_interfaces/msg/ObstacleStatus
```
