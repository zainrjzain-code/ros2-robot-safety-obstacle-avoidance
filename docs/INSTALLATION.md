# Installation & Setup

## Prerequisites

- Ubuntu 22.04 LTS
- ROS 2 Humble Hawksbill (`ros-humble-desktop`)
- Gazebo Classic 11 (`ros-humble-gazebo-ros-pkgs`)

## Setup Steps

```bash
sudo apt update
sudo apt install -y   ros-humble-gazebo-ros-pkgs   ros-humble-xacro   ros-humble-robot-state-publisher   python3-colcon-common-extensions

mkdir -p ~/ros2_safety_ws && cd ~/ros2_safety_ws
git clone https://github.com/zainrjzain-code/ros2-robot-safety-obstacle-avoidance.git .

source /opt/ros/humble/setup.bash
colcon build --packages-select robot_safety_interfaces robot_safety_system my_mobile_robot
source install/setup.bash
```
