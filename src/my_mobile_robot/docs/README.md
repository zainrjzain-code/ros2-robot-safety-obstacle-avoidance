# my_mobile_robot — Modular ROS 2 Humble Mobile Robot (Gazebo Classic)

## Package Layout

- `urdf/properties.xacro` — Single source of truth for dimensions, masses, wheel separation, and sensor mounting poses.
- `urdf/inertial_macros.xacro` — Box, cylinder, and sphere inertia tensor formulas.
- `urdf/robot_core.xacro` — Chassis (`base_link`), ground projection (`base_footprint`), two driven wheels (`left_wheel_joint`, `right_wheel_joint`), and front caster wheel.
- `urdf/sensors.xacro` — 2D LiDAR (`lidar_link`), RGB Camera (`camera_link` + `camera_optical_link`), IMU (`imu_link`), and optional Depth Camera (`depth_camera_link`).
- `urdf/gazebo_plugins.xacro` — Gazebo Classic ROS 2 plugins (`diff_drive`, `joint_state_publisher`, `ray_sensor`, `camera`, `imu_sensor`).
- `urdf/robot.urdf.xacro` — Top-level Xacro assembly.
- `launch/sim.launch.py` — Starts Gazebo Classic with your existing `practice_road.world`, `robot_state_publisher`, and spawns the robot.
- `launch/rviz.launch.py` — Opens RViz2 preconfigured for RobotModel, TF, `/scan`, `/odom`, and `/camera/image_raw`.

## Running the Simulation

```bash
source /opt/ros/humble/setup.bash
source ~/ros2_ws/install/setup.bash

# 1. Launch Gazebo Classic with your existing road world + robot
ros2 launch my_mobile_robot sim.launch.py

# Optional: enable the depth camera
ros2 launch my_mobile_robot sim.launch.py enable_depth_camera:=true

# 2. Drive the robot with your keyboard (in a new terminal)
ros2 run teleop_twist_keyboard teleop_twist_keyboard

# 3. Visualize robot, TF, LiDAR, camera, and odometry in RViz2 (in a new terminal)
ros2 launch my_mobile_robot rviz.launch.py
```

## ROS 2 Topics & TF Tree

- **Control:** `/cmd_vel` (`geometry_msgs/msg/Twist`)
- **Odometry:** `/odom` (`nav_msgs/msg/Odometry`)
- **Wheel Encoders:** `/joint_states` (`sensor_msgs/msg/JointState`)
- **2D LiDAR (360°):** `/scan` (`sensor_msgs/msg/LaserScan`)
- **RGB Camera:** `/camera/image_raw` (`sensor_msgs/msg/Image`), `/camera/camera_info` (`sensor_msgs/msg/CameraInfo`)
- **IMU:** `/imu/data` (`sensor_msgs/msg/Imu`)
- **TF Tree:** `odom -> base_footprint -> base_link -> {left_wheel_link, right_wheel_link, caster_wheel_link, lidar_mount_link -> lidar_link, camera_link -> camera_optical_link, imu_link}`

## Future Upgrades

### 1. Replacing Primitives with FreeCAD Meshes
Export your parts from FreeCAD as `.dae` or `.stl` into `my_mobile_robot/meshes/` (and install `meshes` in `CMakeLists.txt`). In `urdf/robot_core.xacro`, replace only the `<visual><geometry>` tags with `<mesh filename="package://my_mobile_robot/meshes/chassis.dae"/>`. Keep the simple `<collision>` primitives for fast, stable physics.

### 2. Upgrading to 4-Wheel Ackermann Steering
- Replace the 2-wheel + caster joints in `urdf/robot_core.xacro` with rear driven wheels + front steering knuckle joints (`revolute`) + front wheel joints (`continuous`).
- Swap `libgazebo_ros_diff_drive.so` in `urdf/gazebo_plugins.xacro` for `libgazebo_ros_ackermann_drive.so` (already installed in your container!).
- `urdf/sensors.xacro` and all ROS 2 sensor topics (`/scan`, `/camera/*`, `/imu/data`) stay unchanged!
