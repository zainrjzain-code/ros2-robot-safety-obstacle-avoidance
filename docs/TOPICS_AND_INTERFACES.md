# ROS 2 Topics & Custom Interfaces

## Topic Reference

| Topic | Message Type | Publisher | Subscriber | QoS | Purpose |
|---|---|---|---|---|---|
| `/scan` | `sensor_msgs/msg/LaserScan` | `gazebo_ros_lidar` | `obstacle_detector` | `BEST_EFFORT` | 2D LiDAR scans (`10 Hz`, `0.15 - 12.0 m`) |
| `/obstacle_status` | `robot_safety_interfaces/msg/ObstacleStatus` | `obstacle_detector` | `safety_controller` | `RELIABLE` (10) | Front obstacle distance & sensor validity |
| `/cmd_vel_raw` | `geometry_msgs/msg/Twist` | `arrow_teleop` | `safety_controller` | `RELIABLE` (10) | Unverified operator velocity request |
| `/cmd_vel` | `geometry_msgs/msg/Twist` | `safety_controller` | `diff_drive_controller` | `RELIABLE` (10) | Verified safe velocity command |
| `/safety_status` | `std_msgs/msg/String` | `safety_controller` | `safety_status_reporter` | `RELIABLE` (10) | Human-readable `STOP` / `SLOW` / `ALLOW` state |

## Custom Message: `ObstacleStatus.msg`

```text
std_msgs/Header header          # Timestamp and frame_id (lidar_link)
bool sensor_data_valid          # True if valid front LiDAR rays were received
bool obstacle_detected          # True if front_min_distance <= 1.0 m
float32 front_min_distance      # Closest front hit in meters (-1.0 if clear or invalid)
string status_message           # Short summary of front detection status
```
