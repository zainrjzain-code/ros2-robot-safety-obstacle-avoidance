# ROS 2 Topics & Custom Interfaces

## Topic Reference Table

| Topic | Message Type | Publisher(s) | Subscriber(s) | QoS | Purpose |
|---|---|---|---|---|---|
| `/scan` | `sensor_msgs/msg/LaserScan` | `gazebo_ros_lidar` | `obstacle_detector` | `BEST_EFFORT` (`sensor_data`) | 360-degree 2D LiDAR distance readings (10 Hz, 0.15â€“12.0 m) |
| `/obstacle_status` | `robot_safety_interfaces/msg/ObstacleStatus` | `obstacle_detector` | `safety_controller` | `RELIABLE` (depth 10) | Front & rear minimum distances, validity flags, and obstacle alerts |
| `/cmd_vel_raw` | `geometry_msgs/msg/Twist` | `arrow_teleop` (or planner) | `safety_controller` | `RELIABLE` (depth 10) | Unverified requested velocity from human operator or autonomy |
| `/cmd_vel` | `geometry_msgs/msg/Twist` | `safety_controller` (sole publisher) | `diff_drive_controller` | `RELIABLE` (depth 10) | Verified safe velocity command sent to the 4WD robot |
| `/safety_status` | `std_msgs/msg/String` | `safety_controller` | `safety_status_reporter` | `RELIABLE` (depth 10) | Human-readable `ALLOW` / `SLOW` / `STOP` safety decision |
| `/odom` | `nav_msgs/msg/Odometry` | `diff_drive_controller` | Evaluation / Nav tools | `RELIABLE` | Robot pose and velocity feedback from simulated wheel encoders |

## Custom Message: `robot_safety_interfaces/msg/ObstacleStatus`

```text
std_msgs/Header header
bool sensor_data_valid
bool obstacle_detected
bool front_data_valid
bool front_obstacle_detected
float32 front_min_distance
bool rear_data_valid
bool rear_obstacle_detected
float32 rear_min_distance
string status_message
```

### Field Conventions

- `front_min_distance` / `rear_min_distance`:
  - **Positive finite float (m)**: Closest detected obstacle inside that angular sector.
  - **`-1.0`**: Either the sector is completely clear (all rays returned REP-117 `+inf`, with `*_data_valid = true`), or no valid rays were received (`*_data_valid = false`).
- `sensor_data_valid`: `true` only when `LaserScan` metadata is valid **and** both front and rear sectors contain valid readings.
