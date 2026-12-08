# Custom message published by obstacle_detector on /obstacle_status
std_msgs/Header header          # Timestamp and sensor frame ID (lidar_link)
bool sensor_data_valid          # True if valid front LiDAR readings were received
bool obstacle_detected          # True if a front obstacle is within obstacle_threshold (1.0 m)
float32 front_min_distance      # Closest front obstacle distance in meters (-1.0 if clear or invalid)
string status_message           # Short human-readable summary of front detection state
