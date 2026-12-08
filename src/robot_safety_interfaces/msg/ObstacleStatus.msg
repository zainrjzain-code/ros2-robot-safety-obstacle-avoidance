# Direction-aware obstacle detection status published by obstacle_detector on /obstacle_status.
std_msgs/Header header

# Overall LiDAR scan health and combined obstacle alert
bool sensor_data_valid
bool obstacle_detected

# Front sector (-front_angle_deg to +front_angle_deg around robot +X axis)
bool front_data_valid
bool front_obstacle_detected
float32 front_min_distance

# Rear sector (around robot -X axis, +-180 deg)
bool rear_data_valid
bool rear_obstacle_detected
float32 rear_min_distance

# Human-readable summary of front and rear obstacle status
string status_message
