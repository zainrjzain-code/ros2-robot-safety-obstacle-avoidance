# Future Improvements

1. **Direction-Aware Rear & 360-Degree Protection**: Extend `ObstacleStatus.msg`, `obstacle_detector.py`, and `safety_controller.py` to monitor rear (`+/-180 deg`) and side sectors so reverse and turning maneuvers are also protected.
2. **YAML Parameter Configuration**: Expose `stop_distance`, `slow_distance`, `slow_factor`, and cone angles as ROS 2 parameters loaded from YAML.
3. **Speed-Dependent Braking Zones**: Scale safety distances dynamically based on current robot velocity.
4. **3D Sensor Fusion**: Combine 2D LiDAR with the robot's depth camera for low or overhanging obstacles.
5. **Nav2 Integration & Automated CI**: Route Nav2 velocity commands through `/cmd_vel_raw` and add `pytest` / `launch_testing` regression suites.
