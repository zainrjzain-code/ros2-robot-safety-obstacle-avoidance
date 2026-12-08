# Future Improvements

1. **Full 360-Degree Side-Sector Protection**: Add left (`+30Â°` to `+150Â°`) and right (`-150Â°` to `-30Â°`) sector monitoring for tighter corridor and turning clearance.
2. **Dynamic Speed-Dependent Safety Zones**: Scale `stop_distance` and `slow_distance` dynamically based on current robot velocity (braking distance `v^2 / (2a)`).
3. **3D Sensor Fusion (LiDAR + Depth Camera / Ultrasonic)**: Combine the 2D planar LiDAR with the robot's optional depth camera (`enable_depth_camera:=true`) to detect low-profile or overhanging obstacles outside the LiDAR scan plane.
4. **Nav2 Integration**: Connect Nav2's `controller_server` output to `/cmd_vel_raw` (or integrate with `nav2_collision_monitor`) for autonomous waypoint navigation under the same safety layer.
5. **Automated CI & `launch_testing`**: Add ROS 2 `pytest` / `launch_testing` unit and integration suites for automated regression checks on every pull request.
6. **Physical Robot Deployment**: Calibrate wheel friction, braking latency, and real-world LiDAR noise profiles on a physical differential-drive platform with a hardware E-stop relay.
