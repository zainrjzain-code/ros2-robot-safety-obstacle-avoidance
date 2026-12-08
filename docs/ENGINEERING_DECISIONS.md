# Engineering Decisions

1. **Velocity Isolation (`/cmd_vel_raw` -> `/cmd_vel`)**: Separating operator input from actuator output guarantees that `safety_controller` is the single authority driving the robot wheels.
2. **Front Detection Cone (`-30 deg` to `+30 deg`)**: Focusing on a 60-degree forward corridor detects obstacles directly in the robot's path while ignoring side curbs and sidewalks along the test road.
3. **REP-117 `+inf` vs `NaN` Handling**: Rays returning `+inf` represent valid open space beyond `range_max` (12.0 m) and are reported as `front_min_distance = -1.0` with `sensor_data_valid = true`. Empty scans or all-`NaN` readings set `sensor_data_valid = false` and trigger an immediate fail-safe `STOP`.
4. **Monotonic Clock Watchdogs**: Using `time.monotonic()` for `sensor_timeout` (`1.0 s`) and `cmd_timeout` (`0.5 s`) prevents wall-clock jumps from affecting safety timers.
5. **Custom `arrow_teleop` Node**: Standard `teleop_twist_keyboard` publishes directly to `/cmd_vel` and suffers from split arrow-key escape sequences over noVNC. `arrow_teleop` publishes exclusively to `/cmd_vel_raw` and buffers multi-byte ANSI sequences cleanly.
6. **Portable Gazebo World**: Bundled `practice_road.world` inside `src/my_mobile_robot/worlds/` so `sim.launch.py` resolves it via `get_package_share_directory` instead of a hardcoded home path.
