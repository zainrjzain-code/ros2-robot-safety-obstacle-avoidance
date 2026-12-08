"""Node 2: Direction-Aware Robot Safety Controller.

Sits between velocity command sources (teleop / planner on ``/cmd_vel_raw``)
and the robot's differential-drive controller (``/cmd_vel``). Uses front and
rear LiDAR obstacle distances from ``/obstacle_status`` to decide whether to
ALLOW, SLOW, or STOP the robot safely, and publishes human-readable decisions
on ``/safety_status``.
"""

import math
import time
from typing import List, Optional

import rclpy
from rclpy.node import Node
from geometry_msgs.msg import Twist
from std_msgs.msg import String

from robot_safety_interfaces.msg import ObstacleStatus


class SafetyController(Node):
    """Filters raw velocity commands using direction-aware obstacle protection."""

    def __init__(self) -> None:
        super().__init__('safety_controller')

        # Declare configurable safety thresholds and watchdogs (YAML-overridable)
        # stop_distance: distance (m) below which movement toward an obstacle is blocked.
        # Note: LiDAR is mounted at x=+0.05 m on a 0.60 m chassis (0.25 m to front bumper,
        # 0.35 m to rear bumper), so 0.55 m provides >=0.20 m physical clearance on both ends.
        self.declare_parameter('stop_distance', 0.55)
        # slow_distance: distance (m) below which linear speed is scaled down
        self.declare_parameter('slow_distance', 1.10)
        # turn_stop_distance: minimum clearance (m) required for safe in-place rotation
        self.declare_parameter('turn_stop_distance', 0.45)
        # slow_factor: speed multiplier applied in the SLOW zone (0.0 to 1.0)
        self.declare_parameter('slow_factor', 0.30)

        # Watchdog timeouts (seconds): if inputs stop arriving, default to STOP
        self.declare_parameter('sensor_timeout', 1.0)
        self.declare_parameter('cmd_timeout', 0.5)

        # Velocity sanity clamps (prevent runaway or NaN commands)
        self.declare_parameter('max_linear_speed', 1.5)
        self.declare_parameter('max_angular_speed', 2.0)

        # Safety control loop frequency (Hz)
        self.declare_parameter('control_rate_hz', 10.0)

        self.stop_distance: float = float(self.get_parameter('stop_distance').value)
        self.slow_distance: float = float(self.get_parameter('slow_distance').value)
        self.turn_stop_distance: float = float(
            self.get_parameter('turn_stop_distance').value
        )
        self.slow_factor: float = float(self.get_parameter('slow_factor').value)
        self.sensor_timeout: float = float(self.get_parameter('sensor_timeout').value)
        self.cmd_timeout: float = float(self.get_parameter('cmd_timeout').value)
        self.max_linear_speed: float = float(
            self.get_parameter('max_linear_speed').value
        )
        self.max_angular_speed: float = float(
            self.get_parameter('max_angular_speed').value
        )
        control_rate_hz: float = float(self.get_parameter('control_rate_hz').value)

        # Latest obstacle status received from Node 1 (obstacle_detector)
        self.sensor_data_valid: bool = False
        self.front_data_valid: bool = False
        self.rear_data_valid: bool = False
        self.front_min_distance: float = -1.0
        self.rear_min_distance: float = -1.0
        self.last_obstacle_time: Optional[float] = None

        # Latest requested velocity command from teleop or planner
        self.requested_cmd: Twist = Twist()
        self.last_cmd_time: Optional[float] = None

        # Subscribe to processed LiDAR obstacle status
        self.obstacle_subscriber = self.create_subscription(
            ObstacleStatus,
            '/obstacle_status',
            self.obstacle_callback,
            10,
        )

        # Subscribe to unverified raw velocity commands (never connect teleop directly to /cmd_vel)
        self.cmd_subscriber = self.create_subscription(
            Twist,
            '/cmd_vel_raw',
            self.cmd_callback,
            10,
        )

        # Publish verified safe velocity commands to the Gazebo diff-drive controller
        self.cmd_publisher = self.create_publisher(Twist, '/cmd_vel', 10)

        # Publish human-readable safety decision for safety_status_reporter
        self.status_publisher = self.create_publisher(String, '/safety_status', 10)

        # Periodic safety evaluation loop (default 10 Hz -> 0.1 s period)
        timer_period = 1.0 / max(control_rate_hz, 1.0)
        self.control_timer = self.create_timer(timer_period, self.safety_callback)

        self.get_logger().info(
            'Safety Controller Started '
            f'(stop={self.stop_distance:.2f} m, slow={self.slow_distance:.2f} m, '
            f'turn_stop={self.turn_stop_distance:.2f} m, slow_factor={self.slow_factor:.2f})'
        )

    def obstacle_callback(self, msg: ObstacleStatus) -> None:
        """Store the newest front/rear obstacle measurements and arrival timestamp."""
        self.sensor_data_valid = bool(msg.sensor_data_valid)
        self.front_data_valid = bool(msg.front_data_valid)
        self.rear_data_valid = bool(msg.rear_data_valid)
        self.front_min_distance = float(msg.front_min_distance)
        self.rear_min_distance = float(msg.rear_min_distance)
        self.last_obstacle_time = time.monotonic()

    def cmd_callback(self, msg: Twist) -> None:
        """Store the newest requested velocity command and arrival timestamp."""
        self.requested_cmd = msg
        self.last_cmd_time = time.monotonic()

    def _sanitize_velocity(self, value: float, limit: float) -> float:
        """Return 0.0 for NaN/inf inputs, otherwise clamp within [-limit, +limit]."""
        if not math.isfinite(value):
            return 0.0
        return max(-limit, min(limit, value))

    def _closest_known_distance(self) -> float:
        """Return the smallest positive finite distance among front and rear, or -1.0."""
        candidates = [
            d for d in (self.front_min_distance, self.rear_min_distance) if d > 0.0
        ]
        return min(candidates) if candidates else -1.0

    def safety_callback(self) -> None:
        """Run the direction-aware safety state machine and publish /cmd_vel + /safety_status."""
        now = time.monotonic()
        safe_cmd = Twist()

        # Check watchdog timers (monotonic clock is immune to wall-clock jumps)
        sensor_fresh = (
            self.last_obstacle_time is not None
            and (now - self.last_obstacle_time) <= self.sensor_timeout
        )
        cmd_fresh = (
            self.last_cmd_time is not None
            and (now - self.last_cmd_time) <= self.cmd_timeout
        )

        # 1. Fail-safe checks: never move if sensor data is missing, stale, or invalid
        if not sensor_fresh:
            status = 'STOP: Sensor data missing or stale'
        elif not self.sensor_data_valid:
            status = 'STOP: Sensor data invalid'
        elif not cmd_fresh:
            status = 'STOP: Command timeout (no recent /cmd_vel_raw)'
        else:
            requested_speed = self._sanitize_velocity(
                self.requested_cmd.linear.x, self.max_linear_speed
            )
            requested_turn = self._sanitize_velocity(
                self.requested_cmd.angular.z, self.max_angular_speed
            )

            # 2. Stationary request
            if abs(requested_speed) < 1e-4 and abs(requested_turn) < 1e-4:
                status = 'ALLOW: Stationary (zero velocity requested)'

            # 3. Forward movement -> check FRONT sector
            elif requested_speed > 0.0:
                if not self.front_data_valid:
                    status = 'STOP: Front sensor data invalid'
                elif (
                    self.front_min_distance > 0.0
                    and self.front_min_distance <= self.stop_distance
                ):
                    status = (
                        f'STOP: Front obstacle too close '
                        f'({self.front_min_distance:.2f} m)'
                    )
                elif (
                    self.front_min_distance > 0.0
                    and self.front_min_distance <= self.slow_distance
                ):
                    safe_cmd.linear.x = requested_speed * self.slow_factor
                    safe_cmd.angular.z = requested_turn
                    status = (
                        f'SLOW: Front obstacle nearby '
                        f'({self.front_min_distance:.2f} m)'
                    )
                else:
                    safe_cmd.linear.x = requested_speed
                    safe_cmd.angular.z = requested_turn
                    status = 'ALLOW: Front path is clear'

            # 4. Reverse movement -> check REAR sector
            elif requested_speed < 0.0:
                if not self.rear_data_valid:
                    status = 'STOP: Rear sensor data invalid'
                elif (
                    self.rear_min_distance > 0.0
                    and self.rear_min_distance <= self.stop_distance
                ):
                    status = (
                        f'STOP: Rear obstacle too close '
                        f'({self.rear_min_distance:.2f} m)'
                    )
                elif (
                    self.rear_min_distance > 0.0
                    and self.rear_min_distance <= self.slow_distance
                ):
                    safe_cmd.linear.x = requested_speed * self.slow_factor
                    safe_cmd.angular.z = requested_turn
                    status = (
                        f'SLOW: Rear obstacle nearby '
                        f'({self.rear_min_distance:.2f} m)'
                    )
                else:
                    safe_cmd.linear.x = requested_speed
                    safe_cmd.angular.z = requested_turn
                    status = 'ALLOW: Rear path is clear'

            # 5. In-place turning -> check closest obstacle across front & rear sectors
            else:
                nearest = self._closest_known_distance()
                if nearest > 0.0 and nearest <= self.turn_stop_distance:
                    status = (
                        f'STOP: Obstacle too close to turn safely ({nearest:.2f} m)'
                    )
                elif nearest > 0.0 and nearest <= self.slow_distance:
                    safe_cmd.angular.z = requested_turn * self.slow_factor
                    status = f'SLOW: Turning near obstacle ({nearest:.2f} m)'
                else:
                    safe_cmd.angular.z = requested_turn
                    status = 'ALLOW: Turning in place (clear)'

        # Always publish safe velocity (0.0 when stopped) so the robot halts promptly
        self.cmd_publisher.publish(safe_cmd)

        status_msg = String()
        status_msg.data = status
        self.status_publisher.publish(status_msg)


def main(args: Optional[List[str]] = None) -> None:
    rclpy.init(args=args)
    node = SafetyController()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        # Publish a final zero-velocity stop command on clean shutdown
        node.cmd_publisher.publish(Twist())
        node.destroy_node()
        rclpy.shutdown()


if __name__ == '__main__':
    main()
