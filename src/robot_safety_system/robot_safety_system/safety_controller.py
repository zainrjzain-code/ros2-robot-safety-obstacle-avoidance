"""Node 2: Robot Safety Controller.

Acts as the safety gatekeeper between raw velocity commands (/cmd_vel_raw) and
the robot's differential-drive controller (/cmd_vel). Uses front obstacle
distance from /obstacle_status plus sensor and command watchdog timers to
decide whether to STOP, SLOW, or ALLOW movement, and publishes the decision
on /safety_status.
"""

import time

import rclpy
from rclpy.node import Node
from geometry_msgs.msg import Twist
from std_msgs.msg import String

from robot_safety_interfaces.msg import ObstacleStatus


class SafetyController(Node):
    """Filters raw velocity commands into safe /cmd_vel outputs at 10 Hz."""

    def __init__(self):
        super().__init__('safety_controller')

        # Distance thresholds (meters) and speed reduction multiplier
        self.stop_distance = 0.5   # Immediate stop when obstacle is <= 0.5 m
        self.slow_distance = 1.0   # Reduce linear speed when obstacle is <= 1.0 m
        self.slow_factor = 0.3     # Multiply linear speed by 0.3 in the SLOW zone

        # Watchdog timeouts (seconds) to ensure fail-safe stopping if inputs stop
        self.sensor_timeout = 1.0  # Max allowed age of /obstacle_status
        self.cmd_timeout = 0.5     # Max allowed age of /cmd_vel_raw

        # Latest obstacle status received from Node 1 (obstacle_detector)
        self.sensor_data_valid = False
        self.obstacle_detected = False
        self.front_min_distance = -1.0
        self.last_obstacle_time = None

        # Latest raw velocity command received from teleop or a planner
        self.requested_cmd = Twist()
        self.last_cmd_time = None

        # Subscribe to processed LiDAR obstacle data
        self.obstacle_subscriber = self.create_subscription(
            ObstacleStatus,
            '/obstacle_status',
            self.obstacle_callback,
            10,
        )

        # Subscribe to raw velocity requests (isolated from /cmd_vel for safety)
        self.cmd_subscriber = self.create_subscription(
            Twist,
            '/cmd_vel_raw',
            self.cmd_callback,
            10,
        )

        # Publish verified safe velocity commands to the robot controller
        self.cmd_publisher = self.create_publisher(Twist, '/cmd_vel', 10)

        # Publish human-readable safety state for Node 3 (safety_status_reporter)
        self.status_publisher = self.create_publisher(String, '/safety_status', 10)

        # Run the safety decision loop at 10 Hz (every 0.1 seconds)
        self.control_timer = self.create_timer(0.1, self.safety_callback)

        self.get_logger().info('Safety Controller Started')

    def obstacle_callback(self, msg: ObstacleStatus):
        """Store the newest obstacle distance and update the sensor timestamp."""
        self.sensor_data_valid = msg.sensor_data_valid
        self.obstacle_detected = msg.obstacle_detected
        self.front_min_distance = msg.front_min_distance
        self.last_obstacle_time = time.monotonic()

    def cmd_callback(self, msg: Twist):
        """Store the newest raw velocity request and update the command timestamp."""
        self.requested_cmd = msg
        self.last_cmd_time = time.monotonic()

    def safety_callback(self):
        """Evaluate sensor health, command freshness, and obstacle distance."""
        now = time.monotonic()
        safe_cmd = Twist()

        # Check watchdog timers using monotonic time (unaffected by system clock jumps)
        sensor_fresh = (
            self.last_obstacle_time is not None
            and (now - self.last_obstacle_time) <= self.sensor_timeout
        )
        cmd_fresh = (
            self.last_cmd_time is not None
            and (now - self.last_cmd_time) <= self.cmd_timeout
        )

        # Fail-safe priority: stop if sensor is missing/invalid or command timed out
        if not sensor_fresh:
            status = 'STOP: Sensor data missing or stale'
        elif not self.sensor_data_valid:
            status = 'STOP: Sensor data invalid'
        elif not cmd_fresh:
            status = 'STOP: Command timeout (no recent /cmd_vel_raw)'
        else:
            requested_speed = self.requested_cmd.linear.x
            requested_turn = self.requested_cmd.angular.z

            # Evaluate front obstacle distance against STOP and SLOW zones
            if self.front_min_distance > 0.0 and self.front_min_distance <= self.stop_distance:
                safe_cmd.linear.x = 0.0
                safe_cmd.angular.z = 0.0
                status = f'STOP: Obstacle too close ({self.front_min_distance:.2f} m)'
            elif self.front_min_distance > 0.0 and self.front_min_distance <= self.slow_distance:
                safe_cmd.linear.x = requested_speed * self.slow_factor
                safe_cmd.angular.z = requested_turn
                status = f'SLOW: Obstacle nearby ({self.front_min_distance:.2f} m)'
            else:
                # Either front_min_distance > slow_distance OR no obstacle within range (-1.0)
                safe_cmd.linear.x = requested_speed
                safe_cmd.angular.z = requested_turn
                status = 'ALLOW: Path is clear'

        # Publish the safe velocity (0.0 on any STOP condition)
        self.cmd_publisher.publish(safe_cmd)

        # Publish the corresponding safety status string
        status_msg = String()
        status_msg.data = status
        self.status_publisher.publish(status_msg)


def main(args=None):
    rclpy.init(args=args)
    node = SafetyController()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == '__main__':
    main()
