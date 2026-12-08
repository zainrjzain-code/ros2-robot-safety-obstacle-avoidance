"""Node 3: Safety Status Reporter.

Subscribes to /safety_status and logs readable safety state transitions to the
terminal while filtering out consecutive duplicate messages.
"""

import rclpy
from rclpy.node import Node
from std_msgs.msg import String


class SafetyStatusReporter(Node):
    """Prints human-readable STOP, SLOW, and ALLOW transitions without spam."""

    def __init__(self):
        super().__init__('safety_status_reporter')

        # Remember the last printed status so identical 10 Hz messages are skipped
        self.last_status = None

        # Subscribe to safety decisions published by safety_controller
        self.status_subscriber = self.create_subscription(
            String,
            '/safety_status',
            self.status_callback,
            10,
        )

        self.get_logger().info('Safety Status Reporter Started')

    def status_callback(self, msg: String):
        """Log the safety status only when it changes from the previous message."""
        if msg.data != self.last_status:
            self.last_status = msg.data
            if msg.data.startswith('STOP'):
                self.get_logger().warn(f'[SAFETY] {msg.data}')
            elif msg.data.startswith('SLOW'):
                self.get_logger().info(f'[SAFETY] {msg.data}')
            else:
                self.get_logger().info(f'[SAFETY] {msg.data}')


def main(args=None):
    rclpy.init(args=args)
    node = SafetyStatusReporter()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == '__main__':
    main()
