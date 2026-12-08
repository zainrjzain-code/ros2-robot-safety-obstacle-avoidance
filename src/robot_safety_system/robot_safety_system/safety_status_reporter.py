"""Node 3: Safety Status Reporter.

Subscribes to ``/safety_status`` and prints clean, readable terminal logs
whenever the safety state changes. Suppresses consecutive duplicate messages
so operators can monitor STOP, SLOW, and ALLOW transitions without log spam.
"""

from typing import List, Optional

import rclpy
from rclpy.node import Node
from std_msgs.msg import String


class SafetyStatusReporter(Node):
    """Displays deduplicated human-readable safety state transitions."""

    def __init__(self) -> None:
        super().__init__('safety_status_reporter')

        # Track the last printed message so identical 10 Hz updates are not repeated
        self.last_status: Optional[str] = None

        # Subscribe to safety decisions published by safety_controller
        self.status_subscriber = self.create_subscription(
            String,
            '/safety_status',
            self.status_callback,
            10,
        )

        self.get_logger().info('Safety Status Reporter Started (listening on /safety_status)')

    def status_callback(self, msg: String) -> None:
        """Print status updates only when the safety message changes."""
        if msg.data == self.last_status:
            return

        self.last_status = msg.data

        if msg.data.startswith('STOP'):
            self.get_logger().warn(f'[STOP]  {msg.data}')
        elif msg.data.startswith('SLOW'):
            self.get_logger().info(f'[SLOW]  {msg.data}')
        else:
            self.get_logger().info(f'[ALLOW] {msg.data}')


def main(args: Optional[List[str]] = None) -> None:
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
