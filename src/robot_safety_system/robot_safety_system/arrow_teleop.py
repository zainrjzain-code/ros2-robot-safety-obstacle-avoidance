"""Keyboard Teleoperation Node (Arrow Keys / WASD -> /cmd_vel_raw).

Publishes raw velocity requests to ``/cmd_vel_raw`` instead of ``/cmd_vel`` so
every operator command passes through the ``safety_controller`` before reaching
the robot's differential-drive controller.
"""

import select
import sys
import termios
import tty
from typing import List, Optional

import rclpy
from rclpy.node import Node
from geometry_msgs.msg import Twist


HELP_MSG = """
=============================================
  Arrow-Key / WASD Teleop -> /cmd_vel_raw
=============================================
  Up Arrow    / w / i : Forward
  Down Arrow  / s / , : Backward
  Left Arrow  / a / j : Turn Left
  Right Arrow / d / l : Turn Right
  Space / k           : Stop
  q / z               : Linear speed  +0.1 / -0.1
  e / c               : Angular speed +0.1 / -0.1
  + / -               : Both speeds   +0.1 / -0.1
  Ctrl+C              : Quit
=============================================
(Hold a key to keep moving; releasing triggers command timeout stop)
"""


def read_key(timeout: float = 0.15) -> Optional[str]:
    """Read a single keypress or ANSI arrow escape sequence without blocking.

    Handles split escape sequences cleanly over high-latency noVNC sessions so
    arrow keys never misfire as plain letters.
    """
    ready, _, _ = select.select([sys.stdin], [], [], timeout)
    if not ready:
        return None

    ch = sys.stdin.read(1)
    if ch == '\x1b':
        # Read full ANSI escape sequence (e.g., ESC [ A for Up Arrow)
        r2, _, _ = select.select([sys.stdin], [], [], 0.10)
        if not r2:
            return None
        ch2 = sys.stdin.read(1)
        if ch2 in ('[', 'O'):
            r3, _, _ = select.select([sys.stdin], [], [], 0.10)
            if r3:
                ch3 = sys.stdin.read(1)
                return '\x1b[' + ch3
        return None

    # Ignore stray '[' or uppercase ANSI arrow terminators (A/B/C/D)
    # so split escape sequences never accidentally trigger turning keys
    if ch in ('[', 'A', 'B', 'C', 'D'):
        return None

    return ch


def main(args: Optional[List[str]] = None) -> None:
    rclpy.init(args=args)
    node = Node('arrow_teleop')

    # Default speeds can be overridden via ROS 2 parameters
    node.declare_parameter('linear_speed', 0.6)
    node.declare_parameter('angular_speed', 1.0)

    linear_speed = float(node.get_parameter('linear_speed').value)
    angular_speed = float(node.get_parameter('angular_speed').value)

    # Publish ONLY to /cmd_vel_raw so safety_controller always guards /cmd_vel
    pub = node.create_publisher(Twist, '/cmd_vel_raw', 10)

    print(HELP_MSG)
    print(f'Current speed: linear={linear_speed:.2f} m/s, angular={angular_speed:.2f} rad/s')

    old_settings = termios.tcgetattr(sys.stdin)
    try:
        tty.setraw(sys.stdin.fileno())
        while rclpy.ok():
            key = read_key(timeout=0.15)
            msg = Twist()

            if key is None:
                continue
            elif key == '\x03':  # Ctrl+C
                pub.publish(Twist())
                break
            elif key in ('\x1b[A', 'w', 'i'):       # Up / Forward
                msg.linear.x = linear_speed
                msg.angular.z = 0.0
            elif key in ('\x1b[B', 's', ','):       # Down / Backward
                msg.linear.x = -linear_speed
                msg.angular.z = 0.0
            elif key in ('\x1b[D', 'a', 'j'):       # Left
                msg.linear.x = 0.0
                msg.angular.z = angular_speed
            elif key in ('\x1b[C', 'd', 'l'):       # Right
                msg.linear.x = 0.0
                msg.angular.z = -angular_speed
            elif key in (' ', 'k'):                 # Stop
                msg.linear.x = 0.0
                msg.angular.z = 0.0
            elif key == 'q':
                linear_speed = round(linear_speed + 0.1, 2)
                sys.stdout.write(f'\rSpeed: linear={linear_speed:.2f} m/s, angular={angular_speed:.2f} rad/s   ')
                sys.stdout.flush()
                continue
            elif key == 'z':
                linear_speed = max(0.0, round(linear_speed - 0.1, 2))
                sys.stdout.write(f'\rSpeed: linear={linear_speed:.2f} m/s, angular={angular_speed:.2f} rad/s   ')
                sys.stdout.flush()
                continue
            elif key == 'e':
                angular_speed = round(angular_speed + 0.1, 2)
                sys.stdout.write(f'\rSpeed: linear={linear_speed:.2f} m/s, angular={angular_speed:.2f} rad/s   ')
                sys.stdout.flush()
                continue
            elif key == 'c':
                angular_speed = max(0.0, round(angular_speed - 0.1, 2))
                sys.stdout.write(f'\rSpeed: linear={linear_speed:.2f} m/s, angular={angular_speed:.2f} rad/s   ')
                sys.stdout.flush()
                continue
            elif key in ('+', '='):
                linear_speed = round(linear_speed + 0.1, 2)
                angular_speed = round(angular_speed + 0.1, 2)
                sys.stdout.write(f'\rSpeed: linear={linear_speed:.2f} m/s, angular={angular_speed:.2f} rad/s   ')
                sys.stdout.flush()
                continue
            elif key in ('-', '_'):
                linear_speed = max(0.0, round(linear_speed - 0.1, 2))
                angular_speed = max(0.0, round(angular_speed - 0.1, 2))
                sys.stdout.write(f'\rSpeed: linear={linear_speed:.2f} m/s, angular={angular_speed:.2f} rad/s   ')
                sys.stdout.flush()
                continue
            else:
                continue

            pub.publish(msg)
    finally:
        termios.tcsetattr(sys.stdin, termios.TCSADRAIN, old_settings)
        pub.publish(Twist())
        print('\nStopped.')
        node.destroy_node()
        rclpy.shutdown()


if __name__ == '__main__':
    main()
