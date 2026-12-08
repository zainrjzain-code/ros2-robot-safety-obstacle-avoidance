"""Node 1: Front LiDAR Obstacle Detector.

Subscribes to 2D LiDAR scans on /scan, inspects rays inside the front cone
(-30 deg to +30 deg around the robot's +X axis), finds the closest obstacle
distance, and publishes the result on /obstacle_status.
"""

import math

import rclpy
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from sensor_msgs.msg import LaserScan

from robot_safety_interfaces.msg import ObstacleStatus


class ObstacleDetector(Node):
    """Processes /scan LaserScan data to detect obstacles in front of the robot."""

    def __init__(self):
        super().__init__('obstacle_detector')

        # Distance threshold (meters) below which a front obstacle is flagged
        self.obstacle_threshold = 1.0

        # Front detection cone: -30 deg to +30 deg around the robot +X (forward) axis
        self.front_angle = math.radians(30)

        # Subscribe to /scan with sensor_data QoS (BEST_EFFORT) so it matches
        # Gazebo Classic's LiDAR ray sensor without QoS incompatibility
        self.scan_subscriber = self.create_subscription(
            LaserScan,
            '/scan',
            self.scan_callback,
            qos_profile_sensor_data,
        )

        # Publish processed front obstacle status for the safety_controller node
        self.obstacle_publisher = self.create_publisher(
            ObstacleStatus,
            '/obstacle_status',
            10,
        )

        self.get_logger().info('Obstacle Detector Started')

    def scan_callback(self, scan_data: LaserScan):
        """Filter front-sector LiDAR rays and publish an ObstacleStatus message."""
        front_distances = []
        front_clear_inf_count = 0

        # Check that LaserScan metadata is valid before trusting any ray distance
        metadata_valid = (
            len(scan_data.ranges) > 0
            and scan_data.angle_increment > 0.0
            and math.isfinite(scan_data.range_min)
            and math.isfinite(scan_data.range_max)
            and scan_data.range_max > scan_data.range_min
        )

        if metadata_valid:
            for index, distance in enumerate(scan_data.ranges):
                # Calculate the angle of this laser ray in radians
                angle = scan_data.angle_min + (index * scan_data.angle_increment)

                # Only evaluate rays inside the front -30 deg to +30 deg cone
                if abs(angle) <= self.front_angle:
                    if (
                        math.isfinite(distance)
                        and scan_data.range_min <= distance <= scan_data.range_max
                    ):
                        # Valid finite hit within the LiDAR sensor range
                        front_distances.append(distance)
                    elif math.isinf(distance) and distance > 0.0:
                        # REP-117: +inf means a valid ray hit nothing within range_max (open space)
                        front_clear_inf_count += 1

        if front_distances:
            # At least one object was detected inside the front cone
            front_min_distance = float(min(front_distances))
            obstacle_detected = front_min_distance <= self.obstacle_threshold
            status = (
                'Obstacle detected in front'
                if obstacle_detected
                else 'Front area is clear'
            )
            sensor_data_valid = True
        elif front_clear_inf_count > 0:
            # Valid LiDAR scan with no obstacle within range_max.
            # Use -1.0 as a sentinel instead of publishing infinity.
            front_min_distance = -1.0
            obstacle_detected = False
            status = 'Front area clear (no obstacle within LiDAR range)'
            sensor_data_valid = True
        else:
            # Empty scan, bad metadata, or all-NaN readings -> mark sensor invalid
            front_min_distance = -1.0
            obstacle_detected = False
            status = 'No valid front LiDAR readings'
            sensor_data_valid = False

        # Build and publish the custom ObstacleStatus message
        obstacle_msg = ObstacleStatus()
        obstacle_msg.header = scan_data.header
        obstacle_msg.sensor_data_valid = sensor_data_valid
        obstacle_msg.obstacle_detected = obstacle_detected
        obstacle_msg.front_min_distance = front_min_distance
        obstacle_msg.status_message = status

        self.obstacle_publisher.publish(obstacle_msg)


def main(args=None):
    rclpy.init(args=args)
    node = ObstacleDetector()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == '__main__':
    main()
