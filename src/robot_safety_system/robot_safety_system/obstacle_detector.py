"""Node 1: Direction-Aware LiDAR Obstacle Detector.

Subscribes to 360-degree 2D LiDAR scans on ``/scan`` and computes the closest
obstacle distance in both the front and rear angular sectors. Publishes a
custom ``ObstacleStatus`` message on ``/obstacle_status`` for the safety
controller.
"""

import math
from typing import List, Optional, Tuple

import rclpy
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from sensor_msgs.msg import LaserScan

from robot_safety_interfaces.msg import ObstacleStatus


def normalize_angle(angle_rad: float) -> float:
    """Wrap any angle in radians into the canonical range [-pi, pi]."""
    return math.atan2(math.sin(angle_rad), math.cos(angle_rad))


class ObstacleDetector(Node):
    """Processes 360-degree LaserScan messages into front and rear obstacle status."""

    def __init__(self) -> None:
        super().__init__('obstacle_detector')

        # Declare configurable ROS 2 parameters (overridable via config/safety_params.yaml)
        # obstacle_threshold: distance (m) at or below which an obstacle is flagged
        self.declare_parameter('obstacle_threshold', 1.0)
        # front_angle_deg: half-width of the front cone (-30 deg to +30 deg around +X)
        self.declare_parameter('front_angle_deg', 30.0)
        # rear_angle_deg: half-width of the rear cone (+-30 deg around -X / +-180 deg)
        self.declare_parameter('rear_angle_deg', 30.0)

        self.obstacle_threshold: float = float(
            self.get_parameter('obstacle_threshold').value
        )
        self.front_half_angle: float = math.radians(
            float(self.get_parameter('front_angle_deg').value)
        )
        self.rear_half_angle: float = math.radians(
            float(self.get_parameter('rear_angle_deg').value)
        )

        # Subscribe to /scan using sensor_data QoS (BEST_EFFORT) so it matches
        # Gazebo Classic's ray sensor publisher without QoS incompatibility.
        self.scan_subscriber = self.create_subscription(
            LaserScan,
            '/scan',
            self.scan_callback,
            qos_profile_sensor_data,
        )

        # Publish processed front/rear obstacle summary for safety_controller
        self.obstacle_publisher = self.create_publisher(
            ObstacleStatus,
            '/obstacle_status',
            10,
        )

        self.get_logger().info(
            'Obstacle Detector Started '
            f'(threshold={self.obstacle_threshold:.2f} m, '
            f'front=+/-{math.degrees(self.front_half_angle):.0f} deg, '
            f'rear=+/-{math.degrees(self.rear_half_angle):.0f} deg)'
        )

    def _evaluate_sector(
        self,
        finite_distances: List[float],
        clear_inf_count: int,
    ) -> Tuple[bool, bool, float]:
        """Evaluate one angular sector (front or rear).

        Returns:
            (sector_valid, obstacle_detected, min_distance)
            - min_distance is a positive float (meters) when a finite hit exists.
            - min_distance is -1.0 when the sector is clear (+inf rays only)
              or when no valid rays were received.
        """
        if finite_distances:
            min_dist = float(min(finite_distances))
            detected = min_dist <= self.obstacle_threshold
            return True, detected, min_dist

        if clear_inf_count > 0:
            # REP-117: +inf means a valid laser ray hit nothing within range_max.
            # Keep min_distance = -1.0 rather than publishing infinity.
            return True, False, -1.0

        # No finite hits and no +inf rays -> all readings were NaN / out-of-range / missing
        return False, False, -1.0

    def _build_status_text(
        self,
        front_valid: bool,
        front_detected: bool,
        front_dist: float,
        rear_valid: bool,
        rear_detected: bool,
        rear_dist: float,
    ) -> str:
        """Create a short human-readable summary of front and rear status."""
        if not front_valid and not rear_valid:
            return 'No valid front or rear LiDAR readings'

        parts: List[str] = []
        if not front_valid:
            parts.append('Front: INVALID')
        elif front_detected:
            parts.append(f'Front: OBSTACLE ({front_dist:.2f} m)')
        elif front_dist > 0.0:
            parts.append(f'Front: clear ({front_dist:.2f} m)')
        else:
            parts.append('Front: clear (>max range)')

        if not rear_valid:
            parts.append('Rear: INVALID')
        elif rear_detected:
            parts.append(f'Rear: OBSTACLE ({rear_dist:.2f} m)')
        elif rear_dist > 0.0:
            parts.append(f'Rear: clear ({rear_dist:.2f} m)')
        else:
            parts.append('Rear: clear (>max range)')

        return ' | '.join(parts)

    def scan_callback(self, scan_data: LaserScan) -> None:
        """Process each incoming LaserScan and publish /obstacle_status."""
        front_distances: List[float] = []
        front_clear_inf_count = 0
        rear_distances: List[float] = []
        rear_clear_inf_count = 0

        # Validate LaserScan header/geometry metadata before trusting any ray
        metadata_valid = (
            len(scan_data.ranges) > 0
            and scan_data.angle_increment > 0.0
            and math.isfinite(scan_data.angle_min)
            and math.isfinite(scan_data.range_min)
            and math.isfinite(scan_data.range_max)
            and scan_data.range_max > scan_data.range_min
        )

        if metadata_valid:
            rear_boundary = math.pi - self.rear_half_angle

            for index, distance in enumerate(scan_data.ranges):
                raw_angle = scan_data.angle_min + (index * scan_data.angle_increment)
                angle = normalize_angle(raw_angle)
                abs_angle = abs(angle)

                # Front sector: within [-front_half_angle, +front_half_angle] around 0 rad (+X)
                in_front = abs_angle <= self.front_half_angle
                # Rear sector: within +-rear_half_angle around +-pi rad (-X)
                in_rear = abs_angle >= rear_boundary

                if not in_front and not in_rear:
                    continue

                is_valid_hit = (
                    math.isfinite(distance)
                    and scan_data.range_min <= distance <= scan_data.range_max
                )
                is_clear_inf = math.isinf(distance) and distance > 0.0

                if in_front:
                    if is_valid_hit:
                        front_distances.append(distance)
                    elif is_clear_inf:
                        front_clear_inf_count += 1

                if in_rear:
                    if is_valid_hit:
                        rear_distances.append(distance)
                    elif is_clear_inf:
                        rear_clear_inf_count += 1

        front_valid, front_detected, front_min_distance = self._evaluate_sector(
            front_distances, front_clear_inf_count
        )
        rear_valid, rear_detected, rear_min_distance = self._evaluate_sector(
            rear_distances, rear_clear_inf_count
        )

        # Overall sensor health is True only when metadata and both sectors are valid
        sensor_data_valid = metadata_valid and front_valid and rear_valid
        obstacle_detected = front_detected or rear_detected

        obstacle_msg = ObstacleStatus()
        obstacle_msg.header = scan_data.header
        obstacle_msg.sensor_data_valid = sensor_data_valid
        obstacle_msg.obstacle_detected = obstacle_detected
        obstacle_msg.front_data_valid = front_valid
        obstacle_msg.front_obstacle_detected = front_detected
        obstacle_msg.front_min_distance = front_min_distance
        obstacle_msg.rear_data_valid = rear_valid
        obstacle_msg.rear_obstacle_detected = rear_detected
        obstacle_msg.rear_min_distance = rear_min_distance
        obstacle_msg.status_message = self._build_status_text(
            front_valid,
            front_detected,
            front_min_distance,
            rear_valid,
            rear_detected,
            rear_min_distance,
        )

        self.obstacle_publisher.publish(obstacle_msg)


def main(args: Optional[List[str]] = None) -> None:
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
