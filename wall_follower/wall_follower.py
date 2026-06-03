import math

import rclpy
from geometry_msgs.msg import Twist
from rclpy.node import Node
from sensor_msgs.msg import LaserScan


class WallFollower(Node):
    def __init__(self):
        super().__init__('wall_follower')
        self.publisher = self.create_publisher(
            Twist,
            '/cmd_vel',
            10
        )
        self.subscription = self.create_subscription(
            LaserScan,
            '/scan',
            self.scan_callback,
            10
        )

    def _range_at_angle(self, msg, angle_degrees, width_degrees=20):
        target_angle = math.radians(angle_degrees)
        half_width = math.radians(width_degrees) / 2.0

        ranges = []
        for index, distance in enumerate(msg.ranges):
            scan_angle = msg.angle_min + index * msg.angle_increment
            angle_error = self._shortest_angle_distance(scan_angle, target_angle)
            in_angle_window = abs(angle_error) <= half_width
            if in_angle_window and self._is_valid_range(msg, distance):
                ranges.append(distance)

        return min(ranges) if ranges else float('inf')

    def _shortest_angle_distance(self, angle, target_angle):
        return math.atan2(
            math.sin(angle - target_angle),
            math.cos(angle - target_angle)
        )

    def _is_valid_range(self, msg, distance):
        return (
            math.isfinite(distance)
            and msg.range_min < distance < msg.range_max
        )

    def scan_callback(self, msg):
        twist = Twist()
        target_distance = 0.3
        front_stop_distance = 0.45

        front_distance = self._range_at_angle(msg, 0, 30)
        right_distance = self._range_at_angle(msg, -90, 30)

        if front_distance < front_stop_distance:
            twist.linear.x = 0.0
            twist.angular.z = 0.6
        elif not math.isfinite(right_distance):
            twist.linear.x = 0.10
            twist.angular.z = -0.15

        else:
            error = target_distance - right_distance

            twist.linear.x = 0.15
            twist.angular.z = 1.5 * error

            twist.angular.z = max(
                min(twist.angular.z, 0.6),
                -0.6
            )

        self.publisher.publish(twist)

        self.get_logger().info(
            (
                "front: {:.2f} m, right: {:.2f} m, "
                "linear: {:.2f}, angular: {:.2f}"
            ).format(
                front_distance,
                right_distance,
                twist.linear.x,
                twist.angular.z
            )
        )


def main(args=None):
    rclpy.init(args=args)
    node = WallFollower()
    rclpy.spin(node)

    node.destroy_node()
    rclpy.shutdown()


if __name__ == '__main__':
    main()