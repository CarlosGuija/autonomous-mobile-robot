import math

from geometry_msgs.msg import PointStamped
import rclpy
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from rclpy.time import Time
from sensor_msgs.msg import LaserScan, PointCloud2
from sensor_msgs_py import point_cloud2
from std_msgs.msg import Header
from tf2_geometry_msgs import do_transform_point
from tf2_ros import Buffer, TransformException, TransformListener


class LidarProcessor(Node):

    def __init__(self):
        super().__init__('lidar_processor')

        self.tf_buffer = Buffer()
        self.tf_listener = TransformListener(self.tf_buffer, self)

        self.points_publisher = self.create_publisher(
            PointCloud2,
            '/lidar/points',
            qos_profile_sensor_data
        )

        self.subscription = self.create_subscription(
            LaserScan,
            '/scan',
            self.scan_callback,
            qos_profile_sensor_data
        )

    def scan_callback(self, msg):

        try:
            transform = self.tf_buffer.lookup_transform(
                'base_link',
                msg.header.frame_id,
                Time.from_msg(msg.header.stamp)
            )

        except TransformException as ex:
            self.get_logger().warning(
                f'Transform unavailable: {ex}'
            )
            return

        points = []

        for i, distance in enumerate(msg.ranges):

            # Filter invalid measurements
            if not math.isfinite(distance):
                continue

            if not msg.range_min <= distance <= msg.range_max:
                continue

            # Calculate the measurement angle
            angle = msg.angle_min + i * msg.angle_increment

            # Convert polar coordinates to Cartesian coordinates
            point_lidar = PointStamped()
            point_lidar.header = msg.header

            point_lidar.point.x = distance * math.cos(angle)
            point_lidar.point.y = distance * math.sin(angle)
            point_lidar.point.z = 0.0

            # Transform the point to the robot frame
            point_robot = do_transform_point(
                point_lidar,
                transform
            )

            # Calculate distance and angle relative to the robot
            x = point_robot.point.x
            y = point_robot.point.y
            z = point_robot.point.z

            points.append((x, y, z))

        header = Header()
        header.stamp = msg.header.stamp
        header.frame_id = 'base_link'

        cloud = point_cloud2.create_cloud_xyz32(
            header,
            points
        )

        self.points_publisher.publish(cloud)

        self.get_logger().info(
            f'Valid points: {len(points)}',
            throttle_duration_sec=1.0
        )


def main(args=None):
    rclpy.init(args=args)
    node = LidarProcessor()

    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == '__main__':
    main()
