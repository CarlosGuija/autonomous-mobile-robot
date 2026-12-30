"""Deterministic unit tests for the LiDAR processor."""

import math

from geometry_msgs.msg import TransformStamped
import pytest
from rclpy.time import Time
from sensor_msgs.msg import LaserScan
from sensor_msgs_py import point_cloud2
from std_msgs.msg import Header
from tf2_ros import TransformException

from turtlebot4_controller.perception.lidar_processor import LidarProcessor


class FakeBuffer:

    def __init__(self, transform=None, error=None):
        self.transform = transform
        self.error = error
        self.calls = []

    def lookup_transform(self, target_frame, source_frame, timestamp):
        self.calls.append((target_frame, source_frame, timestamp))
        if self.error is not None:
            raise self.error
        return self.transform


class FakePublisher:

    def __init__(self):
        self.messages = []

    def publish(self, message):
        self.messages.append(message)


class FakeLogger:

    def __init__(self):
        self.warnings = []
        self.infos = []

    def warning(self, message):
        self.warnings.append(message)

    def info(self, message, **kwargs):
        self.infos.append((message, kwargs))


def make_transform(rotation_z=0.0, translation=(0.0, 0.0, 0.0)):
    transform = TransformStamped()
    transform.header.frame_id = 'base_link'
    transform.child_frame_id = 'lidar_link'
    transform.transform.translation.x = translation[0]
    transform.transform.translation.y = translation[1]
    transform.transform.translation.z = translation[2]
    transform.transform.rotation.z = math.sin(rotation_z / 2.0)
    transform.transform.rotation.w = math.cos(rotation_z / 2.0)
    return transform


def make_scan(ranges, angle_min=0.0, angle_increment=0.0):
    scan = LaserScan()
    scan.header = Header()
    scan.header.stamp.sec = 12
    scan.header.stamp.nanosec = 345
    scan.header.frame_id = 'lidar_link'
    scan.angle_min = angle_min
    scan.angle_increment = angle_increment
    scan.range_min = 0.1
    scan.range_max = 10.0
    scan.ranges = ranges
    return scan


def make_processor(transform=None, error=None):
    processor = LidarProcessor.__new__(LidarProcessor)
    processor.tf_buffer = FakeBuffer(transform=transform, error=error)
    processor.points_publisher = FakePublisher()
    processor._logger = FakeLogger()
    processor.get_logger = lambda: processor._logger
    return processor


def read_points(cloud):
    return list(point_cloud2.read_points_list(
        cloud,
        field_names=('x', 'y', 'z'),
        skip_nans=False,
    ))


def test_filters_invalid_measurements_and_preserves_cloud_metadata():
    processor = make_processor(make_transform())
    scan = make_scan([1.0, math.inf, math.nan, 0.05, 11.0, 2.0])

    processor.scan_callback(scan)

    cloud = processor.points_publisher.messages[0]
    points = read_points(cloud)

    assert points == pytest.approx([
        (1.0, 0.0, 0.0),
        (2.0, 0.0, 0.0),
    ])
    assert cloud.header.frame_id == 'base_link'
    assert cloud.header.stamp == scan.header.stamp
    assert len(processor.tf_buffer.calls) == 1


def test_polar_conversion_and_rotation_translation():
    processor = make_processor(
        make_transform(
            rotation_z=math.pi / 2.0,
            translation=(1.0, -2.0, 0.5),
        )
    )
    scan = make_scan(
        [2.0, 1.0],
        angle_min=0.0,
        angle_increment=-math.pi / 2.0,
    )

    processor.scan_callback(scan)

    assert read_points(processor.points_publisher.messages[0]) == pytest.approx([
        (1.0, 0.0, 0.5),
        (2.0, -2.0, 0.5),
    ])


@pytest.mark.parametrize('ranges', [[], [math.inf, math.nan, 11.0]])
def test_empty_or_invalid_scan_publishes_empty_cloud(ranges):
    processor = make_processor(make_transform())

    processor.scan_callback(make_scan(ranges))

    cloud = processor.points_publisher.messages[0]
    assert cloud.width == 0
    assert read_points(cloud) == []


def test_unavailable_transform_skips_publication_and_logs_warning():
    processor = make_processor(error=TransformException('transform missing'))

    processor.scan_callback(make_scan([1.0]))

    assert processor.points_publisher.messages == []
    assert len(processor.tf_buffer.calls) == 1
    assert 'Transform unavailable' in processor._logger.warnings[0]


def test_lookup_uses_scan_frame_and_timestamp():
    processor = make_processor(make_transform())
    scan = make_scan([1.0])

    processor.scan_callback(scan)

    target_frame, source_frame, timestamp = processor.tf_buffer.calls[0]
    assert target_frame == 'base_link'
    assert source_frame == scan.header.frame_id
    assert timestamp == Time.from_msg(scan.header.stamp)
