"""Unit tests for the ROS-independent motion controllers."""

import math

from turtlebot4_controller.controllers.angle_controller import AngleController
from turtlebot4_controller.controllers.distance_controller import (
    DistanceController,
)


def test_distance_positive_target_and_velocity_saturation():
    controller = DistanceController(kp=0.8, min_speed=0.03, tolerance=0.01)
    controller.reset(0.0, 0.0, 1.0, 0.2)

    output = controller.update(0.5, 0.0)

    assert output.complete is False
    assert output.distance_travelled == 0.5
    assert output.remaining_distance == 0.5
    assert output.velocity == 0.2


def test_distance_negative_target():
    controller = DistanceController(kp=0.8, min_speed=0.03, tolerance=0.01)
    controller.reset(0.0, 0.0, -1.0, 0.2)

    output = controller.update(-0.5, 0.0)

    assert output.remaining_distance == -0.5
    assert output.velocity == -0.2


def test_distance_tolerance_and_state_reset():
    controller = DistanceController(kp=0.8, min_speed=0.03, tolerance=0.01)
    controller.reset(0.0, 0.0, 1.0, 0.2)
    assert controller.update(0.995, 0.0).complete is True

    controller.reset(10.0, 2.0, -2.0, 0.4)
    output = controller.update(9.0, 2.0)

    assert controller.distance_travelled == 1.0
    assert output.velocity < 0.0
    assert output.remaining_distance == -1.0


def test_angle_positive_target_and_velocity_saturation():
    controller = AngleController(
        kp=1.5,
        min_angular_speed=0.1,
        tolerance_degrees=1.0,
    )
    controller.reset(0.0, 90.0, 0.4)
    controller.update_yaw(math.radians(30.0))

    output = controller.update()

    assert output.complete is False
    assert math.isclose(output.remaining_angle, math.radians(60.0))
    assert output.angular_velocity == 0.4


def test_angle_negative_target():
    controller = AngleController(
        kp=1.5,
        min_angular_speed=0.1,
        tolerance_degrees=1.0,
    )
    controller.reset(0.0, -90.0, 0.4)
    controller.update_yaw(math.radians(-30.0))

    output = controller.update()

    assert output.remaining_angle < 0.0
    assert output.angular_velocity < 0.0


def test_angle_tolerance_and_state_reset():
    controller = AngleController(
        kp=1.5,
        min_angular_speed=0.1,
        tolerance_degrees=1.0,
    )
    controller.reset(0.0, 90.0, 0.4)
    controller.update_yaw(math.radians(89.5))
    assert controller.update().complete is True

    controller.reset(0.0, -90.0, 0.4)
    assert controller.accumulated_angle == 0.0
    assert controller.update().angular_velocity < 0.0


def test_angle_wraparound():
    controller = AngleController(
        kp=1.5,
        min_angular_speed=0.1,
        tolerance_degrees=1.0,
    )
    controller.reset(math.radians(179.0), 90.0, 0.4)
    controller.update_yaw(math.radians(-179.0))

    assert math.isclose(
        controller.accumulated_angle,
        math.radians(2.0),
    )
