"""ROS-independent proportional controller for angular motion."""

from dataclasses import dataclass
import math


@dataclass(frozen=True)
class AngleControlOutput:
    """Result of one angle-controller update."""

    complete: bool
    angle_rotated: float
    remaining_angle: float
    angular_velocity: float


class AngleController:
    """Calculate angular velocity commands for a relative angle goal."""

    def __init__(self, kp, min_angular_speed, tolerance_degrees):
        """Initialize the proportional-control parameters."""
        self.kp = float(kp)
        self.min_angular_speed = float(min_angular_speed)
        self.tolerance = math.radians(float(tolerance_degrees))
        self.reset(0.0, 0.0, 0.0)

    @staticmethod
    def normalize_angle(angle):
        """Normalize an angle to the interval [-pi, pi]."""
        return math.atan2(math.sin(angle), math.cos(angle))

    @staticmethod
    def quaternion_to_yaw(x, y, z, w):
        """Return yaw from a quaternion, or None when it is invalid."""
        values = (x, y, z, w)
        if not all(math.isfinite(value) for value in values):
            return None

        norm = math.sqrt(sum(value * value for value in values))
        if norm <= 1e-12:
            return None

        x /= norm
        y /= norm
        z /= norm
        w /= norm
        siny_cosp = 2.0 * (w * z + x * y)
        cosy_cosp = 1.0 - 2.0 * (y * y + z * z)
        return math.atan2(siny_cosp, cosy_cosp)

    def reset(self, initial_yaw, target_angle_degrees, max_angular_speed):
        """Reset all motion state for a new goal."""
        self.previous_yaw = float(initial_yaw)
        self.accumulated_angle = 0.0
        self.target_angle = math.radians(float(target_angle_degrees))
        self.max_angular_speed = float(max_angular_speed)

    def update_yaw(self, current_yaw):
        """Accumulate the shortest angular displacement since the last yaw."""
        current_yaw = float(current_yaw)
        yaw_delta = self.normalize_angle(current_yaw - self.previous_yaw)
        self.accumulated_angle += yaw_delta
        self.previous_yaw = current_yaw

    def update(self):
        """Calculate the next angular velocity command."""
        angle_error = self.target_angle - self.accumulated_angle

        if abs(angle_error) <= self.tolerance:
            return AngleControlOutput(
                complete=True,
                angle_rotated=self.accumulated_angle,
                remaining_angle=angle_error,
                angular_velocity=0.0,
            )

        speed = self.kp * angle_error
        speed = max(
            -self.max_angular_speed,
            min(speed, self.max_angular_speed),
        )
        minimum = min(self.min_angular_speed, self.max_angular_speed)
        if abs(speed) < minimum:
            speed = math.copysign(minimum, angle_error)

        return AngleControlOutput(
            complete=False,
            angle_rotated=self.accumulated_angle,
            remaining_angle=angle_error,
            angular_velocity=speed,
        )
