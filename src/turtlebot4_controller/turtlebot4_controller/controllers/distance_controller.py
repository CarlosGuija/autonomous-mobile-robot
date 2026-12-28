"""ROS-independent proportional controller for linear motion."""

from dataclasses import dataclass
import math


@dataclass(frozen=True)
class DistanceControlOutput:
    """Result of one distance-controller update."""

    complete: bool
    distance_travelled: float
    remaining_distance: float
    velocity: float


class DistanceController:
    """Calculate velocity commands for a signed odometry distance goal."""

    def __init__(self, kp, min_speed, tolerance):
        """Initialize the proportional-control parameters."""
        self.kp = float(kp)
        self.min_speed = float(min_speed)
        self.tolerance = float(tolerance)
        self.reset(0.0, 0.0, 0.0, 0.0)

    def reset(self, start_x, start_y, target_distance, max_speed):
        """Reset all motion state for a new goal."""
        self.start_x = float(start_x)
        self.start_y = float(start_y)
        target_distance = float(target_distance)
        self.target_distance = abs(target_distance)
        self.direction = 1.0 if target_distance >= 0.0 else -1.0
        self.max_speed = float(max_speed)
        self.distance_travelled = 0.0

    def update(self, current_x, current_y):
        """Calculate the next velocity command from the current position."""
        delta_x = float(current_x) - self.start_x
        delta_y = float(current_y) - self.start_y
        self.distance_travelled = math.hypot(delta_x, delta_y)
        remaining = self.target_distance - self.distance_travelled

        if remaining <= self.tolerance:
            return DistanceControlOutput(
                complete=True,
                distance_travelled=self.distance_travelled,
                remaining_distance=self.direction * remaining,
                velocity=0.0,
            )

        speed = min(self.kp * remaining, self.max_speed)
        speed = max(speed, min(self.min_speed, self.max_speed))
        velocity = self.direction * speed
        return DistanceControlOutput(
            complete=False,
            distance_travelled=self.distance_travelled,
            remaining_distance=self.direction * remaining,
            velocity=velocity,
        )
