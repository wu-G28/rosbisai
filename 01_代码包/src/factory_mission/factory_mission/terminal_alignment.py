"""Terminal alignment helpers for the entrance push prepare pose."""

from __future__ import annotations

from dataclasses import dataclass
from math import atan2, cos, hypot, pi, sin

from .geometry import DoorGeometry, Pose2D


@dataclass(frozen=True)
class AlignmentTolerances:
    lateral: float = 0.04
    forward: float = 0.04
    heading: float = 0.12


@dataclass(frozen=True)
class AlignmentError:
    lateral: float
    forward: float
    heading: float

    def within(self, tolerances: AlignmentTolerances) -> bool:
        return (
            abs(self.lateral) <= tolerances.lateral
            and abs(self.forward) <= tolerances.forward
            and abs(self.heading) <= tolerances.heading
        )


@dataclass(frozen=True)
class AlignmentCommand:
    linear_x: float
    angular_z: float
    done: bool = False


@dataclass(frozen=True)
class TerminalAlignmentResult:
    target: Pose2D
    end: Pose2D | None
    geometry: DoorGeometry
    tolerances: AlignmentTolerances
    sample_count: int

    @property
    def error(self) -> AlignmentError:
        if self.end is None:
            return AlignmentError(float("inf"), float("inf"), float("inf"))
        return alignment_error(self.end, self.target, self.geometry)

    @property
    def ok(self) -> bool:
        return self.sample_count >= 1 and self.error.within(self.tolerances)

    @property
    def output_line(self) -> str:
        status = "PASS" if self.ok else "FAIL"
        error = self.error
        return (
            f"ALIGN {status} lateral_error={abs(error.lateral):.3f}m "
            f"forward_error={abs(error.forward):.3f}m "
            f"heading_error={abs(error.heading):.3f}rad samples={self.sample_count}"
        )


def normalize_angle(angle: float) -> float:
    while angle > pi:
        angle -= 2.0 * pi
    while angle < -pi:
        angle += 2.0 * pi
    return angle


def clamp(value: float, minimum: float, maximum: float) -> float:
    return min(max(value, minimum), maximum)


def alignment_error(current: Pose2D, target: Pose2D, geometry: DoorGeometry) -> AlignmentError:
    return AlignmentError(
        lateral=geometry.lateral_offset(target) - geometry.lateral_offset(current),
        forward=geometry.forward_offset(target) - geometry.forward_offset(current),
        heading=normalize_angle(target.yaw - current.yaw),
    )


class TerminalAlignmentController:
    def __init__(
        self,
        target: Pose2D,
        geometry: DoorGeometry,
        tolerances: AlignmentTolerances | None = None,
        max_linear_speed: float = 0.08,
        max_angular_speed: float = 0.35,
        linear_gain: float = 0.75,
        lateral_gain: float = 1.20,
        heading_gain: float = 1.40,
        heading_gate: float = 0.35,
    ) -> None:
        if max_linear_speed <= 0:
            raise ValueError("max_linear_speed must be positive.")
        if max_angular_speed <= 0:
            raise ValueError("max_angular_speed must be positive.")
        self.target = target
        self.geometry = geometry
        self.tolerances = tolerances or AlignmentTolerances()
        self.max_linear_speed = max_linear_speed
        self.max_angular_speed = max_angular_speed
        self.linear_gain = linear_gain
        self.lateral_gain = lateral_gain
        self.heading_gain = heading_gain
        self.heading_gate = heading_gate

    def error(self, current: Pose2D) -> AlignmentError:
        return alignment_error(current, self.target, self.geometry)

    def command_for(self, current: Pose2D) -> AlignmentCommand:
        error = self.error(current)
        if error.within(self.tolerances):
            return AlignmentCommand(0.0, 0.0, done=True)

        position_close = abs(error.lateral) <= self.tolerances.lateral and abs(error.forward) <= self.tolerances.forward
        if position_close:
            angular_z = clamp(error.heading * self.heading_gain, -self.max_angular_speed, self.max_angular_speed)
            return AlignmentCommand(0.0, angular_z, done=False)

        dx = self.target.x - current.x
        dy = self.target.y - current.y
        distance = hypot(dx, dy)
        robot_forward = cos(current.yaw) * dx + sin(current.yaw) * dy
        robot_lateral = -sin(current.yaw) * dx + cos(current.yaw) * dy
        bearing = normalize_angle(atan2(robot_lateral, robot_forward))

        if abs(bearing) > pi / 2.0:
            reverse_bearing = normalize_angle(bearing - pi if bearing > 0 else bearing + pi)
            linear_x = -clamp(distance * self.linear_gain, 0.015, self.max_linear_speed * 0.60)
            angular_z = clamp(reverse_bearing * self.lateral_gain, -self.max_angular_speed, self.max_angular_speed)
            return AlignmentCommand(linear_x, angular_z, done=False)

        linear_x = clamp(distance * self.linear_gain, 0.015, self.max_linear_speed)
        if abs(bearing) > self.heading_gate:
            linear_x *= 0.45
        elif abs(bearing) > 0.20:
            linear_x *= 0.70

        angular_z = clamp(bearing * self.lateral_gain, -self.max_angular_speed, self.max_angular_speed)
        return AlignmentCommand(linear_x, angular_z, done=False)
