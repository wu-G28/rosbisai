"""Route generation helpers for mission-level navigation checks."""

from __future__ import annotations

from dataclasses import dataclass
from math import atan2, hypot
from typing import Any, Mapping, Sequence

from .geometry import Pose2D


def _require_pair(values: Sequence[Any], field_name: str) -> tuple[float, float]:
    items = [float(value) for value in values]
    if len(items) != 2:
        raise ValueError(f"{field_name} must contain exactly two values.")
    return items[0], items[1]


def _normalize(values: Sequence[Any], field_name: str) -> tuple[float, float]:
    x, y = _require_pair(values, field_name)
    length = hypot(x, y)
    if length <= 1e-9:
        raise ValueError(f"{field_name} cannot be a zero vector.")
    return x / length, y / length


@dataclass(frozen=True)
class PatrolLane:
    axis: str
    coordinate: float
    face: tuple[float, float]
    min_variable: float | None = None
    max_variable: float | None = None

    @classmethod
    def from_config(cls, data: Mapping[str, Any]) -> "PatrolLane":
        axis = str(data["axis"]).lower()
        if axis not in {"x", "y"}:
            raise ValueError("Patrol lane axis must be 'x' or 'y'.")
        return cls(
            axis=axis,
            coordinate=float(data["coordinate"]),
            face=_normalize(data["face"], "patrol lane face"),
            min_variable=None if data.get("min_variable") is None else float(data["min_variable"]),
            max_variable=None if data.get("max_variable") is None else float(data["max_variable"]),
        )

    def _clamp_variable(self, value: float) -> float:
        if self.min_variable is not None:
            value = max(value, self.min_variable)
        if self.max_variable is not None:
            value = min(value, self.max_variable)
        return value

    def pose_for_sign(self, sign_xy: tuple[float, float]) -> Pose2D:
        face_x, face_y = self.face
        yaw = atan2(face_y, face_x)
        if self.axis == "x":
            return Pose2D(self.coordinate, self._clamp_variable(sign_xy[1]), yaw)
        return Pose2D(self._clamp_variable(sign_xy[0]), self.coordinate, yaw)


def build_primary_patrol_route(route_config: Mapping[str, Any]) -> tuple[Pose2D, ...]:
    lanes = {
        name: PatrolLane.from_config(lane_config)
        for name, lane_config in route_config.get("lanes", {}).items()
    }
    if not lanes:
        raise ValueError("primary_patrol_route.lanes cannot be empty.")

    goals: list[Pose2D] = []
    for target in route_config.get("inspection_targets", []):
        lane_name = str(target["lane"])
        if lane_name not in lanes:
            raise ValueError(f"Unknown primary patrol lane: {lane_name}")
        sign_xy = _require_pair(target["sign_xy"], "inspection target sign_xy")
        goals.append(lanes[lane_name].pose_for_sign(sign_xy))

    if not goals:
        raise ValueError("primary_patrol_route.inspection_targets cannot be empty.")
    return tuple(goals)
