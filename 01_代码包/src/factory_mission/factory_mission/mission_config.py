"""Mission configuration helpers shared by local checks and launch glue."""

from __future__ import annotations

from typing import Any, Mapping, Sequence

from .geometry import DoorGeometry, Pose2D
from .push_planner import PushPlan, PushPlanner


def _require_pair(values: Sequence[Any], field_name: str) -> tuple[float, float]:
    items = [float(value) for value in values]
    if len(items) != 2:
        raise ValueError(f"{field_name} must contain exactly two values.")
    return items[0], items[1]


def door_geometry_from_config(config: Mapping[str, Any]) -> DoorGeometry:
    geometry = config["geometry"]
    entrance_x, entrance_y = _require_pair(geometry["entrance_center"], "geometry.entrance_center")
    normal = _require_pair(geometry["entrance_normal"], "geometry.entrance_normal")
    return DoorGeometry(
        center=Pose2D(entrance_x, entrance_y, 0.0),
        normal=normal,
        door_width=float(geometry["door_width"]),
        obstacle_size=float(geometry["obstacle_size"]),
        robot_width=float(geometry["robot_width"]),
        required_clear_width=float(geometry["required_clear_width"]),
    )


def push_plan_from_config(config: Mapping[str, Any]) -> PushPlan:
    push = config["push"]
    return PushPlanner(
        push_prepare_distance=float(push["push_prepare_distance"]),
        core_observe_distance=float(push["core_observe_distance"]),
    ).build_plan(door_geometry_from_config(config))
