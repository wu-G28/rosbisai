"""Push-pose planning for physics-only entrance clearing."""

from __future__ import annotations

from dataclasses import dataclass

from .geometry import DoorGeometry, Pose2D


@dataclass(frozen=True)
class PushPlan:
    prepare_pose: Pose2D
    core_observe_pose: Pose2D
    control_mode: str = "physics_contact_only"
    uses_gazebo_state_teleport: bool = False


class PushPlanner:
    def __init__(self, push_prepare_distance: float, core_observe_distance: float) -> None:
        if push_prepare_distance <= 0:
            raise ValueError("push_prepare_distance must be positive.")
        if core_observe_distance <= 0:
            raise ValueError("core_observe_distance must be positive.")
        self.push_prepare_distance = push_prepare_distance
        self.core_observe_distance = core_observe_distance

    def build_plan(self, geometry: DoorGeometry) -> PushPlan:
        return PushPlan(
            prepare_pose=geometry.offset_pose(-self.push_prepare_distance),
            core_observe_pose=geometry.offset_pose(self.core_observe_distance),
        )

