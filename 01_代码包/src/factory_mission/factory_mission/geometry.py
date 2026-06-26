"""Geometry helpers for the C15 entrance and obstacle clearing task.

This module is deliberately ROS-free so it can be tested on Windows before the
ROS 2 workspace is built inside WSL.
"""

from __future__ import annotations

from dataclasses import dataclass
from math import atan2, hypot
from typing import Tuple


@dataclass(frozen=True)
class Pose2D:
    x: float
    y: float
    yaw: float = 0.0


def _normalize(vector: Tuple[float, float]) -> Tuple[float, float]:
    length = hypot(vector[0], vector[1])
    if length <= 1e-9:
        raise ValueError("Entrance normal cannot be a zero vector.")
    return vector[0] / length, vector[1] / length


@dataclass(frozen=True)
class DoorGeometry:
    center: Pose2D
    normal: Tuple[float, float]
    door_width: float
    obstacle_size: float
    robot_width: float
    required_clear_width: float

    def __post_init__(self) -> None:
        if self.door_width <= 0:
            raise ValueError("door_width must be positive.")
        if self.obstacle_size <= 0:
            raise ValueError("obstacle_size must be positive.")
        if self.robot_width <= 0:
            raise ValueError("robot_width must be positive.")
        object.__setattr__(self, "normal", _normalize(self.normal))

    @property
    def tangent(self) -> Tuple[float, float]:
        nx, ny = self.normal
        return -ny, nx

    @property
    def yaw(self) -> float:
        return atan2(self.normal[1], self.normal[0])

    def side_gap_when_blocked(self) -> float:
        return max(0.0, (self.door_width - self.obstacle_size) / 2.0)

    def is_robot_width_safe_when_blocked(self) -> bool:
        return self.side_gap_when_blocked() >= self.robot_width

    def is_robot_width_safe_after_clearing(self) -> bool:
        usable_width = min(self.door_width, self.required_clear_width)
        return self.robot_width <= usable_width

    def obstacle_blocks_door(self, obstacle_pose: Pose2D) -> bool:
        lateral = self.lateral_offset(obstacle_pose)
        forward = self.forward_offset(obstacle_pose)
        epsilon = 1e-6
        lateral_overlap = abs(lateral) <= (self.door_width + self.obstacle_size) / 2.0 + epsilon
        forward_overlap = abs(forward) <= self.obstacle_size / 2.0 + epsilon
        return lateral_overlap and forward_overlap

    def obstacle_has_left_door_projection(self, obstacle_pose: Pose2D) -> bool:
        forward = self.forward_offset(obstacle_pose)
        return forward >= self.obstacle_size + 0.10

    def offset_pose(self, distance_along_normal: float) -> Pose2D:
        nx, ny = self.normal
        return Pose2D(
            self.center.x + nx * distance_along_normal,
            self.center.y + ny * distance_along_normal,
            self.yaw,
        )

    def forward_offset(self, pose: Pose2D) -> float:
        nx, ny = self.normal
        return (pose.x - self.center.x) * nx + (pose.y - self.center.y) * ny

    def lateral_offset(self, pose: Pose2D) -> float:
        tx, ty = self.tangent
        return (pose.x - self.center.x) * tx + (pose.y - self.center.y) * ty
