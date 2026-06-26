"""ROS-free target tracking primitives used by detector nodes and tests."""

from __future__ import annotations

from dataclasses import dataclass
from math import hypot
from typing import List


@dataclass(frozen=True)
class TargetObservation:
    class_name: str
    x: float
    y: float
    confidence: float


@dataclass
class TargetTrack:
    class_name: str
    x: float
    y: float
    confidence: float
    confirm_count: int = 1
    confirmed: bool = False

    def update(self, observation: TargetObservation) -> None:
        alpha = 1.0 / (self.confirm_count + 1)
        self.x = (1.0 - alpha) * self.x + alpha * observation.x
        self.y = (1.0 - alpha) * self.y + alpha * observation.y
        self.confidence = max(self.confidence, observation.confidence)
        self.confirm_count += 1


class TargetTracker:
    def __init__(self, min_confirm_count: int = 3, merge_distance: float = 0.25) -> None:
        if min_confirm_count < 1:
            raise ValueError("min_confirm_count must be >= 1.")
        if merge_distance <= 0:
            raise ValueError("merge_distance must be positive.")
        self.min_confirm_count = min_confirm_count
        self.merge_distance = merge_distance
        self.tracks: List[TargetTrack] = []

    def add_observation(self, observation: TargetObservation) -> List[TargetTrack]:
        track = self._find_track(observation)
        if track is None:
            track = TargetTrack(
                class_name=observation.class_name,
                x=observation.x,
                y=observation.y,
                confidence=observation.confidence,
            )
            self.tracks.append(track)
        else:
            track.update(observation)

        newly_confirmed: List[TargetTrack] = []
        if not track.confirmed and track.confirm_count >= self.min_confirm_count:
            track.confirmed = True
            newly_confirmed.append(track)
        return newly_confirmed

    def _find_track(self, observation: TargetObservation) -> TargetTrack | None:
        for track in self.tracks:
            if track.class_name != observation.class_name:
                continue
            if hypot(track.x - observation.x, track.y - observation.y) <= self.merge_distance:
                return track
        return None

