"""Marker label and smoothing helpers."""

from __future__ import annotations

from dataclasses import dataclass


@dataclass(frozen=True)
class CoreTargetMarker:
    class_name: str
    tag_id: int
    x: float
    y: float

    @property
    def marker_id(self) -> int:
        return int(self.tag_id)

    def text_label(self) -> str:
        return f"{self.class_name} | tag_{self.tag_id} | x={self.x:.2f} y={self.y:.2f}"


def exponential_smooth(previous: float, new: float, alpha: float = 0.30) -> float:
    if not 0.0 <= alpha <= 1.0:
        raise ValueError("alpha must be between 0 and 1.")
    return (1.0 - alpha) * previous + alpha * new

