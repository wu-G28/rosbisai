"""Configuration-driven core target records for the C15 V1 marker demo."""

from __future__ import annotations

from dataclasses import dataclass
from pathlib import Path
from typing import Iterable, List

from .marker_math import CoreTargetMarker


@dataclass(frozen=True)
class CoreTargetSpec:
    tag_id: int
    class_name: str
    display_name: str
    x: float
    y: float
    yaw: float = 0.0


@dataclass(frozen=True)
class CoreMarkerRecord:
    kind: str
    marker_id: int
    tag_id: int
    class_name: str
    x: float
    y: float
    z: float
    text: str = ""


@dataclass(frozen=True)
class CoreRecognitionSummary:
    count: int
    expected_count: int

    @property
    def status_line(self) -> str:
        return f"CORE {self.count}/{self.expected_count}"

    @property
    def complete(self) -> bool:
        return self.count >= self.expected_count


@dataclass(frozen=True)
class CoreMarkerCheckResult:
    status_line: str
    marker_count: int
    expected_targets: int

    @property
    def expected_marker_count(self) -> int:
        return self.expected_targets * 2

    @property
    def ok(self) -> bool:
        return self.status_line == f"CORE {self.expected_targets}/{self.expected_targets}" and self.marker_count >= self.expected_marker_count

    @property
    def output_line(self) -> str:
        return f"CORE MARKERS {self.marker_count}/{self.expected_marker_count}"


def load_core_targets(path: str | Path) -> List[CoreTargetSpec]:
    """Load TAG11-TAG14 target positions from the small project YAML file.

    PyYAML is intentionally not required so these helpers stay importable in
    the Windows-side unit tests and in a bare ROS-free static check.
    """

    tag_entries = _parse_simple_tag_map(Path(path))
    targets: List[CoreTargetSpec] = []
    for tag_id in sorted(tag_entries):
        entry = tag_entries[tag_id]
        pose = entry.get("map_pose")
        if not isinstance(pose, list) or len(pose) < 2:
            raise ValueError(f"apriltag {tag_id} must define map_pose: [x, y, yaw].")
        targets.append(
            CoreTargetSpec(
                tag_id=tag_id,
                class_name=str(entry["class_name"]),
                display_name=str(entry.get("display_name", entry["class_name"])),
                x=float(pose[0]),
                y=float(pose[1]),
                yaw=float(pose[2]) if len(pose) >= 3 else 0.0,
            )
        )
    return targets


def summarize_core_targets(targets: Iterable[CoreTargetSpec], expected_count: int = 4) -> CoreRecognitionSummary:
    return CoreRecognitionSummary(count=len(list(targets)), expected_count=expected_count)


def build_core_marker_records(targets: Iterable[CoreTargetSpec]) -> List[CoreMarkerRecord]:
    records: List[CoreMarkerRecord] = []
    for target in targets:
        label = CoreTargetMarker(
            class_name=target.class_name,
            tag_id=target.tag_id,
            x=target.x,
            y=target.y,
        ).text_label()
        records.append(
            CoreMarkerRecord(
                kind="position",
                marker_id=target.tag_id,
                tag_id=target.tag_id,
                class_name=target.class_name,
                x=target.x,
                y=target.y,
                z=0.05,
            )
        )
        records.append(
            CoreMarkerRecord(
                kind="label",
                marker_id=1000 + target.tag_id,
                tag_id=target.tag_id,
                class_name=target.class_name,
                x=target.x,
                y=target.y,
                z=0.35,
                text=label,
            )
        )
    return records


def class_by_tag_id(targets: Iterable[CoreTargetSpec]) -> dict[int, str]:
    return {target.tag_id: target.class_name for target in targets}


def display_by_tag_id(targets: Iterable[CoreTargetSpec]) -> dict[int, str]:
    return {target.tag_id: target.display_name for target in targets}


def target_by_tag_id(targets: Iterable[CoreTargetSpec]) -> dict[int, CoreTargetSpec]:
    return {target.tag_id: target for target in targets}


class CoreTagDetectionTracker:
    def __init__(
        self,
        expected_tag_ids: Iterable[int],
        min_stable_count: int = 3,
        keep_last_pose_on_loss: bool = True,
    ) -> None:
        self.expected_tag_ids = tuple(sorted({int(tag_id) for tag_id in expected_tag_ids}))
        self.min_stable_count = max(1, int(min_stable_count))
        self.keep_last_pose_on_loss = keep_last_pose_on_loss
        self._counts = {tag_id: 0 for tag_id in self.expected_tag_ids}
        self._stable_tag_ids: set[int] = set()

    @property
    def stable_tag_ids(self) -> tuple[int, ...]:
        return tuple(tag_id for tag_id in self.expected_tag_ids if tag_id in self._stable_tag_ids)

    def update(self, detected_tag_ids: Iterable[int]) -> CoreRecognitionSummary:
        current_ids = {int(tag_id) for tag_id in detected_tag_ids if int(tag_id) in self._counts}
        for tag_id in self.expected_tag_ids:
            if tag_id in current_ids:
                self._counts[tag_id] += 1
                if self._counts[tag_id] >= self.min_stable_count:
                    self._stable_tag_ids.add(tag_id)
            elif not self.keep_last_pose_on_loss:
                self._counts[tag_id] = 0
                self._stable_tag_ids.discard(tag_id)
        return self.summary()

    def summary(self) -> CoreRecognitionSummary:
        return CoreRecognitionSummary(count=len(self._stable_tag_ids), expected_count=len(self.expected_tag_ids))


def coerce_apriltag_id(raw_id: object) -> int | None:
    """Handle apriltag message variants where id is an int or a one-item list."""

    if isinstance(raw_id, int):
        return raw_id
    if isinstance(raw_id, (list, tuple)) and raw_id:
        return int(raw_id[0])
    try:
        return int(raw_id)  # Handles numpy scalar-like values without importing numpy.
    except (TypeError, ValueError):
        return None


def _parse_simple_tag_map(path: Path) -> dict[int, dict[str, object]]:
    if not path.exists():
        raise FileNotFoundError(path)

    entries: dict[int, dict[str, object]] = {}
    current_tag_id: int | None = None
    for raw_line in path.read_text(encoding="utf-8").splitlines():
        line = raw_line.split("#", 1)[0].rstrip()
        if not line.strip() or line == "apriltags:":
            continue

        stripped = line.strip()
        if line.startswith("  ") and not line.startswith("    ") and stripped.endswith(":"):
            current_tag_id = int(stripped[:-1])
            entries[current_tag_id] = {}
            continue

        if current_tag_id is None or not line.startswith("    ") or ":" not in stripped:
            continue

        key, raw_value = stripped.split(":", 1)
        entries[current_tag_id][key.strip()] = _parse_scalar_or_list(raw_value.strip())

    return entries


def _parse_scalar_or_list(value: str) -> object:
    value = value.strip().strip("\"'")
    if value.startswith("[") and value.endswith("]"):
        items = [item.strip() for item in value[1:-1].split(",") if item.strip()]
        return [float(item) for item in items]
    return value
