"""ROS-free H1-H5 primary hazard recognition helpers."""

from __future__ import annotations

from dataclasses import dataclass
from pathlib import Path
from typing import Iterable, List, Sequence

try:
    import numpy as np
except ImportError:  # pragma: no cover - tests and ROS runtime provide numpy.
    np = None


@dataclass(frozen=True)
class PrimaryTemplate:
    code: str
    class_name: str
    display_name: str
    rgb: tuple[int, int, int]

    @property
    def bgr(self) -> tuple[int, int, int]:
        red, green, blue = self.rgb
        return blue, green, red


@dataclass(frozen=True)
class PrimaryVisionConfig:
    image_topic: str
    output_topic: str
    debug_topic: str
    min_confirm_count: int
    color_tolerance: int
    min_area_px: int
    templates: tuple[PrimaryTemplate, ...]

    @property
    def expected_count(self) -> int:
        return len(self.templates)


@dataclass(frozen=True)
class PrimaryDetection:
    template: PrimaryTemplate
    area_px: int
    confidence: float


@dataclass(frozen=True)
class PrimaryConfirmation:
    template: PrimaryTemplate
    count: int
    expected_count: int

    @property
    def output_line(self) -> str:
        return f"[PRIMARY][{self.count}/{self.expected_count}] {self.template.display_name} confirmed"


class PrimaryRecognitionState:
    def __init__(self, templates: Iterable[PrimaryTemplate], min_confirm_count: int) -> None:
        if min_confirm_count < 1:
            raise ValueError("min_confirm_count must be >= 1.")
        self.templates = tuple(templates)
        self.min_confirm_count = min_confirm_count
        self._seen_frames = {template.code: 0 for template in self.templates}
        self._confirmed_codes: list[str] = []

    @property
    def confirmed_count(self) -> int:
        return len(self._confirmed_codes)

    @property
    def expected_count(self) -> int:
        return len(self.templates)

    @property
    def is_complete(self) -> bool:
        return self.confirmed_count == self.expected_count

    @property
    def confirmed_codes(self) -> tuple[str, ...]:
        return tuple(self._confirmed_codes)

    def status_line(self) -> str:
        return f"PRIMARY {self.confirmed_count}/{self.expected_count}"

    def update(self, detections: Iterable[PrimaryDetection]) -> List[PrimaryConfirmation]:
        detected_codes = {detection.template.code for detection in detections}
        confirmations: List[PrimaryConfirmation] = []
        for template in self.templates:
            if template.code in self._confirmed_codes:
                continue
            if template.code in detected_codes:
                self._seen_frames[template.code] += 1
            else:
                self._seen_frames[template.code] = 0

            if self._seen_frames[template.code] >= self.min_confirm_count:
                self._confirmed_codes.append(template.code)
                confirmations.append(
                    PrimaryConfirmation(
                        template=template,
                        count=len(self._confirmed_codes),
                        expected_count=self.expected_count,
                    )
                )
        return confirmations


def detect_primary_templates(
    image_bgr: object,
    templates: Iterable[PrimaryTemplate],
    color_tolerance: int,
    min_area_px: int,
) -> List[PrimaryDetection]:
    if np is None:
        raise RuntimeError("numpy is required for primary color recognition.")
    if color_tolerance < 0:
        raise ValueError("color_tolerance must be non-negative.")
    if min_area_px < 1:
        raise ValueError("min_area_px must be >= 1.")

    image = np.asarray(image_bgr)
    if image.ndim != 3 or image.shape[2] < 3:
        raise ValueError("image_bgr must be an HxWx3 BGR image.")

    image_i16 = image[:, :, :3].astype(np.int16)
    detections: List[PrimaryDetection] = []
    for template in templates:
        target = np.array(template.bgr, dtype=np.int16)
        delta = np.abs(image_i16 - target)
        area_px = int(np.count_nonzero(np.all(delta <= color_tolerance, axis=2)))
        if area_px >= min_area_px:
            confidence = min(1.0, area_px / float(min_area_px * 3))
            detections.append(PrimaryDetection(template=template, area_px=area_px, confidence=confidence))
    return detections


def load_primary_vision_config(path: str | Path) -> PrimaryVisionConfig:
    data = _load_yaml_dict(Path(path))
    vision = data.get("vision", {})
    templates_data = vision.get("primary_templates", {})
    templates: list[PrimaryTemplate] = []
    for code in sorted(templates_data):
        entry = templates_data[code]
        rgb = _rgb_tuple(entry["rgb"])
        templates.append(
            PrimaryTemplate(
                code=str(code),
                class_name=str(entry["class_name"]),
                display_name=str(entry.get("display_name", f"{code} {entry['class_name']}")),
                rgb=rgb,
            )
        )

    if len(templates) != 5:
        raise ValueError(f"expected 5 primary templates, got {len(templates)}.")

    return PrimaryVisionConfig(
        image_topic=str(vision.get("image_topic", "/camera/color/image_raw")),
        output_topic=str(vision.get("output_topic", "/factory_vision/primary_targets")),
        debug_topic=str(vision.get("debug_topic", "/factory_vision/debug_image")),
        min_confirm_count=int(vision.get("min_confirm_count", 3)),
        color_tolerance=int(vision.get("color_tolerance", 35)),
        min_area_px=int(vision.get("min_area_px", 120)),
        templates=tuple(templates),
    )


def build_synthetic_primary_image(config: PrimaryVisionConfig, width: int = 640, height: int = 360) -> object:
    if np is None:
        raise RuntimeError("numpy is required to build the synthetic primary test image.")
    image = np.full((height, width, 3), (250, 248, 246), dtype=np.uint8)
    block_w = max(54, width // (config.expected_count * 2))
    block_h = max(54, height // 4)
    gap = max(18, (width - config.expected_count * block_w) // (config.expected_count + 1))
    y0 = height // 2 - block_h // 2
    for index, template in enumerate(config.templates):
        x0 = gap + index * (block_w + gap)
        image[y0 : y0 + block_h, x0 : x0 + block_w] = template.bgr
    return image


def _rgb_tuple(value: Sequence[object]) -> tuple[int, int, int]:
    if len(value) != 3:
        raise ValueError("rgb must contain exactly three values.")
    return tuple(int(channel) for channel in value)  # type: ignore[return-value]


def _load_yaml_dict(path: Path) -> dict[str, object]:
    if not path.exists():
        raise FileNotFoundError(path)
    try:
        import yaml

        with path.open("r", encoding="utf-8") as handle:
            loaded = yaml.safe_load(handle) or {}
        if not isinstance(loaded, dict):
            raise ValueError(f"{path} must contain a YAML mapping.")
        return loaded
    except ImportError:
        return _parse_minimal_vision_yaml(path)


def _parse_minimal_vision_yaml(path: Path) -> dict[str, object]:
    vision: dict[str, object] = {}
    templates: dict[str, dict[str, object]] = {}
    current_template: str | None = None
    in_templates = False

    for raw_line in path.read_text(encoding="utf-8").splitlines():
        line = raw_line.split("#", 1)[0].rstrip()
        stripped = line.strip()
        if not stripped or stripped == "vision:":
            continue

        if stripped == "primary_templates:":
            in_templates = True
            continue

        if in_templates and line.startswith("    ") and not line.startswith("      ") and stripped.endswith(":"):
            current_template = stripped[:-1]
            templates[current_template] = {}
            continue

        if in_templates and current_template and line.startswith("      ") and ":" in stripped:
            key, value = stripped.split(":", 1)
            templates[current_template][key.strip()] = _parse_scalar_or_list(value.strip())
            continue

        if line.startswith("  ") and not line.startswith("    ") and ":" in stripped:
            key, value = stripped.split(":", 1)
            vision[key.strip()] = _parse_scalar_or_list(value.strip())

    vision["primary_templates"] = templates
    return {"vision": vision}


def _parse_scalar_or_list(value: str) -> object:
    value = value.strip().strip("\"'")
    if value.startswith("[") and value.endswith("]"):
        return [int(item.strip()) for item in value[1:-1].split(",") if item.strip()]
    if value.isdigit():
        return int(value)
    return value
