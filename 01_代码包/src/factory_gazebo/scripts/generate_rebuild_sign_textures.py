#!/usr/bin/env python3
"""Generate independent BMP textures for the C15 rebuild sign panels."""

from __future__ import annotations

import pathlib
import struct
from ctypes import CDLL, POINTER, Structure, c_int32, c_uint32, c_uint8, c_void_p
from dataclasses import dataclass
from typing import Iterable, List, Tuple


PROJECT_DIR = pathlib.Path(__file__).resolve().parents[1]
MODEL_DIR = PROJECT_DIR / "models" / "c15_rebuild_signs"
TEXTURE_DIR = MODEL_DIR / "materials" / "textures"
MATERIAL_DIR = MODEL_DIR / "materials" / "scripts"

Color = Tuple[int, int, int]


APRILTAG_LIBRARY_CANDIDATES = (
    "libapriltag.so",
    "/opt/ros/humble/lib/x86_64-linux-gnu/libapriltag.so",
)


FONT = {
    " ": ["000", "000", "000", "000", "000"],
    "0": ["111", "101", "101", "101", "111"],
    "1": ["010", "110", "010", "010", "111"],
    "2": ["111", "001", "111", "100", "111"],
    "3": ["111", "001", "111", "001", "111"],
    "4": ["101", "101", "111", "001", "001"],
    "5": ["111", "100", "111", "001", "111"],
    "A": ["111", "101", "111", "101", "101"],
    "C": ["111", "100", "100", "100", "111"],
    "E": ["111", "100", "111", "100", "111"],
    "F": ["111", "100", "111", "100", "100"],
    "G": ["111", "100", "101", "101", "111"],
    "H": ["101", "101", "111", "101", "101"],
    "I": ["111", "010", "010", "010", "111"],
    "K": ["101", "110", "100", "110", "101"],
    "L": ["100", "100", "100", "100", "111"],
    "M": ["101", "111", "111", "101", "101"],
    "O": ["111", "101", "101", "101", "111"],
    "R": ["110", "101", "110", "101", "101"],
    "S": ["111", "100", "111", "001", "111"],
    "T": ["111", "010", "010", "010", "010"],
    "U": ["101", "101", "101", "101", "111"],
}


@dataclass(frozen=True)
class SignTexture:
    code: str
    title: str
    material: str
    texture: str
    accent: Color
    icon: str
    tag_number: int = 0


SIGNS = [
    SignTexture("H1", "FIRE", "C15RebuildSigns/H1Fire", "h1_fire.bmp", (218, 38, 24), "flame"),
    SignTexture("H2", "SMOKE", "C15RebuildSigns/H2Smoke", "h2_smoke.bmp", (86, 92, 102), "smoke"),
    SignTexture("H3", "LEAK", "C15RebuildSigns/H3Leak", "h3_leak.bmp", (30, 120, 210), "drop"),
    SignTexture("H4", "ELEC", "C15RebuildSigns/H4Electric", "h4_electric.bmp", (238, 180, 28), "bolt"),
    SignTexture("H5", "FALL", "C15RebuildSigns/H5Collapse", "h5_collapse.bmp", (115, 76, 45), "crack"),
    SignTexture("C1", "TAG11", "C15RebuildSigns/C1Tag11", "c1_tag11.bmp", (190, 34, 34), "tag", 11),
    SignTexture("C2", "TAG12", "C15RebuildSigns/C2Tag12", "c2_tag12.bmp", (36, 142, 84), "tag", 12),
    SignTexture("C3", "TAG13", "C15RebuildSigns/C3Tag13", "c3_tag13.bmp", (110, 72, 190), "tag", 13),
    SignTexture("C4", "TAG14", "C15RebuildSigns/C4Tag14", "c4_tag14.bmp", (44, 116, 190), "tag", 14),
]


class Canvas:
    def __init__(self, width: int = 256, height: int = 256, background: Color = (245, 247, 250)) -> None:
        self.width = width
        self.height = height
        self.pixels: List[List[Color]] = [[background for _ in range(width)] for _ in range(height)]

    def point(self, x: int, y: int, color: Color) -> None:
        if 0 <= x < self.width and 0 <= y < self.height:
            self.pixels[y][x] = color

    def rect(self, x0: int, y0: int, x1: int, y1: int, color: Color) -> None:
        for y in range(max(0, y0), min(self.height, y1)):
            for x in range(max(0, x0), min(self.width, x1)):
                self.pixels[y][x] = color

    def circle(self, cx: int, cy: int, radius: int, color: Color) -> None:
        radius2 = radius * radius
        for y in range(cy - radius, cy + radius + 1):
            for x in range(cx - radius, cx + radius + 1):
                if (x - cx) * (x - cx) + (y - cy) * (y - cy) <= radius2:
                    self.point(x, y, color)

    def line(self, x0: int, y0: int, x1: int, y1: int, color: Color, width: int = 3) -> None:
        steps = max(abs(x1 - x0), abs(y1 - y0), 1)
        for step in range(steps + 1):
            t = step / steps
            self.circle(round(x0 + (x1 - x0) * t), round(y0 + (y1 - y0) * t), width, color)

    def polygon(self, points: Iterable[Tuple[int, int]], color: Color) -> None:
        pts = list(points)
        min_y = max(0, min(y for _, y in pts))
        max_y = min(self.height - 1, max(y for _, y in pts))
        for y in range(min_y, max_y + 1):
            hits = []
            for index, (x1, y1) in enumerate(pts):
                x2, y2 = pts[(index + 1) % len(pts)]
                if y1 == y2:
                    continue
                if min(y1, y2) <= y < max(y1, y2):
                    hits.append(round(x1 + (y - y1) * (x2 - x1) / (y2 - y1)))
            hits.sort()
            for left, right in zip(hits[0::2], hits[1::2]):
                self.rect(left, y, right + 1, y + 1, color)


def draw_text(canvas: Canvas, text: str, x: int, y: int, scale: int, color: Color) -> None:
    cursor = x
    for char in text.upper():
        glyph = FONT.get(char, FONT[" "])
        for row_index, row in enumerate(glyph):
            for col_index, value in enumerate(row):
                if value == "1":
                    canvas.rect(
                        cursor + col_index * scale,
                        y + row_index * scale,
                        cursor + (col_index + 1) * scale,
                        y + (row_index + 1) * scale,
                        color,
                    )
        cursor += 4 * scale


def draw_icon(canvas: Canvas, sign: SignTexture) -> None:
    accent = sign.accent
    if sign.icon == "flame":
        canvas.polygon([(128, 42), (94, 128), (114, 120), (92, 190), (166, 190), (144, 122), (166, 132)], accent)
        canvas.polygon([(130, 88), (112, 164), (130, 150), (146, 190), (110, 190)], (255, 214, 58))
    elif sign.icon == "smoke":
        for cx, cy, radius in [(92, 112, 29), (130, 92, 35), (170, 116, 31), (122, 150, 27)]:
            canvas.circle(cx, cy, radius, (210, 214, 220))
        canvas.line(76, 182, 132, 162, accent, 5)
        canvas.line(126, 186, 184, 166, accent, 5)
        canvas.line(94, 206, 156, 190, accent, 4)
    elif sign.icon == "drop":
        canvas.polygon([(128, 52), (86, 146), (92, 184), (128, 208), (164, 184), (170, 146)], accent)
        canvas.circle(116, 166, 13, (188, 226, 255))
    elif sign.icon == "bolt":
        canvas.polygon([(150, 38), (90, 140), (128, 140), (106, 218), (170, 108), (132, 108)], accent)
    elif sign.icon == "crack":
        canvas.rect(70, 82, 188, 190, (224, 180, 92))
        canvas.line(116, 82, 138, 118, (18, 18, 18), 4)
        canvas.line(138, 118, 104, 154, (18, 18, 18), 4)
        canvas.line(104, 154, 148, 190, (18, 18, 18), 4)
        canvas.line(74, 190, 188, 190, (18, 18, 18), 6)
    elif sign.icon == "tag":
        draw_tag(canvas, sign.tag_number, 82, 56, accent)


def draw_tag(canvas: Canvas, tag_number: int, x: int, y: int, accent: Color) -> None:
    cells = render_tag36h11(tag_number) or fallback_tag_pattern(tag_number)
    cell_size = 11
    origin_x = x - 10
    origin_y = y - 10
    canvas.rect(origin_x - 8, origin_y - 8, origin_x + len(cells[0]) * cell_size + 8, origin_y + len(cells) * cell_size + 8, (245, 245, 245))
    for row, values in enumerate(cells):
        for col, value in enumerate(values):
            color = (12, 12, 12) if value else (245, 245, 245)
            canvas.rect(
                origin_x + col * cell_size,
                origin_y + row * cell_size,
                origin_x + (col + 1) * cell_size,
                origin_y + (row + 1) * cell_size,
                color,
            )
    canvas.rect(origin_x - 4, origin_y + len(cells) * cell_size + 8, origin_x + len(cells[0]) * cell_size + 4, origin_y + len(cells) * cell_size + 22, accent)


class ImageU8(Structure):
    _fields_ = [
        ("width", c_int32),
        ("height", c_int32),
        ("stride", c_int32),
        ("buf", POINTER(c_uint8)),
    ]


def _load_apriltag_library() -> CDLL | None:
    for candidate in APRILTAG_LIBRARY_CANDIDATES:
        try:
            return CDLL(candidate)
        except OSError:
            continue
    return None


def render_tag36h11(tag_number: int) -> List[List[int]] | None:
    """Render a real tag36h11 pattern when the ROS AprilTag library is present."""

    library = _load_apriltag_library()
    if library is None:
        return None

    library.tag36h11_create.restype = c_void_p
    library.tag36h11_destroy.argtypes = [c_void_p]
    library.apriltag_to_image.argtypes = [c_void_p, c_uint32]
    library.apriltag_to_image.restype = POINTER(ImageU8)
    library.image_u8_destroy.argtypes = [POINTER(ImageU8)]

    family = library.tag36h11_create()
    image = None
    try:
        image = library.apriltag_to_image(family, tag_number)
        source = image.contents
        return [
            [1 if source.buf[row * source.stride + col] < 128 else 0 for col in range(source.width)]
            for row in range(source.height)
        ]
    finally:
        if image is not None:
            library.image_u8_destroy(image)
        library.tag36h11_destroy(family)


def fallback_tag_pattern(tag_number: int) -> List[List[int]]:
    """Deterministic placeholder used only when libapriltag is unavailable."""

    cells: List[List[int]] = []
    seed = tag_number * 43 + 17
    for row in range(10):
        values: List[int] = []
        for col in range(10):
            outer_white = row in {0, 9} or col in {0, 9}
            black_border = row in {1, 8} or col in {1, 8}
            bit = (seed >> ((row * 10 + col) % 13)) & 1
            values.append(0 if outer_white else 1 if black_border or bit else 0)
        cells.append(values)
    return cells


def make_texture(sign: SignTexture) -> Canvas:
    canvas = Canvas()
    canvas.rect(0, 0, 256, 256, (16, 18, 22))
    canvas.rect(10, 10, 246, 246, (246, 248, 250))
    canvas.rect(10, 10, 246, 44, sign.accent)
    draw_text(canvas, sign.code, 24, 18, 5, (255, 255, 255))
    draw_text(canvas, sign.title, 28, 212, 4, (22, 22, 24))
    draw_icon(canvas, sign)
    return canvas


def write_bmp(path: pathlib.Path, canvas: Canvas) -> None:
    padding = (4 - (canvas.width * 3) % 4) % 4
    pixel_bytes = (canvas.width * 3 + padding) * canvas.height
    with path.open("wb") as handle:
        handle.write(b"BM")
        handle.write(struct.pack("<IHHI", 54 + pixel_bytes, 0, 0, 54))
        handle.write(struct.pack("<IIIHHIIIIII", 40, canvas.width, canvas.height, 1, 24, 0, pixel_bytes, 2835, 2835, 0, 0))
        for y in range(canvas.height - 1, -1, -1):
            for red, green, blue in canvas.pixels[y]:
                handle.write(bytes((blue, green, red)))
            handle.write(b"\0" * padding)


def write_material_script() -> None:
    lines = ["// Auto-generated by scripts/generate_rebuild_sign_textures.py", ""]
    for sign in SIGNS:
        lines.extend(
            [
                f"material {sign.material}",
                "{",
                "  technique",
                "  {",
                "    pass",
                "    {",
                "      lighting off",
                "      texture_unit",
                "      {",
                f"        texture {sign.texture}",
                "      }",
                "    }",
                "  }",
                "}",
                "",
            ]
        )
    (MATERIAL_DIR / "c15_rebuild_signs.material").write_text("\n".join(lines), encoding="utf-8")


def write_model_files() -> None:
    (MODEL_DIR / "model.config").write_text(
        """<?xml version="1.0"?>
<model>
  <name>c15_rebuild_signs</name>
  <version>1.0</version>
  <sdf version="1.6">model.sdf</sdf>
  <author><name>Li Kang C15 Rebuild</name></author>
  <description>Material package for unique C15 rebuild sign textures.</description>
</model>
""",
        encoding="utf-8",
    )
    (MODEL_DIR / "model.sdf").write_text(
        """<?xml version="1.0"?>
<sdf version="1.6">
  <model name="c15_rebuild_signs">
    <static>true</static>
    <link name="material_package_placeholder"/>
  </model>
</sdf>
""",
        encoding="utf-8",
    )


def main() -> None:
    TEXTURE_DIR.mkdir(parents=True, exist_ok=True)
    MATERIAL_DIR.mkdir(parents=True, exist_ok=True)
    for sign in SIGNS:
        write_bmp(TEXTURE_DIR / sign.texture, make_texture(sign))
    write_material_script()
    write_model_files()
    print(f"[C15_REBUILD_SIGNS] Generated {len(SIGNS)} unique textures under {TEXTURE_DIR}")


if __name__ == "__main__":
    main()
