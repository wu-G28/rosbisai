#!/usr/bin/env python3
"""Generate the static Nav2 map for the C15 rebuild world."""

from __future__ import annotations

import argparse
from dataclasses import dataclass
from pathlib import Path


RESOLUTION = 0.03
ORIGIN_X = -1.5
ORIGIN_Y = -1.5
WIDTH = 100
HEIGHT = 100
FREE = 254
OCCUPIED = 0


@dataclass(frozen=True)
class Box2D:
    center_x: float
    center_y: float
    size_x: float
    size_y: float

    def contains(self, x: float, y: float) -> bool:
        return (
            self.center_x - self.size_x / 2.0 <= x <= self.center_x + self.size_x / 2.0
            and self.center_y - self.size_y / 2.0 <= y <= self.center_y + self.size_y / 2.0
        )


STATIC_WALLS = (
    Box2D(0.0, 1.5, 3.0, 0.06),
    Box2D(0.0, -1.5, 3.0, 0.06),
    Box2D(-1.5, 0.0, 0.06, 3.0),
    Box2D(1.5, 0.0, 0.06, 3.0),
    Box2D(-0.4, -0.55, 0.10, 1.90),
    Box2D(-0.25, 0.4, 0.30, 0.10),
    Box2D(0.95, 0.4, 1.10, 0.10),
)


def cell_center(col: int, row: int) -> tuple[float, float]:
    x = ORIGIN_X + (col + 0.5) * RESOLUTION
    y = ORIGIN_Y + (HEIGHT - row - 0.5) * RESOLUTION
    return x, y


def build_map() -> bytes:
    pixels = bytearray(WIDTH * HEIGHT)
    for row in range(HEIGHT):
        for col in range(WIDTH):
            x, y = cell_center(col, row)
            pixels[row * WIDTH + col] = OCCUPIED if any(wall.contains(x, y) for wall in STATIC_WALLS) else FREE
    header = f"P5\n# Generated from factory_rescue.world static walls.\n{WIDTH} {HEIGHT}\n255\n".encode("ascii")
    return header + bytes(pixels)


def main() -> None:
    parser = argparse.ArgumentParser(description="Generate factory_map.pgm for Nav2.")
    parser.add_argument(
        "--output",
        type=Path,
        default=Path(__file__).resolve().parents[1] / "maps" / "factory_map.pgm",
    )
    args = parser.parse_args()
    args.output.parent.mkdir(parents=True, exist_ok=True)
    args.output.write_bytes(build_map())
    print(f"wrote {args.output} ({WIDTH}x{HEIGHT}, resolution={RESOLUTION})")


if __name__ == "__main__":
    main()
