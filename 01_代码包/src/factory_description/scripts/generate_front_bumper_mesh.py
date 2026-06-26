#!/usr/bin/env python3
"""Generate visual STL meshes for the rebuilt C15 rescue robot."""

from __future__ import annotations

from pathlib import Path


ROOT = Path(__file__).resolve().parents[1]
MESH_DIR = ROOT / "meshes"
BUMPER_OUTPUT = MESH_DIR / "front_bumper_curved.stl"
BODY_OUTPUT = MESH_DIR / "rescue_body_shell.stl"


def front_x(y: float) -> float:
    half_width = 0.19
    return 0.036 - 0.030 * (abs(y) / half_width) ** 1.9


def back_x(y: float) -> float:
    return front_x(y) - 0.045


def _normal(a, b, c):
    ux, uy, uz = b[0] - a[0], b[1] - a[1], b[2] - a[2]
    vx, vy, vz = c[0] - a[0], c[1] - a[1], c[2] - a[2]
    nx = uy * vz - uz * vy
    ny = uz * vx - ux * vz
    nz = ux * vy - uy * vx
    length = (nx * nx + ny * ny + nz * nz) ** 0.5
    if length == 0:
        return 0.0, 0.0, 0.0
    return nx / length, ny / length, nz / length


def tri(handle, a, b, c) -> None:
    nx, ny, nz = _normal(a, b, c)
    handle.write(f"  facet normal {nx:.6f} {ny:.6f} {nz:.6f}\n")
    handle.write("    outer loop\n")
    for point in (a, b, c):
        handle.write(f"      vertex {point[0]:.6f} {point[1]:.6f} {point[2]:.6f}\n")
    handle.write("    endloop\n")
    handle.write("  endfacet\n")


def write_bumper_mesh() -> None:
    segments = 32
    half_width = 0.19
    half_height = 0.07
    ys = [-half_width + 2 * half_width * i / segments for i in range(segments + 1)]

    with BUMPER_OUTPUT.open("w", encoding="ascii") as handle:
        handle.write("solid front_bumper_curved\n")

        for i in range(segments):
            y0, y1 = ys[i], ys[i + 1]
            f0b = (front_x(y0), y0, -half_height)
            f0t = (front_x(y0), y0, half_height)
            f1b = (front_x(y1), y1, -half_height)
            f1t = (front_x(y1), y1, half_height)
            b0b = (back_x(y0), y0, -half_height)
            b0t = (back_x(y0), y0, half_height)
            b1b = (back_x(y1), y1, -half_height)
            b1t = (back_x(y1), y1, half_height)

            tri(handle, f0b, f1b, f1t)
            tri(handle, f0b, f1t, f0t)
            tri(handle, b1b, b0b, b0t)
            tri(handle, b1b, b0t, b1t)
            tri(handle, f0t, f1t, b1t)
            tri(handle, f0t, b1t, b0t)
            tri(handle, b0b, b1b, f1b)
            tri(handle, b0b, f1b, f0b)

        y_left = ys[0]
        tri(handle, (front_x(y_left), y_left, -half_height), (back_x(y_left), y_left, -half_height), (back_x(y_left), y_left, half_height))
        tri(handle, (front_x(y_left), y_left, -half_height), (back_x(y_left), y_left, half_height), (front_x(y_left), y_left, half_height))

        y_right = ys[-1]
        tri(handle, (back_x(y_right), y_right, -half_height), (front_x(y_right), y_right, -half_height), (front_x(y_right), y_right, half_height))
        tri(handle, (back_x(y_right), y_right, -half_height), (front_x(y_right), y_right, half_height), (back_x(y_right), y_right, half_height))

        handle.write("endsolid front_bumper_curved\n")


def section_vertices(x: float, bottom_half_width: float, top_half_width: float, bottom_z: float, top_z: float):
    return [
        (x, -bottom_half_width, bottom_z),
        (x, bottom_half_width, bottom_z),
        (x, top_half_width, top_z),
        (x, -top_half_width, top_z),
    ]


def write_sectioned_shell(handle, sections) -> None:
    def shell_tri(a, b, c) -> None:
        tri(handle, c, b, a)

    for i in range(len(sections) - 1):
        a = section_vertices(*sections[i])
        b = section_vertices(*sections[i + 1])

        shell_tri(a[0], b[0], b[1])
        shell_tri(a[0], b[1], a[1])
        shell_tri(a[1], b[1], b[2])
        shell_tri(a[1], b[2], a[2])
        shell_tri(a[2], b[2], b[3])
        shell_tri(a[2], b[3], a[3])
        shell_tri(a[3], b[3], b[0])
        shell_tri(a[3], b[0], a[0])

    first = section_vertices(*sections[0])
    shell_tri(first[0], first[1], first[2])
    shell_tri(first[0], first[2], first[3])

    last = section_vertices(*sections[-1])
    shell_tri(last[1], last[0], last[3])
    shell_tri(last[1], last[3], last[2])


def body_width_factor(x: float) -> float:
    end_taper = min(abs(x) / 0.17, 1.0)
    return 1.0 - 0.12 * end_taper ** 2


def hull_top_z(x: float) -> float:
    if x > 0.09:
        return 0.066 - 0.035 * ((x - 0.09) / 0.08)
    if x < -0.12:
        return 0.046 + 0.020 * ((x + 0.17) / 0.05)
    return 0.066


def write_body_shell_mesh() -> None:
    xs = [-0.17 + 0.34 * i / 18 for i in range(19)]
    hull_sections = [
        (
            x,
            0.145 * body_width_factor(x),
            0.112 * body_width_factor(x),
            -0.074,
            hull_top_z(x),
        )
        for x in xs
    ]

    deck_xs = [-0.075 + 0.15 * i / 8 for i in range(9)]
    deck_sections = [
        (
            x,
            0.088 - 0.010 * min(abs(x) / 0.075, 1.0),
            0.062 - 0.008 * min(abs(x) / 0.075, 1.0),
            0.066,
            0.086 - 0.006 * min(abs(x) / 0.075, 1.0),
        )
        for x in deck_xs
    ]

    with BODY_OUTPUT.open("w", encoding="ascii") as handle:
        handle.write("solid rescue_body_shell\n")
        write_sectioned_shell(handle, hull_sections)
        write_sectioned_shell(handle, deck_sections)
        handle.write("endsolid rescue_body_shell\n")


def main() -> None:
    MESH_DIR.mkdir(parents=True, exist_ok=True)
    write_bumper_mesh()
    write_body_shell_mesh()
    print(f"[C15_REBUILD] Wrote {BUMPER_OUTPUT}")
    print(f"[C15_REBUILD] Wrote {BODY_OUTPUT}")


if __name__ == "__main__":
    main()
