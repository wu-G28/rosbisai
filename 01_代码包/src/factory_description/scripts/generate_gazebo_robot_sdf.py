#!/usr/bin/env python3
"""Generate a Gazebo SDF robot model with explicit visual materials."""

from __future__ import annotations

import argparse
import subprocess
import tempfile
import xml.etree.ElementTree as ET
from pathlib import Path


ROOT = Path(__file__).resolve().parents[1]
DEFAULT_XACRO = ROOT / "urdf" / "rescue_robot.urdf.xacro"
DEFAULT_OUTPUT = ROOT / "sdf" / "rescue_robot_gazebo.sdf"

MATERIALS = {
    "Gazebo/Black": {
        "ambient": "0.02 0.02 0.02 1",
        "diffuse": "0.02 0.02 0.02 1",
        "specular": "0.01 0.01 0.01 1",
    },
    "Gazebo/DarkGrey": {
        "ambient": "0.08 0.08 0.09 1",
        "diffuse": "0.08 0.08 0.09 1",
        "specular": "0.02 0.02 0.02 1",
    },
    "Gazebo/Blue": {
        "ambient": "0.00 0.42 1.00 1",
        "diffuse": "0.00 0.42 1.00 1",
        "specular": "0.05 0.05 0.05 1",
    },
}


def _material_name(visual_name: str) -> str:
    name = visual_name.lower()
    if any(token in name for token in ("rim", "blue_ring", "led", "lens_accent", "wheel_hub_accent")):
        return "Gazebo/Blue"
    if any(token in name for token in ("front_face_panel", "side_panel", "top_armor_panel", "camera_case")):
        return "Gazebo/DarkGrey"
    if any(token in name for token in ("lidar", "hub_center", "camera_glass", "camera_lens")):
        return "Gazebo/DarkGrey"
    if any(token in name for token in ("chassis", "deck", "hood", "screw", "tire", "bumper")):
        return "Gazebo/Black"
    raise ValueError(f"No Gazebo material mapping for visual: {visual_name}")


def _replace_material(visual: ET.Element, material_name: str) -> None:
    for old in list(visual.findall("material")):
        visual.remove(old)

    values = MATERIALS[material_name]
    material = ET.SubElement(visual, "material")
    script = ET.SubElement(material, "script")
    ET.SubElement(script, "name").text = material_name
    ET.SubElement(script, "uri").text = "file://media/materials/scripts/gazebo.material"
    for tag in ("ambient", "diffuse", "specular"):
        ET.SubElement(material, tag).text = values[tag]


def _render_xacro_to_sdf(xacro_path: Path) -> ET.ElementTree:
    with tempfile.TemporaryDirectory(prefix="c15_robot_sdf_") as tmp:
        urdf_path = Path(tmp) / "robot.urdf"
        sdf_path = Path(tmp) / "robot.sdf"
        urdf = subprocess.run(
            ["xacro", str(xacro_path)],
            check=True,
            stdout=subprocess.PIPE,
            text=True,
        ).stdout
        urdf_path.write_text(urdf, encoding="utf-8")
        sdf = subprocess.run(
            ["gz", "sdf", "-p", str(urdf_path)],
            check=True,
            stdout=subprocess.PIPE,
            text=True,
        ).stdout
        sdf_path.write_text(sdf, encoding="utf-8")
        return ET.parse(sdf_path)


def generate(xacro_path: Path, output_path: Path) -> None:
    tree = _render_xacro_to_sdf(xacro_path)
    visuals = tree.findall(".//visual")
    if not visuals:
        raise RuntimeError("Generated SDF has no visual elements.")

    for visual in visuals:
        _replace_material(visual, _material_name(visual.attrib.get("name", "")))

    ET.indent(tree, space="  ")
    output_path.parent.mkdir(parents=True, exist_ok=True)
    tree.write(output_path, encoding="utf-8", xml_declaration=False)


def main() -> None:
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--xacro", type=Path, default=DEFAULT_XACRO)
    parser.add_argument("--output", type=Path, default=DEFAULT_OUTPUT)
    args = parser.parse_args()
    generate(args.xacro, args.output)


if __name__ == "__main__":
    main()
