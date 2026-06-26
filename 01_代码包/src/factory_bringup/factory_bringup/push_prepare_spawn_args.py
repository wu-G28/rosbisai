"""Print Gazebo spawn launch arguments for the entrance push prepare pose."""

from __future__ import annotations

import argparse
from pathlib import Path
from typing import Any, Mapping

try:
    import yaml
except ImportError:
    yaml = None

from factory_mission.mission_config import push_plan_from_config


def _default_mission_config() -> Path:
    candidates: list[Path] = []
    try:
        from ament_index_python.packages import get_package_share_directory

        candidates.append(Path(get_package_share_directory("factory_mission")) / "config" / "mission_params.yaml")
    except Exception:
        pass

    cwd = Path.cwd()
    candidates.extend(
        [
            cwd / "config" / "mission_params.yaml",
            cwd / "src" / "factory_mission" / "config" / "mission_params.yaml",
        ]
    )
    for candidate in candidates:
        if candidate.exists():
            return candidate
    raise FileNotFoundError("Could not locate mission_params.yaml.")


def load_mission_config(config_path: str | Path | None = None) -> Mapping[str, Any]:
    if yaml is None:
        raise RuntimeError("PyYAML is required to load mission_params.yaml.")
    path = Path(config_path) if config_path else _default_mission_config()
    loaded = yaml.safe_load(path.read_text(encoding="utf-8")) or {}
    if not isinstance(loaded, dict):
        raise ValueError(f"{path} must contain a YAML mapping.")
    return loaded


def build_spawn_args(config_path: str | Path | None = None, spawn_z: float = 0.01) -> tuple[str, ...]:
    plan = push_plan_from_config(load_mission_config(config_path))
    pose = plan.prepare_pose
    return (
        f"spawn_x:={pose.x:.4f}",
        f"spawn_y:={pose.y:.4f}",
        f"spawn_z:={spawn_z:.4f}",
        f"spawn_yaw:={pose.yaw:.4f}",
    )


def main() -> None:
    parser = argparse.ArgumentParser(description="Print clearing-local spawn launch arguments, one per line.")
    parser.add_argument("--mission-config", default="")
    parser.add_argument("--spawn-z", type=float, default=0.01)
    args = parser.parse_args()

    for item in build_spawn_args(args.mission_config or None, args.spawn_z):
        print(item)


if __name__ == "__main__":
    main()
