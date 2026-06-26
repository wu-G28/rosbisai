"""Drive the configured core scan route and wait for real AprilTag completion."""

from __future__ import annotations

import argparse
import json
import math
import time
from dataclasses import dataclass
from pathlib import Path

try:
    import yaml
except ImportError:
    yaml = None

try:
    import rclpy
    from geometry_msgs.msg import Twist
    from std_msgs.msg import String
except ImportError:
    rclpy = None
    Twist = None
    String = None

try:
    from ament_index_python.packages import get_package_share_directory
except ImportError:
    get_package_share_directory = None

from .nav_entry_check import (
    RETRYABLE_NAV_STATUSES,
    STATUS_POSITION_REACHED,
    STATUS_SUCCEEDED,
    STATUS_UNKNOWN,
    NavEntryCheckNode,
    NavPose2D,
    OdomPoint,
    _load_mission_data,
    _override_pose,
    _pose_from_values,
    planar_distance,
    status_name,
)


DEFAULT_CORE_STATUS_TOPIC = "/factory_vision/core_targets"
DEFAULT_CORE_DETAIL_TOPIC = "/factory_vision/core_target_details"
DEFAULT_EXPECTED_STATUS = "CORE 4/4"


@dataclass(frozen=True)
class CoreTagView:
    tag_id: int
    x: float
    y: float
    yaw: float


def load_core_scan_goals(config_path: str | Path | None = None) -> tuple[NavPose2D, ...]:
    data = _load_mission_data(config_path)
    goals = data["navigation_goals"].get("core_scan_points", [])
    return tuple(_pose_from_values(goal) for goal in goals)


def _normalize_angle(angle: float) -> float:
    while angle > math.pi:
        angle -= 2.0 * math.pi
    while angle < -math.pi:
        angle += 2.0 * math.pi
    return angle


def _default_tag_map_path() -> Path:
    if get_package_share_directory is not None:
        return Path(get_package_share_directory("factory_vision")) / "config" / "tag_map.yaml"
    return Path(__file__).resolve().parents[2] / "factory_vision" / "config" / "tag_map.yaml"


def load_core_tag_views(tag_map_path: str | Path | None = None) -> dict[int, CoreTagView]:
    if yaml is None:
        raise RuntimeError("PyYAML is required to load the AprilTag map for visual core scan planning.")
    path = Path(tag_map_path) if tag_map_path else _default_tag_map_path()
    data = yaml.safe_load(path.read_text(encoding="utf-8"))
    views: dict[int, CoreTagView] = {}
    for raw_tag_id, entry in data["apriltags"].items():
        pose = entry["map_pose"]
        tag_id = int(raw_tag_id)
        views[tag_id] = CoreTagView(tag_id=tag_id, x=float(pose[0]), y=float(pose[1]), yaw=float(pose[2]))
    return views


def parse_core_detail(detail_text: str) -> tuple[tuple[int, ...], tuple[int, ...]]:
    if not detail_text.strip():
        return (), ()
    payload = json.loads(detail_text)
    stable = tuple(sorted(int(tag_id) for tag_id in payload.get("stable_tag_ids", [])))
    missing = tuple(sorted(int(tag_id) for tag_id in payload.get("missing_tag_ids", [])))
    return stable, missing


def _view_pose_for_tag(target: CoreTagView, observe_distance: float, lateral_offset: float) -> NavPose2D:
    normal_x = math.cos(target.yaw)
    normal_y = math.sin(target.yaw)
    tangent_x = -math.sin(target.yaw)
    tangent_y = math.cos(target.yaw)
    return NavPose2D(
        target.x + normal_x * observe_distance + tangent_x * lateral_offset,
        target.y + normal_y * observe_distance + tangent_y * lateral_offset,
        _normalize_angle(target.yaw + math.pi),
    )


def build_visual_reacquire_goals(
    tag_views: dict[int, CoreTagView],
    missing_tag_ids: tuple[int, ...],
    current: OdomPoint | None,
    observe_distance: float,
    side_offset: float,
) -> tuple[NavPose2D, ...]:
    goals: list[NavPose2D] = []
    lateral_offsets = (side_offset, -side_offset) if side_offset > 0.0 else (0.0,)
    for tag_id in missing_tag_ids:
        target = tag_views.get(tag_id)
        if target is None:
            continue
        candidates = tuple(_view_pose_for_tag(target, observe_distance, offset) for offset in lateral_offsets)
        if current is not None:
            candidates = tuple(
                sorted(candidates, key=lambda goal: planar_distance(current, OdomPoint(goal.x, goal.y)))
            )
        goals.extend(candidates)
    if current is not None:
        goals.sort(key=lambda goal: planar_distance(current, OdomPoint(goal.x, goal.y)))
    return tuple(goals)


def build_core_scan_spawn_args(config_path: str | Path | None = None, spawn_z: float = 0.01) -> tuple[str, ...]:
    goals = load_core_scan_goals(config_path)
    if not goals:
        raise ValueError("navigation_goals.core_scan_points must contain at least one pose.")
    first = goals[0]
    return (
        f"spawn_x:={first.x:.4f}",
        f"spawn_y:={first.y:.4f}",
        f"spawn_z:={spawn_z:.4f}",
        f"spawn_yaw:={first.yaw:.4f}",
    )


@dataclass(frozen=True)
class CoreScanCheckResult:
    route_expected: int
    route_reached: int
    final_goal: NavPose2D | None
    end_odom: OdomPoint | None
    sample_count: int
    goal_tolerance: float
    action_status: int
    status_line: str
    expected_status: str = DEFAULT_EXPECTED_STATUS

    @property
    def distance_to_goal(self) -> float:
        if self.final_goal is None or self.end_odom is None:
            return float("inf")
        return planar_distance(self.end_odom, OdomPoint(self.final_goal.x, self.final_goal.y))

    @property
    def status_complete(self) -> bool:
        return self.status_line.strip() == self.expected_status

    @property
    def route_complete(self) -> bool:
        return self.route_expected > 0 and self.route_reached == self.route_expected

    @property
    def ok(self) -> bool:
        return self.route_complete and self.status_complete and self.sample_count >= 2

    @property
    def output_line(self) -> str:
        status = "PASS" if self.ok else "FAIL"
        return (
            f"CORE SCAN {status} route_reached={self.route_reached}/{self.route_expected} "
            f"status={self.status_line or 'MISSING'} action={status_name(self.action_status)} "
            f"distance_to_goal={self.distance_to_goal:.3f}m"
        )


class CoreScanCheckNode(NavEntryCheckNode):
    def __init__(
        self,
        odom_topic: str,
        action_name: str,
        initial_pose_topic: str,
        status_topic: str,
        detail_topic: str,
        cmd_vel_topic: str,
    ) -> None:
        super().__init__(odom_topic, action_name, initial_pose_topic)
        self._core_status_line = ""
        self._core_status_samples = 0
        self._core_detail_samples = 0
        self._stable_tag_ids: tuple[int, ...] = ()
        self._missing_tag_ids: tuple[int, ...] = ()
        self.core_status_sub = self.create_subscription(String, status_topic, self._on_core_status, 10)
        self.core_detail_sub = self.create_subscription(String, detail_topic, self._on_core_detail, 10)
        self.cmd_vel_pub = self.create_publisher(Twist, cmd_vel_topic, 10) if Twist is not None else None

    def _on_core_status(self, msg: String) -> None:
        self._core_status_line = msg.data.strip()
        self._core_status_samples += 1

    def _on_core_detail(self, msg: String) -> None:
        try:
            self._stable_tag_ids, self._missing_tag_ids = parse_core_detail(msg.data)
            self._core_detail_samples += 1
        except (TypeError, ValueError, json.JSONDecodeError):
            return

    @property
    def core_status_line(self) -> str:
        return self._core_status_line

    @property
    def core_status_samples(self) -> int:
        return self._core_status_samples

    @property
    def core_detail_samples(self) -> int:
        return self._core_detail_samples

    @property
    def stable_tag_ids(self) -> tuple[int, ...]:
        return self._stable_tag_ids

    @property
    def missing_tag_ids(self) -> tuple[int, ...]:
        return self._missing_tag_ids

    def wait_for_core_status(self, expected_status: str, timeout_sec: float) -> bool:
        deadline = time.monotonic() + timeout_sec
        while time.monotonic() < deadline:
            if self._core_status_line == expected_status:
                return True
            rclpy.spin_once(self, timeout_sec=0.1)
        return self._core_status_line == expected_status

    def wait_for_core_detail(self, timeout_sec: float) -> bool:
        deadline = time.monotonic() + timeout_sec
        while time.monotonic() < deadline and self._core_detail_samples < 1:
            rclpy.spin_once(self, timeout_sec=0.1)
        return self._core_detail_samples >= 1

    def rotate_for_core_status(self, expected_status: str, angular_z: float, duration_sec: float) -> bool:
        if self.cmd_vel_pub is None or Twist is None:
            return False

        twist = Twist()
        twist.angular.z = angular_z
        stop = Twist()
        deadline = time.monotonic() + max(0.0, duration_sec)
        try:
            while time.monotonic() < deadline:
                self.cmd_vel_pub.publish(twist)
                rclpy.spin_once(self, timeout_sec=0.05)
                if self._core_status_line == expected_status:
                    return True
            return self._core_status_line == expected_status
        finally:
            for _ in range(3):
                self.cmd_vel_pub.publish(stop)
                rclpy.spin_once(self, timeout_sec=0.02)


def _print_route(goals: tuple[NavPose2D, ...]) -> None:
    for index, waypoint in enumerate(goals, start=1):
        print(f"[CORE_SCAN] waypoint {index}/{len(goals)}=({waypoint.x:.3f},{waypoint.y:.3f},{waypoint.yaw:.3f})")


def _current_goal(node: CoreScanCheckNode, fallback: NavPose2D) -> NavPose2D:
    current = node.latest_odom
    if current is None:
        return fallback
    return NavPose2D(current.x, current.y, fallback.yaw)


def _run_visual_sweep(node: CoreScanCheckNode, args: argparse.Namespace, label: str) -> bool:
    if not args.visual_sweep:
        return False
    sweep_steps = (
        args.visual_sweep_angular_speed,
        -args.visual_sweep_angular_speed,
        -args.visual_sweep_angular_speed,
        args.visual_sweep_angular_speed,
    )
    for index, angular_z in enumerate(sweep_steps, start=1):
        print(
            f"[CORE_SCAN][SWEEP] {label} step={index}/{len(sweep_steps)} "
            f"angular_z={angular_z:.2f} duration={args.visual_sweep_step_duration:.1f}s"
        )
        if node.rotate_for_core_status(args.expected_status, angular_z, args.visual_sweep_step_duration):
            print(
                f"[CORE_SCAN][SWEEP] {label} status={node.core_status_line} "
                f"stable={list(node.stable_tag_ids)} missing={list(node.missing_tag_ids)}"
            )
            return True
    return node.core_status_line == args.expected_status


def run_check(args: argparse.Namespace) -> int:
    if rclpy is None or String is None:
        raise RuntimeError("ROS 2 rclpy and std_msgs are required. Run this inside the WSL ROS 2 environment.")

    goals = load_core_scan_goals(args.mission_config or None)
    if not goals:
        raise RuntimeError("No core scan points configured in navigation_goals.core_scan_points.")

    start = _override_pose(goals[0], args.start_x, args.start_y, args.start_yaw)

    rclpy.init()
    node = CoreScanCheckNode(
        args.odom_topic,
        args.action_name,
        args.initial_pose_topic,
        args.status_topic,
        args.detail_topic,
        args.cmd_vel_topic,
    )
    try:
        node.wait_for_odom(args.odom_timeout)
        if not args.skip_initial_pose:
            node.publish_initial_pose(start, args.initial_pose_repeat)
            time.sleep(args.initial_pose_settle)

        action_status = STATUS_UNKNOWN
        route_reached = 0
        segment_timeout = args.segment_timeout if args.segment_timeout > 0 else args.timeout
        route: tuple[NavPose2D, ...] = goals
        visual_detail_ready = False
        if args.visual_reacquire:
            visual_detail_ready = node.wait_for_core_detail(args.visual_decision_timeout)
            if visual_detail_ready:
                tag_views = load_core_tag_views(args.tag_map_path or None)
                missing = node.missing_tag_ids or tuple(sorted(tag_views))
                route = build_visual_reacquire_goals(
                    tag_views=tag_views,
                    missing_tag_ids=missing,
                    current=node.latest_odom,
                    observe_distance=args.visual_observe_distance,
                    side_offset=args.visual_side_offset,
                )[: args.visual_max_goals]
                print(
                    "[CORE_SCAN][VISION] "
                    f"stable={list(node.stable_tag_ids)} missing={list(missing)} "
                    f"generated_goals={len(route)}"
                )
            else:
                print("[CORE_SCAN][VISION] detail_unavailable=true fallback=configured_route")
        _print_route(route)

        last_reached_goal: NavPose2D | None = None
        last_attempted_goal: NavPose2D | None = route[-1] if route else None

        if _run_visual_sweep(node, args, "initial"):
            route_reached = 1
            action_status = STATUS_POSITION_REACHED
            last_reached_goal = _current_goal(node, start)
            print(
                f"[CORE_SCAN] observe sweep status={node.core_status_line or 'MISSING'} "
                f"samples={node.core_status_samples} stable={list(node.stable_tag_ids)} "
                f"missing={list(node.missing_tag_ids)}"
            )

        for index, waypoint in enumerate(route, start=1):
            if node.core_status_line == args.expected_status:
                break
            last_attempted_goal = waypoint
            for attempt in range(args.goal_retry_count + 1):
                action_status = node.navigate_to(waypoint, segment_timeout, args.goal_tolerance)
                if action_status not in RETRYABLE_NAV_STATUSES:
                    break
                if attempt < args.goal_retry_count:
                    print(
                        f"[CORE_SCAN] waypoint {index} {status_name(action_status).lower()}; "
                        "retrying after Nav2 settles"
                    )
                    time.sleep(args.goal_retry_delay)
            if action_status not in {STATUS_SUCCEEDED, STATUS_POSITION_REACHED}:
                print(
                    f"[CORE_SCAN] waypoint {index} {status_name(action_status).lower()} "
                    "skip_to_next=true"
                )
                continue

            route_reached += 1
            last_reached_goal = waypoint
            node.wait_for_core_status(args.expected_status, args.observe_timeout)
            print(
                f"[CORE_SCAN] observe {index}/{len(route)} status={node.core_status_line or 'MISSING'} "
                f"samples={node.core_status_samples} stable={list(node.stable_tag_ids)} "
                f"missing={list(node.missing_tag_ids)}"
            )
            if node.core_status_line == args.expected_status:
                break
            if index < len(route) and args.waypoint_settle > 0:
                time.sleep(args.waypoint_settle)

        if node.core_status_line != args.expected_status:
            node.wait_for_core_status(args.expected_status, args.final_status_timeout)

        for _ in range(10):
            rclpy.spin_once(node, timeout_sec=0.05)

        result = CoreScanCheckResult(
            route_expected=route_reached if node.core_status_line == args.expected_status else len(route),
            route_reached=route_reached,
            final_goal=last_reached_goal or last_attempted_goal,
            end_odom=node.latest_odom,
            sample_count=node.sample_count,
            goal_tolerance=args.goal_tolerance,
            action_status=action_status,
            status_line=node.core_status_line,
            expected_status=args.expected_status,
        )

        print(f"[CORE_SCAN] start=({start.x:.3f},{start.y:.3f},{start.yaw:.3f})")
        if result.end_odom is not None:
            print(f"[CORE_SCAN] end_odom=({result.end_odom.x:.3f},{result.end_odom.y:.3f})")
        else:
            print("[CORE_SCAN] end_odom=MISSING")
        print(f"[CORE_SCAN] status_samples={node.core_status_samples}")
        print(result.output_line)
        return 0 if result.ok else 1
    finally:
        node.destroy_node()
        rclpy.shutdown()


def main() -> None:
    parser = argparse.ArgumentParser(description="Drive core_scan_points and wait for TAG11-TAG14 completion.")
    parser.add_argument("--mission-config", default="")
    parser.add_argument("--timeout", type=float, default=120.0)
    parser.add_argument("--segment-timeout", type=float, default=35.0)
    parser.add_argument("--observe-timeout", type=float, default=5.0)
    parser.add_argument("--final-status-timeout", type=float, default=10.0)
    parser.add_argument("--goal-retry-count", type=int, default=2)
    parser.add_argument("--goal-retry-delay", type=float, default=2.0)
    parser.add_argument("--waypoint-settle", type=float, default=0.6)
    parser.add_argument("--odom-timeout", type=float, default=12.0)
    parser.add_argument("--goal-tolerance", type=float, default=0.24)
    parser.add_argument("--initial-pose-repeat", type=int, default=20)
    parser.add_argument("--initial-pose-settle", type=float, default=1.0)
    parser.add_argument("--odom-topic", default="/odom")
    parser.add_argument("--action-name", default="navigate_to_pose")
    parser.add_argument("--initial-pose-topic", default="/initialpose")
    parser.add_argument("--cmd-vel-topic", default="/cmd_vel")
    parser.add_argument("--status-topic", default=DEFAULT_CORE_STATUS_TOPIC)
    parser.add_argument("--detail-topic", default=DEFAULT_CORE_DETAIL_TOPIC)
    parser.add_argument("--expected-status", default=DEFAULT_EXPECTED_STATUS)
    parser.add_argument("--visual-reacquire", action=argparse.BooleanOptionalAction, default=True)
    parser.add_argument("--visual-decision-timeout", type=float, default=4.0)
    parser.add_argument("--visual-observe-distance", type=float, default=0.52)
    parser.add_argument("--visual-side-offset", type=float, default=0.20)
    parser.add_argument("--visual-max-goals", type=int, default=8)
    parser.add_argument("--visual-sweep", action=argparse.BooleanOptionalAction, default=True)
    parser.add_argument("--visual-sweep-angular-speed", type=float, default=0.55)
    parser.add_argument("--visual-sweep-step-duration", type=float, default=1.6)
    parser.add_argument("--tag-map-path", default="")
    parser.add_argument("--start-x", type=float, default=None)
    parser.add_argument("--start-y", type=float, default=None)
    parser.add_argument("--start-yaw", type=float, default=None)
    parser.add_argument("--skip-initial-pose", action="store_true")
    parser.add_argument("--print-spawn-args", action="store_true")
    parser.add_argument("--spawn-z", type=float, default=0.01)
    args = parser.parse_args()

    if args.print_spawn_args:
        for item in build_core_scan_spawn_args(args.mission_config or None, args.spawn_z):
            print(item)
        return

    raise SystemExit(run_check(args))


if __name__ == "__main__":
    main()
