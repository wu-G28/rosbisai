"""Send a Nav2 goal from the start area to the entrance staging pose."""

from __future__ import annotations

import argparse
import math
import time
from dataclasses import dataclass
from pathlib import Path
from typing import Iterable

try:
    import yaml
except ImportError:
    yaml = None

try:
    from factory_mission.route_planner import build_primary_patrol_route
except ImportError:
    build_primary_patrol_route = None

try:
    import rclpy
    from geometry_msgs.msg import PoseWithCovarianceStamped, Quaternion
    from nav2_msgs.action import NavigateToPose
    from nav_msgs.msg import Odometry
    from rclpy.action import ActionClient
    from rclpy.node import Node
    from rclpy.time import Time
    from tf2_ros import Buffer, TransformListener
except ImportError:
    rclpy = None
    Node = object
    ActionClient = None
    NavigateToPose = None
    Odometry = None
    PoseWithCovarianceStamped = None
    Quaternion = None
    Time = None
    Buffer = None
    TransformListener = None


STATUS_TIMEOUT = -1
STATUS_REJECTED = -2
STATUS_UNKNOWN = 0
STATUS_SUCCEEDED = 4
STATUS_CANCELED = 5
STATUS_ABORTED = 6
STATUS_POSITION_REACHED = 7


STATUS_NAMES = {
    STATUS_TIMEOUT: "TIMEOUT",
    STATUS_REJECTED: "REJECTED",
    STATUS_UNKNOWN: "UNKNOWN",
    1: "ACCEPTED",
    2: "EXECUTING",
    3: "CANCELING",
    STATUS_SUCCEEDED: "SUCCEEDED",
    STATUS_CANCELED: "CANCELED",
    STATUS_ABORTED: "ABORTED",
    STATUS_POSITION_REACHED: "POSITION_REACHED",
}

RETRYABLE_NAV_STATUSES = {STATUS_TIMEOUT, STATUS_REJECTED, STATUS_ABORTED}


@dataclass(frozen=True)
class NavPose2D:
    x: float
    y: float
    yaw: float = 0.0


@dataclass(frozen=True)
class OdomPoint:
    x: float
    y: float


@dataclass(frozen=True)
class NavEntryCheckResult:
    configured_start: NavPose2D
    goal: NavPose2D
    first_odom: OdomPoint | None
    end_odom: OdomPoint | None
    sample_count: int
    goal_tolerance: float
    action_status: int
    start_tolerance: float = 0.30
    route_expected: int = 1
    route_reached: int = 1

    @property
    def distance_from_start(self) -> float:
        if self.first_odom is None:
            return float("inf")
        return planar_distance(self.first_odom, OdomPoint(self.configured_start.x, self.configured_start.y))

    @property
    def distance_to_goal(self) -> float:
        if self.end_odom is None:
            return float("inf")
        return planar_distance(self.end_odom, OdomPoint(self.goal.x, self.goal.y))

    @property
    def ok(self) -> bool:
        return (
            self.action_status in {STATUS_SUCCEEDED, STATUS_POSITION_REACHED}
            and self.route_reached == self.route_expected
            and self.sample_count >= 2
            and self.distance_from_start <= self.start_tolerance
            and self.distance_to_goal <= self.goal_tolerance
        )

    @property
    def output_line(self) -> str:
        status = "PASS" if self.ok else "FAIL"
        return (
            f"NAV ENTRY {status} distance_to_goal={self.distance_to_goal:.3f}m "
            f"action={status_name(self.action_status)} samples={self.sample_count}"
        )


def planar_distance(start: OdomPoint, end: OdomPoint) -> float:
    return math.hypot(end.x - start.x, end.y - start.y)


def quaternion_from_yaw(yaw: float) -> tuple[float, float, float, float]:
    half = yaw / 2.0
    return 0.0, 0.0, math.sin(half), math.cos(half)


def status_name(status: int) -> str:
    return STATUS_NAMES.get(status, f"STATUS_{status}")


def _pose_from_values(values: Iterable[float]) -> NavPose2D:
    items = [float(value) for value in values]
    if len(items) != 3:
        raise ValueError("Navigation pose entries must contain [x, y, yaw].")
    return NavPose2D(items[0], items[1], items[2])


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


def _load_mission_data(config_path: str | Path | None = None) -> dict:
    if yaml is None:
        raise RuntimeError("PyYAML is required to load navigation goals.")
    path = Path(config_path) if config_path else _default_mission_config()
    return yaml.safe_load(path.read_text(encoding="utf-8"))


def load_navigation_goals(config_path: str | Path | None = None) -> tuple[NavPose2D, NavPose2D]:
    data = _load_mission_data(config_path)
    goals = data["navigation_goals"]
    return _pose_from_values(goals["start"]), _pose_from_values(goals["entrance_search_hint"])


def load_primary_patrol_goals(config_path: str | Path | None = None) -> tuple[NavPose2D, ...]:
    data = _load_mission_data(config_path)
    navigation = data["navigation_goals"]
    route_config = navigation.get("primary_patrol_route")
    if route_config is not None:
        if build_primary_patrol_route is None:
            raise RuntimeError("factory_mission route planner is required to build the primary patrol route.")
        return tuple(NavPose2D(pose.x, pose.y, pose.yaw) for pose in build_primary_patrol_route(route_config))
    goals = navigation.get("primary_patrol_goals", [])
    return tuple(_pose_from_values(goal) for goal in goals)


def load_entrance_approach_goals(config_path: str | Path | None = None) -> tuple[NavPose2D, ...]:
    data = _load_mission_data(config_path)
    goals = data["navigation_goals"].get("entrance_approach_goals", [])
    return tuple(_pose_from_values(goal) for goal in goals)


class NavEntryCheckNode(Node):
    def __init__(self, odom_topic: str, action_name: str, initial_pose_topic: str) -> None:
        super().__init__("nav_entry_check_node")
        self._first_odom: OdomPoint | None = None
        self._latest_odom: OdomPoint | None = None
        self._sample_count = 0
        self.odom_sub = self.create_subscription(Odometry, odom_topic, self._on_odom, 10)
        self.initial_pose_pub = self.create_publisher(PoseWithCovarianceStamped, initial_pose_topic, 10)
        self.nav_client = ActionClient(self, NavigateToPose, action_name)
        self.tf_buffer = Buffer() if Buffer is not None else None
        self.tf_listener = TransformListener(self.tf_buffer, self) if self.tf_buffer is not None else None

    def _on_odom(self, msg: Odometry) -> None:
        point = OdomPoint(float(msg.pose.pose.position.x), float(msg.pose.pose.position.y))
        if self._first_odom is None:
            self._first_odom = point
        self._latest_odom = point
        self._sample_count += 1

    @property
    def first_odom(self) -> OdomPoint | None:
        return self._first_odom

    @property
    def latest_odom(self) -> OdomPoint | None:
        return self._latest_odom

    @property
    def sample_count(self) -> int:
        return self._sample_count

    def wait_for_odom(self, timeout_sec: float) -> bool:
        deadline = time.monotonic() + timeout_sec
        while time.monotonic() < deadline and self._sample_count < 1:
            rclpy.spin_once(self, timeout_sec=0.1)
        return self._sample_count >= 1

    def wait_for_initial_pose_subscriber(self, timeout_sec: float) -> bool:
        deadline = time.monotonic() + timeout_sec
        while time.monotonic() < deadline:
            if self.initial_pose_pub.get_subscription_count() > 0:
                return True
            rclpy.spin_once(self, timeout_sec=0.1)
        return self.initial_pose_pub.get_subscription_count() > 0

    def publish_initial_pose(self, pose: NavPose2D, repeat_count: int) -> None:
        for _ in range(repeat_count):
            msg = PoseWithCovarianceStamped()
            msg.header.frame_id = "map"
            msg.pose.pose.position.x = pose.x
            msg.pose.pose.position.y = pose.y
            qx, qy, qz, qw = quaternion_from_yaw(pose.yaw)
            msg.pose.pose.orientation = Quaternion(x=qx, y=qy, z=qz, w=qw)
            msg.pose.covariance[0] = 0.05 * 0.05
            msg.pose.covariance[7] = 0.05 * 0.05
            msg.pose.covariance[35] = 0.10 * 0.10
            self.initial_pose_pub.publish(msg)
            rclpy.spin_once(self, timeout_sec=0.05)
            time.sleep(0.05)

    def wait_for_map_to_odom(self, timeout_sec: float) -> bool:
        if self.tf_buffer is None or Time is None:
            return False
        deadline = time.monotonic() + timeout_sec
        while time.monotonic() < deadline:
            rclpy.spin_once(self, timeout_sec=0.1)
            if self.tf_buffer.can_transform("map", "odom", Time()):
                return True
        return self.tf_buffer.can_transform("map", "odom", Time())

    def navigate_to(self, goal: NavPose2D, timeout_sec: float, goal_tolerance: float) -> int:
        if not self.nav_client.wait_for_server(timeout_sec=timeout_sec):
            return STATUS_TIMEOUT

        goal_msg = NavigateToPose.Goal()
        goal_msg.pose.header.frame_id = "map"
        goal_msg.pose.pose.position.x = goal.x
        goal_msg.pose.pose.position.y = goal.y
        qx, qy, qz, qw = quaternion_from_yaw(goal.yaw)
        goal_msg.pose.pose.orientation = Quaternion(x=qx, y=qy, z=qz, w=qw)

        send_goal_future = self.nav_client.send_goal_async(goal_msg)
        rclpy.spin_until_future_complete(self, send_goal_future, timeout_sec=timeout_sec)
        goal_handle = send_goal_future.result()
        if goal_handle is None:
            return STATUS_TIMEOUT
        if not goal_handle.accepted:
            return STATUS_REJECTED

        result_future = goal_handle.get_result_async()
        deadline = time.monotonic() + timeout_sec
        while time.monotonic() < deadline and not result_future.done():
            rclpy.spin_once(self, timeout_sec=0.1)
            if self._latest_odom is not None:
                distance = planar_distance(self._latest_odom, OdomPoint(goal.x, goal.y))
                if distance <= goal_tolerance:
                    cancel_future = goal_handle.cancel_goal_async()
                    rclpy.spin_until_future_complete(self, cancel_future, timeout_sec=2.0)
                    return STATUS_POSITION_REACHED

        if not result_future.done():
            cancel_future = goal_handle.cancel_goal_async()
            rclpy.spin_until_future_complete(self, cancel_future, timeout_sec=2.0)
            return STATUS_TIMEOUT

        result = result_future.result()
        return STATUS_UNKNOWN if result is None else int(result.status)


def _override_pose(base: NavPose2D, x: float | None, y: float | None, yaw: float | None) -> NavPose2D:
    return NavPose2D(
        x=base.x if x is None else x,
        y=base.y if y is None else y,
        yaw=base.yaw if yaw is None else yaw,
    )


def run_check(args: argparse.Namespace) -> int:
    if rclpy is None or NavigateToPose is None:
        raise RuntimeError("ROS 2 Nav2 Python packages are required. Run this inside the WSL ROS 2 environment.")

    configured_start, configured_goal = load_navigation_goals(args.mission_config or None)
    patrol_goals = () if args.direct else load_primary_patrol_goals(args.mission_config or None)
    approach_goals = () if args.direct else load_entrance_approach_goals(args.mission_config or None)
    start = _override_pose(configured_start, args.start_x, args.start_y, args.start_yaw)
    goal = _override_pose(configured_goal, args.goal_x, args.goal_y, args.goal_yaw)
    route = [*patrol_goals, *approach_goals, goal]

    rclpy.init()
    node = NavEntryCheckNode(args.odom_topic, args.action_name, args.initial_pose_topic)
    try:
        if not node.wait_for_odom(args.odom_timeout):
            print("[NAV] odom_ready=false")
            print("NAV ENTRY FAIL distance_to_goal=inf action=TIMEOUT samples=0")
            return 1
        localization_ready = False
        if args.localization_timeout > 0.0:
            localization_ready = node.wait_for_map_to_odom(args.localization_precheck_timeout)

        if not localization_ready:
            if not node.wait_for_initial_pose_subscriber(args.initial_pose_subscriber_timeout):
                print("[NAV] initial_pose_subscriber=false")
                print(f"NAV ENTRY FAIL distance_to_goal=inf action=TIMEOUT samples={node.sample_count}")
                return 1
            node.publish_initial_pose(start, args.initial_pose_repeat)
            time.sleep(args.initial_pose_settle)
            if args.localization_timeout > 0.0:
                localization_ready = node.wait_for_map_to_odom(args.localization_timeout)

        if args.localization_timeout > 0.0 and not localization_ready:
            print("[NAV] localization_ready=false")
            print(f"NAV ENTRY FAIL distance_to_goal=inf action=TIMEOUT samples={node.sample_count}")
            return 1
        action_status = STATUS_UNKNOWN
        route_reached = 0
        segment_timeout = args.segment_timeout if args.segment_timeout > 0 else args.timeout
        for index, waypoint in enumerate(route, start=1):
            print(
                f"[NAV] waypoint {index}/{len(route)}=({waypoint.x:.3f},{waypoint.y:.3f},{waypoint.yaw:.3f})"
            )
            tolerance = args.patrol_goal_tolerance if index <= len(patrol_goals) else args.goal_tolerance
            for attempt in range(args.goal_retry_count + 1):
                action_status = node.navigate_to(waypoint, segment_timeout, tolerance)
                if action_status not in RETRYABLE_NAV_STATUSES:
                    break
                if attempt < args.goal_retry_count:
                    print(
                        f"[NAV] waypoint {index} {status_name(action_status).lower()}; "
                        "retrying after Nav2 settles"
                    )
                    time.sleep(args.goal_retry_delay)
            if action_status not in {STATUS_SUCCEEDED, STATUS_POSITION_REACHED}:
                break
            route_reached += 1
            if index < len(route) and args.waypoint_settle > 0:
                time.sleep(args.waypoint_settle)
        for _ in range(10):
            rclpy.spin_once(node, timeout_sec=0.05)

        result = NavEntryCheckResult(
            configured_start=start,
            goal=goal,
            first_odom=node.first_odom,
            end_odom=node.latest_odom,
            sample_count=node.sample_count,
            goal_tolerance=args.goal_tolerance,
            action_status=action_status,
            start_tolerance=args.start_tolerance,
            route_expected=len(route),
            route_reached=route_reached,
        )

        print(f"[NAV] start=({start.x:.3f},{start.y:.3f},{start.yaw:.3f})")
        print(f"[NAV] goal=({goal.x:.3f},{goal.y:.3f},{goal.yaw:.3f})")
        print(f"[NAV] primary_route={min(route_reached, len(patrol_goals))}/{len(patrol_goals)}")
        approach_reached = max(0, min(route_reached - len(patrol_goals), len(approach_goals)))
        print(f"[NAV] entrance_approach={approach_reached}/{len(approach_goals)}")
        print(f"[NAV] route_reached={route_reached}/{len(route)}")
        if result.first_odom is not None:
            print(f"[NAV] first_odom=({result.first_odom.x:.3f},{result.first_odom.y:.3f})")
        else:
            print("[NAV] first_odom=MISSING")
        print(f"[NAV] start_error={result.distance_from_start:.3f}m tolerance={result.start_tolerance:.3f}m")
        if result.end_odom is not None:
            print(f"[NAV] end_odom=({result.end_odom.x:.3f},{result.end_odom.y:.3f})")
        else:
            print("[NAV] end_odom=MISSING")
        print(result.output_line)
        return 0 if result.ok else 1
    finally:
        node.destroy_node()
        rclpy.shutdown()


def main() -> None:
    parser = argparse.ArgumentParser(description="Send Nav2 to the entrance staging pose and verify odometry arrival.")
    parser.add_argument("--mission-config", default="")
    parser.add_argument("--timeout", type=float, default=90.0)
    parser.add_argument("--segment-timeout", type=float, default=45.0)
    parser.add_argument("--goal-retry-count", type=int, default=2)
    parser.add_argument("--goal-retry-delay", type=float, default=2.0)
    parser.add_argument("--waypoint-settle", type=float, default=1.0)
    parser.add_argument("--odom-timeout", type=float, default=12.0)
    parser.add_argument("--patrol-goal-tolerance", type=float, default=0.22)
    parser.add_argument("--goal-tolerance", type=float, default=0.30)
    parser.add_argument("--start-tolerance", type=float, default=0.30)
    parser.add_argument("--initial-pose-repeat", type=int, default=20)
    parser.add_argument("--initial-pose-settle", type=float, default=1.0)
    parser.add_argument("--initial-pose-subscriber-timeout", type=float, default=5.0)
    parser.add_argument("--localization-precheck-timeout", type=float, default=1.0)
    parser.add_argument("--localization-timeout", type=float, default=8.0)
    parser.add_argument("--odom-topic", default="/odom")
    parser.add_argument("--action-name", default="navigate_to_pose")
    parser.add_argument("--initial-pose-topic", default="/initialpose")
    parser.add_argument("--start-x", type=float, default=None)
    parser.add_argument("--start-y", type=float, default=None)
    parser.add_argument("--start-yaw", type=float, default=None)
    parser.add_argument("--goal-x", type=float, default=None)
    parser.add_argument("--goal-y", type=float, default=None)
    parser.add_argument("--goal-yaw", type=float, default=None)
    parser.add_argument("--direct", action="store_true", help="Skip H1-H5 patrol waypoints and drive directly to the entrance.")
    raise SystemExit(run_check(parser.parse_args()))


if __name__ == "__main__":
    main()
