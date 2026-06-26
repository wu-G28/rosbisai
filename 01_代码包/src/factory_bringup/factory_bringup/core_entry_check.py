"""Verify that the robot can physically enter the core area after clearing."""

from __future__ import annotations

import argparse
import math
import time
from dataclasses import dataclass

try:
    import rclpy
    from gazebo_msgs.srv import GetEntityState
    from geometry_msgs.msg import Twist
    from rclpy.node import Node
    from std_msgs.msg import String
except ImportError:
    rclpy = None
    Node = object
    GetEntityState = None
    Twist = None
    String = None

try:
    from factory_bringup.push_prepare_spawn_args import load_mission_config
    from factory_mission.geometry import Pose2D
    from factory_mission.mission_config import door_geometry_from_config, push_plan_from_config
except ImportError:
    load_mission_config = None
    Pose2D = None
    door_geometry_from_config = None
    push_plan_from_config = None


@dataclass(frozen=True)
class CoreEntryCheckResult:
    start: object
    end: object
    obstacle_end: object
    geometry: object
    target_forward_offset: float
    min_travel_distance: float
    max_lateral_error: float
    max_heading_error: float

    @property
    def travel_distance(self) -> float:
        return math.hypot(self.end.x - self.start.x, self.end.y - self.start.y)

    @property
    def forward_offset(self) -> float:
        return self.geometry.forward_offset(self.end)

    @property
    def lateral_error(self) -> float:
        return abs(self.geometry.lateral_offset(self.end))

    @property
    def heading_error(self) -> float:
        return abs(normalize_angle(self.end.yaw - self.geometry.yaw))

    @property
    def door_projection_clear(self) -> bool:
        return not self.geometry.obstacle_blocks_door(self.obstacle_end)

    @property
    def entered_core(self) -> bool:
        return self.forward_offset >= self.target_forward_offset

    @property
    def alignment_ok(self) -> bool:
        return self.lateral_error <= self.max_lateral_error and self.heading_error <= self.max_heading_error

    @property
    def ok(self) -> bool:
        return (
            self.door_projection_clear
            and self.entered_core
            and self.alignment_ok
            and self.travel_distance >= self.min_travel_distance
        )

    @property
    def output_line(self) -> str:
        status = "PASS" if self.ok else "FAIL"
        return (
            f"CORE ENTRY {status} forward_offset={self.forward_offset:.3f}m "
            f"travel={self.travel_distance:.3f}m "
            f"end=({self.end.x:.3f},{self.end.y:.3f},{self.end.yaw:.3f})"
        )


def normalize_angle(angle: float) -> float:
    while angle > math.pi:
        angle -= 2.0 * math.pi
    while angle < -math.pi:
        angle += 2.0 * math.pi
    return angle


def clamp(value: float, minimum: float, maximum: float) -> float:
    return max(minimum, min(maximum, value))


def yaw_from_quaternion(orientation: object) -> float:
    x = float(orientation.x)
    y = float(orientation.y)
    z = float(orientation.z)
    w = float(orientation.w)
    siny_cosp = 2.0 * (w * z + x * y)
    cosy_cosp = 1.0 - 2.0 * (y * y + z * z)
    return math.atan2(siny_cosp, cosy_cosp)


class CoreEntryCheckNode(Node):
    def __init__(
        self,
        cmd_topic: str,
        robot_name: str,
        obstacle_name: str,
        entry_speed: float,
        status_topic: str,
    ) -> None:
        super().__init__("core_entry_check_node")
        self.robot_name = robot_name
        self.obstacle_name = obstacle_name
        self.entry_speed = entry_speed
        self.cmd_pub = self.create_publisher(Twist, cmd_topic, 10)
        self.status_pub = self.create_publisher(String, status_topic, 10)
        self.state_client = self.create_client(GetEntityState, "/get_entity_state")

    def wait_for_state_service(self, timeout_sec: float) -> bool:
        return self.state_client.wait_for_service(timeout_sec=timeout_sec)

    def entity_pose(self, name: str) -> object:
        for attempt in range(5):
            request = GetEntityState.Request()
            request.name = name
            request.reference_frame = "world"
            future = self.state_client.call_async(request)
            rclpy.spin_until_future_complete(self, future, timeout_sec=2.0)
            response = future.result()
            if response is not None and response.success:
                position = response.state.pose.position
                yaw = yaw_from_quaternion(response.state.pose.orientation)
                return Pose2D(float(position.x), float(position.y), yaw)
            if attempt < 4:
                rclpy.spin_once(self, timeout_sec=0.05)
                time.sleep(0.10)
        raise RuntimeError(f"Could not read state for {name} after retries.")

    def robot_pose(self) -> object:
        return self.entity_pose(self.robot_name)

    def obstacle_pose(self) -> object:
        pose = self.entity_pose(self.obstacle_name)
        return Pose2D(pose.x, pose.y, 0.0)

    def drive_until_core_entry(
        self,
        geometry: object,
        target_forward_offset: float,
        max_lateral_error: float,
        max_heading_error: float,
        max_angular_correction: float,
        max_duration_sec: float,
        poll_period: float,
    ) -> tuple[object, str, float]:
        deadline = time.monotonic() + max_duration_sec
        started_at = time.monotonic()
        current = self.robot_pose()
        stop_reason = "max_duration"
        while time.monotonic() < deadline:
            current = self.robot_pose()
            lateral_error = geometry.lateral_offset(current)
            heading_error = normalize_angle(geometry.yaw - current.yaw)
            if (
                geometry.forward_offset(current) >= target_forward_offset
                and abs(lateral_error) <= max_lateral_error
                and abs(heading_error) <= max_heading_error
            ):
                stop_reason = "target_forward_offset"
                break
            cmd = Twist()
            cmd.linear.x = self.entry_speed
            correction = -2.0 * lateral_error + 0.45 * heading_error
            cmd.angular.z = clamp(correction, -max_angular_correction, max_angular_correction)
            self.cmd_pub.publish(cmd)
            rclpy.spin_once(self, timeout_sec=poll_period)
            time.sleep(poll_period)
        self.stop()
        return current, stop_reason, time.monotonic() - started_at

    def stop(self) -> None:
        cmd = Twist()
        for _ in range(10):
            self.cmd_pub.publish(cmd)
            rclpy.spin_once(self, timeout_sec=0.02)

    def publish_status(self, status_line: str) -> None:
        msg = String()
        msg.data = status_line
        for _ in range(3):
            self.status_pub.publish(msg)
            rclpy.spin_once(self, timeout_sec=0.02)
            time.sleep(0.02)


def _load_geometry_and_target(config_path: str, target_forward_offset: float) -> tuple[object, float]:
    if load_mission_config is None or door_geometry_from_config is None or push_plan_from_config is None:
        raise RuntimeError("factory_mission configuration helpers are required.")
    config = load_mission_config(config_path or None)
    geometry = door_geometry_from_config(config)
    target = target_forward_offset
    if target <= 0.0:
        target = geometry.forward_offset(push_plan_from_config(config).core_observe_pose)
    return geometry, target


def run_check(args: argparse.Namespace) -> int:
    if rclpy is None or GetEntityState is None:
        raise RuntimeError("ROS 2 gazebo_msgs are required. Run this inside the WSL ROS 2 environment.")

    geometry, target_forward_offset = _load_geometry_and_target(args.mission_config, args.target_forward_offset)

    rclpy.init()
    node = CoreEntryCheckNode(
        args.cmd_topic,
        args.robot_name,
        args.obstacle_name,
        args.entry_speed,
        args.status_topic,
    )
    try:
        if not node.wait_for_state_service(args.timeout):
            raise RuntimeError("/get_entity_state service is not available.")
        start = node.robot_pose()
        initial_obstacle = node.obstacle_pose()
        if geometry.obstacle_blocks_door(initial_obstacle) and not args.allow_blocked_start:
            print(
                "[CORE_ENTRY] door_projection_clear=false "
                f"obstacle=({initial_obstacle.x:.3f},{initial_obstacle.y:.3f})"
            )
            print("CORE ENTRY FAIL obstacle still blocks door projection; run check_entry_clearing first")
            return 1
        end, stop_reason, elapsed = node.drive_until_core_entry(
            geometry=geometry,
            target_forward_offset=target_forward_offset,
            max_lateral_error=args.max_lateral_error,
            max_heading_error=args.max_heading_error,
            max_angular_correction=args.max_angular_correction,
            max_duration_sec=args.entry_duration,
            poll_period=args.entry_poll_period,
        )
        time.sleep(args.settle_time)
        end = node.robot_pose()
        obstacle_end = node.obstacle_pose()
        result = CoreEntryCheckResult(
            start=start,
            end=end,
            obstacle_end=obstacle_end,
            geometry=geometry,
            target_forward_offset=target_forward_offset,
            min_travel_distance=args.min_travel_distance,
            max_lateral_error=args.max_lateral_error,
            max_heading_error=args.max_heading_error,
        )
        print(
            f"[CORE_ENTRY] target_forward_offset={target_forward_offset:.3f}m "
            f"stop_reason={stop_reason} elapsed={elapsed:.2f}s"
        )
        print(
            "[CORE_ENTRY] door_projection_clear="
            f"{str(result.door_projection_clear).lower()} "
            f"lateral_error={result.lateral_error:.3f}m "
            f"heading_error={result.heading_error:.3f}rad"
        )
        print(
            f"[CORE_ENTRY] obstacle_end=({obstacle_end.x:.3f},{obstacle_end.y:.3f}) "
            f"entered_core={str(result.entered_core).lower()}"
        )
        print(result.output_line)
        node.publish_status(result.output_line)
        return 0 if result.ok else 1
    finally:
        node.stop()
        node.destroy_node()
        rclpy.shutdown()


def main() -> None:
    parser = argparse.ArgumentParser(description="Drive through the cleared entrance and verify core entry.")
    parser.add_argument("--timeout", type=float, default=12.0)
    parser.add_argument("--mission-config", default="")
    parser.add_argument("--robot-name", default="c15_rescue_robot")
    parser.add_argument("--obstacle-name", default="entry_obstacle_red_30cm")
    parser.add_argument("--cmd-topic", default="/cmd_vel")
    parser.add_argument("--status-topic", default="/factory_mission/core_entry_status")
    parser.add_argument("--entry-speed", type=float, default=0.08)
    parser.add_argument("--entry-duration", type=float, default=12.0)
    parser.add_argument("--entry-poll-period", type=float, default=0.10)
    parser.add_argument("--settle-time", type=float, default=0.4)
    parser.add_argument("--target-forward-offset", type=float, default=0.0)
    parser.add_argument("--min-travel-distance", type=float, default=0.20)
    parser.add_argument("--max-lateral-error", type=float, default=0.05)
    parser.add_argument("--max-heading-error", type=float, default=0.20)
    parser.add_argument("--max-angular-correction", type=float, default=0.25)
    parser.add_argument("--allow-blocked-start", action="store_true")
    raise SystemExit(run_check(parser.parse_args()))


if __name__ == "__main__":
    main()
