"""Verify physics-only entrance obstacle clearing in Gazebo."""

from __future__ import annotations

import argparse
import math
import time
from dataclasses import dataclass
from typing import Tuple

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
    from factory_mission.geometry import DoorGeometry, Pose2D
except ImportError:
    DoorGeometry = None
    Pose2D = None


@dataclass(frozen=True)
class ClearingCheckResult:
    start: object
    end: object
    geometry: object
    min_displacement: float
    robot_start: object | None = None
    max_lateral_error: float = 0.06
    max_heading_error: float = 0.20

    @property
    def displacement_along_normal(self) -> float:
        nx, ny = self.geometry.normal
        return (self.end.x - self.start.x) * nx + (self.end.y - self.start.y) * ny

    @property
    def started_blocking(self) -> bool:
        return self.geometry.obstacle_blocks_door(self.start)

    @property
    def cleared_door_projection(self) -> bool:
        return not self.geometry.obstacle_blocks_door(self.end)

    @property
    def robot_lateral_error(self) -> float:
        if self.robot_start is None:
            return float("inf")
        return abs(self.geometry.lateral_offset(self.robot_start))

    @property
    def robot_heading_error(self) -> float:
        if self.robot_start is None:
            return float("inf")
        return abs(normalize_angle(self.robot_start.yaw - self.geometry.yaw))

    @property
    def robot_alignment_ok(self) -> bool:
        return self.robot_lateral_error <= self.max_lateral_error and self.robot_heading_error <= self.max_heading_error

    @property
    def ok(self) -> bool:
        return (
            self.robot_alignment_ok
            and self.started_blocking
            and clearing_stop_condition(self.start, self.end, self.geometry, self.min_displacement)
        )

    @property
    def output_line(self) -> str:
        status = "PASS" if self.ok else "FAIL"
        return (
            f"CLEARING {status} displacement={self.displacement_along_normal:.3f}m "
            f"start=({self.start.x:.3f},{self.start.y:.3f}) end=({self.end.x:.3f},{self.end.y:.3f})"
        )


def make_door_geometry(
    entrance_center: Tuple[float, float],
    entrance_normal: Tuple[float, float],
    door_width: float,
    obstacle_size: float,
    robot_width: float,
    required_clear_width: float,
) -> object:
    if DoorGeometry is None or Pose2D is None:
        raise RuntimeError("factory_mission geometry helpers are required.")
    return DoorGeometry(
        center=Pose2D(entrance_center[0], entrance_center[1], 0.0),
        normal=entrance_normal,
        door_width=door_width,
        obstacle_size=obstacle_size,
        robot_width=robot_width,
        required_clear_width=required_clear_width,
    )


def displacement_along_normal(start: object, end: object, geometry: object) -> float:
    nx, ny = geometry.normal
    return (end.x - start.x) * nx + (end.y - start.y) * ny


def clearing_stop_condition(start: object, current: object, geometry: object, min_displacement: float) -> bool:
    return (
        not geometry.obstacle_blocks_door(current)
        and displacement_along_normal(start, current, geometry) >= min_displacement
    )


def normalize_angle(angle: float) -> float:
    while angle > math.pi:
        angle -= 2.0 * math.pi
    while angle < -math.pi:
        angle += 2.0 * math.pi
    return angle


def yaw_from_quaternion(orientation: object) -> float:
    x = float(orientation.x)
    y = float(orientation.y)
    z = float(orientation.z)
    w = float(orientation.w)
    siny_cosp = 2.0 * (w * z + x * y)
    cosy_cosp = 1.0 - 2.0 * (y * y + z * z)
    return math.atan2(siny_cosp, cosy_cosp)


class EntryClearingCheckNode(Node):
    def __init__(self, cmd_topic: str, obstacle_name: str, push_speed: float, status_topic: str) -> None:
        super().__init__("entry_clearing_check_node")
        self.obstacle_name = obstacle_name
        self.push_speed = push_speed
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

    def obstacle_pose(self) -> object:
        pose = self.entity_pose(self.obstacle_name)
        return Pose2D(pose.x, pose.y, 0.0)

    def push_until_cleared(
        self,
        start_pose: object,
        geometry: object,
        min_displacement: float,
        max_duration_sec: float,
        poll_period: float,
    ) -> tuple[object, str, float]:
        deadline = time.monotonic() + max_duration_sec
        started_at = time.monotonic()
        current = start_pose
        stop_reason = "max_duration"
        while time.monotonic() < deadline:
            current = self.obstacle_pose()
            if clearing_stop_condition(start_pose, current, geometry, min_displacement):
                stop_reason = "door_projection_clear"
                break
            cmd = Twist()
            cmd.linear.x = self.push_speed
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


def run_check(args: argparse.Namespace) -> int:
    if rclpy is None or GetEntityState is None:
        raise RuntimeError("ROS 2 gazebo_msgs are required. Run this inside the WSL ROS 2 environment.")

    geometry = make_door_geometry(
        entrance_center=(args.entrance_x, args.entrance_y),
        entrance_normal=(args.normal_x, args.normal_y),
        door_width=args.door_width,
        obstacle_size=args.obstacle_size,
        robot_width=args.robot_width,
        required_clear_width=args.required_clear_width,
    )

    rclpy.init()
    node = EntryClearingCheckNode(args.cmd_topic, args.obstacle_name, args.push_speed, args.status_topic)
    try:
        if not node.wait_for_state_service(args.timeout):
            raise RuntimeError("/get_entity_state service is not available.")
        robot_start = node.entity_pose(args.robot_name)
        start = node.obstacle_pose()
        end, stop_reason, push_elapsed = node.push_until_cleared(
            start_pose=start,
            geometry=geometry,
            min_displacement=args.min_displacement,
            max_duration_sec=args.push_duration,
            poll_period=args.push_poll_period,
        )
        time.sleep(args.settle_time)
        end = node.obstacle_pose()
        if stop_reason == "max_duration" and clearing_stop_condition(start, end, geometry, args.min_displacement):
            stop_reason = "door_projection_clear_after_settle"
        result = ClearingCheckResult(
            start=start,
            end=end,
            geometry=geometry,
            min_displacement=args.min_displacement,
            robot_start=robot_start,
            max_lateral_error=args.max_lateral_error,
            max_heading_error=args.max_heading_error,
        )
        print(
            "[CLEARING] push_alignment="
            f"{str(result.robot_alignment_ok).lower()} "
            f"lateral_error={result.robot_lateral_error:.3f}m "
            f"heading_error={result.robot_heading_error:.3f}rad"
        )
        print(f"[CLEARING] started_blocking={str(result.started_blocking).lower()}")
        print(f"[CLEARING] cleared_door_projection={str(result.cleared_door_projection).lower()}")
        print(f"[CLEARING] stop_reason={stop_reason} elapsed={push_elapsed:.2f}s")
        print(result.output_line)
        node.publish_status(result.output_line)
        return 0 if result.ok else 1
    finally:
        node.stop()
        node.destroy_node()
        rclpy.shutdown()


def main() -> None:
    parser = argparse.ArgumentParser(description="Push the red entrance obstacle using /cmd_vel and verify displacement.")
    parser.add_argument("--timeout", type=float, default=12.0)
    parser.add_argument("--obstacle-name", default="entry_obstacle_red_30cm")
    parser.add_argument("--robot-name", default="c15_rescue_robot")
    parser.add_argument("--cmd-topic", default="/cmd_vel")
    parser.add_argument("--status-topic", default="/factory_mission/clearing_status")
    parser.add_argument("--push-speed", type=float, default=0.12)
    parser.add_argument("--push-duration", type=float, default=5.0, help="Maximum push duration in seconds.")
    parser.add_argument("--push-poll-period", type=float, default=0.10)
    parser.add_argument("--settle-time", type=float, default=0.5)
    parser.add_argument("--min-displacement", type=float, default=0.35)
    parser.add_argument("--entrance-x", type=float, default=0.15)
    parser.add_argument("--entrance-y", type=float, default=0.40)
    parser.add_argument("--normal-x", type=float, default=0.0)
    parser.add_argument("--normal-y", type=float, default=-1.0)
    parser.add_argument("--door-width", type=float, default=0.50)
    parser.add_argument("--obstacle-size", type=float, default=0.30)
    parser.add_argument("--robot-width", type=float, default=0.38)
    parser.add_argument("--required-clear-width", type=float, default=0.42)
    parser.add_argument("--max-lateral-error", type=float, default=0.06)
    parser.add_argument("--max-heading-error", type=float, default=0.20)
    raise SystemExit(run_check(parser.parse_args()))


if __name__ == "__main__":
    main()
