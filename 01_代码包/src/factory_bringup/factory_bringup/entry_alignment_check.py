"""Final low-speed alignment from the entrance staging area to push prepare pose."""

from __future__ import annotations

import argparse
import time

try:
    import rclpy
    from gazebo_msgs.srv import GetEntityState
    from geometry_msgs.msg import Twist
    from rclpy.node import Node
except ImportError:
    rclpy = None
    Node = object
    GetEntityState = None
    Twist = None

from factory_bringup.push_prepare_spawn_args import load_mission_config
from factory_mission.geometry import Pose2D
from factory_mission.mission_config import door_geometry_from_config, push_plan_from_config
from factory_mission.terminal_alignment import (
    AlignmentTolerances,
    TerminalAlignmentController,
    TerminalAlignmentResult,
)

try:
    from factory_bringup.entry_clearing_check import yaw_from_quaternion
except ImportError:
    yaw_from_quaternion = None


class EntryAlignmentCheckNode(Node):
    def __init__(self, cmd_topic: str) -> None:
        super().__init__("entry_alignment_check_node")
        self.cmd_pub = self.create_publisher(Twist, cmd_topic, 10)
        self.state_client = self.create_client(GetEntityState, "/get_entity_state")

    def wait_for_state_service(self, timeout_sec: float) -> bool:
        return self.state_client.wait_for_service(timeout_sec=timeout_sec)

    def entity_pose(self, name: str) -> Pose2D:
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

    def publish_command(self, linear_x: float, angular_z: float) -> None:
        cmd = Twist()
        cmd.linear.x = linear_x
        cmd.angular.z = angular_z
        self.cmd_pub.publish(cmd)

    def stop(self) -> None:
        for _ in range(10):
            self.publish_command(0.0, 0.0)
            rclpy.spin_once(self, timeout_sec=0.02)


def run_check(args: argparse.Namespace) -> int:
    if rclpy is None or GetEntityState is None or yaw_from_quaternion is None:
        raise RuntimeError("ROS 2 gazebo_msgs are required. Run this inside the WSL ROS 2 environment.")

    config = load_mission_config(args.mission_config or None)
    geometry = door_geometry_from_config(config)
    target = push_plan_from_config(config).prepare_pose
    tolerances = AlignmentTolerances(
        lateral=args.lateral_tolerance,
        forward=args.forward_tolerance,
        heading=args.heading_tolerance,
    )
    controller = TerminalAlignmentController(
        target=target,
        geometry=geometry,
        tolerances=tolerances,
        max_linear_speed=args.max_linear_speed,
        max_angular_speed=args.max_angular_speed,
    )

    rclpy.init()
    node = EntryAlignmentCheckNode(args.cmd_topic)
    latest_pose: Pose2D | None = None
    samples = 0
    try:
        if not node.wait_for_state_service(args.timeout):
            raise RuntimeError("/get_entity_state service is not available.")
        deadline = time.monotonic() + args.timeout
        while time.monotonic() < deadline:
            latest_pose = node.entity_pose(args.robot_name)
            samples += 1
            command = controller.command_for(latest_pose)
            node.publish_command(command.linear_x, command.angular_z)
            if command.done:
                break
            rclpy.spin_once(node, timeout_sec=args.control_period)
            time.sleep(args.control_period)

        node.stop()
        result = TerminalAlignmentResult(
            target=target,
            end=latest_pose,
            geometry=geometry,
            tolerances=tolerances,
            sample_count=samples,
        )
        print(f"[ALIGN] target=({target.x:.3f},{target.y:.3f},{target.yaw:.3f})")
        if latest_pose is not None:
            print(f"[ALIGN] end=({latest_pose.x:.3f},{latest_pose.y:.3f},{latest_pose.yaw:.3f})")
        else:
            print("[ALIGN] end=MISSING")
        print(result.output_line)
        return 0 if result.ok else 1
    finally:
        node.stop()
        node.destroy_node()
        rclpy.shutdown()


def main() -> None:
    parser = argparse.ArgumentParser(description="Align the robot with the entrance push prepare pose.")
    parser.add_argument("--mission-config", default="")
    parser.add_argument("--timeout", type=float, default=35.0)
    parser.add_argument("--robot-name", default="c15_rescue_robot")
    parser.add_argument("--cmd-topic", default="/cmd_vel")
    parser.add_argument("--control-period", type=float, default=0.05)
    parser.add_argument("--max-linear-speed", type=float, default=0.08)
    parser.add_argument("--max-angular-speed", type=float, default=0.45)
    parser.add_argument("--lateral-tolerance", type=float, default=0.04)
    parser.add_argument("--forward-tolerance", type=float, default=0.04)
    parser.add_argument("--heading-tolerance", type=float, default=0.12)
    raise SystemExit(run_check(parser.parse_args()))


if __name__ == "__main__":
    main()
