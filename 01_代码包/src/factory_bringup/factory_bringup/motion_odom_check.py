"""Drive the robot briefly and verify that odometry changes."""

from __future__ import annotations

import argparse
import math
import time
from dataclasses import dataclass

try:
    import rclpy
    from geometry_msgs.msg import Twist
    from nav_msgs.msg import Odometry
    from rclpy.node import Node
except ImportError:
    rclpy = None
    Node = object
    Twist = None
    Odometry = None


@dataclass(frozen=True)
class OdomPoint:
    x: float
    y: float


@dataclass(frozen=True)
class MotionCheckResult:
    start: OdomPoint | None
    end: OdomPoint | None
    sample_count: int
    min_distance: float

    @property
    def distance(self) -> float:
        if self.start is None or self.end is None:
            return 0.0
        return planar_distance(self.start, self.end)

    @property
    def ok(self) -> bool:
        return self.sample_count >= 2 and self.distance >= self.min_distance

    @property
    def output_line(self) -> str:
        status = "PASS" if self.ok else "FAIL"
        return f"MOTION ODOM {status} distance={self.distance:.3f}m samples={self.sample_count}"


def planar_distance(start: OdomPoint, end: OdomPoint) -> float:
    return math.hypot(end.x - start.x, end.y - start.y)


class MotionOdomCheckNode(Node):
    def __init__(
        self,
        cmd_topic: str,
        odom_topic: str,
        linear_speed: float,
        drive_duration: float,
        min_distance: float,
    ) -> None:
        super().__init__("motion_odom_check_node")
        self.cmd_topic = cmd_topic
        self.odom_topic = odom_topic
        self.linear_speed = linear_speed
        self.drive_duration = drive_duration
        self.min_distance = min_distance
        self._start_wall = time.monotonic()
        self._start_odom: OdomPoint | None = None
        self._latest_odom: OdomPoint | None = None
        self._sample_count = 0
        self.cmd_pub = self.create_publisher(Twist, cmd_topic, 10)
        self.odom_sub = self.create_subscription(Odometry, odom_topic, self._on_odom, 10)
        self.timer = self.create_timer(0.05, self._tick)

    def _on_odom(self, msg: Odometry) -> None:
        point = OdomPoint(
            x=float(msg.pose.pose.position.x),
            y=float(msg.pose.pose.position.y),
        )
        if self._start_odom is None:
            self._start_odom = point
        self._latest_odom = point
        self._sample_count += 1

    def _tick(self) -> None:
        elapsed = time.monotonic() - self._start_wall
        cmd = Twist()
        if elapsed < self.drive_duration:
            cmd.linear.x = self.linear_speed
        self.cmd_pub.publish(cmd)

    def stop(self) -> None:
        cmd = Twist()
        for _ in range(5):
            self.cmd_pub.publish(cmd)

    def result(self) -> MotionCheckResult:
        return MotionCheckResult(
            start=self._start_odom,
            end=self._latest_odom,
            sample_count=self._sample_count,
            min_distance=self.min_distance,
        )


def run_check(
    timeout_sec: float,
    drive_duration: float,
    linear_speed: float,
    min_distance: float,
    cmd_topic: str,
    odom_topic: str,
) -> int:
    if rclpy is None:
        raise RuntimeError("ROS 2 Python packages are required. Run this inside the WSL ROS 2 environment.")
    if timeout_sec <= drive_duration:
        raise ValueError("timeout must be greater than drive duration.")

    rclpy.init()
    node = MotionOdomCheckNode(cmd_topic, odom_topic, linear_speed, drive_duration, min_distance)
    deadline = time.monotonic() + timeout_sec
    try:
        result = node.result()
        while time.monotonic() < deadline:
            rclpy.spin_once(node, timeout_sec=0.1)
            result = node.result()
            if time.monotonic() - node._start_wall > drive_duration + 0.5 and result.ok:
                break

        node.stop()
        result = node.result()
        if result.start is not None:
            print(f"[MOTION] start=({result.start.x:.3f},{result.start.y:.3f})")
        else:
            print("[MOTION] start=MISSING")
        if result.end is not None:
            print(f"[MOTION] end=({result.end.x:.3f},{result.end.y:.3f})")
        else:
            print("[MOTION] end=MISSING")
        print(result.output_line)
        return 0 if result.ok else 1
    finally:
        node.destroy_node()
        rclpy.shutdown()


def main() -> None:
    parser = argparse.ArgumentParser(description="Publish /cmd_vel briefly and verify /odom displacement.")
    parser.add_argument("--timeout", type=float, default=12.0)
    parser.add_argument("--drive-duration", type=float, default=3.0)
    parser.add_argument("--linear-speed", type=float, default=0.10)
    parser.add_argument("--min-distance", type=float, default=0.05)
    parser.add_argument("--cmd-topic", default="/cmd_vel")
    parser.add_argument("--odom-topic", default="/odom")
    args = parser.parse_args()
    raise SystemExit(
        run_check(
            timeout_sec=args.timeout,
            drive_duration=args.drive_duration,
            linear_speed=args.linear_speed,
            min_distance=args.min_distance,
            cmd_topic=args.cmd_topic,
            odom_topic=args.odom_topic,
        )
    )


if __name__ == "__main__":
    main()
