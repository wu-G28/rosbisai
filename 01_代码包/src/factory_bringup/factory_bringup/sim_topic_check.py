"""Small simulation topic health check for staged C15 validation."""

from __future__ import annotations

import argparse
import time
from dataclasses import dataclass
from typing import Callable, Iterable

try:
    import rclpy
    from nav_msgs.msg import Odometry
    from rclpy.node import Node
    from sensor_msgs.msg import Image, LaserScan
    from tf2_msgs.msg import TFMessage
except ImportError:
    rclpy = None
    Node = object
    Image = LaserScan = Odometry = TFMessage = None


@dataclass(frozen=True)
class TopicSpec:
    topic: str
    message_type: str
    msg_class: object


REQUIRED_SIM_TOPICS = (
    TopicSpec("/scan", "sensor_msgs/msg/LaserScan", LaserScan),
    TopicSpec("/odom", "nav_msgs/msg/Odometry", Odometry),
    TopicSpec("/tf", "tf2_msgs/msg/TFMessage", TFMessage),
    TopicSpec("/camera/color/image_raw", "sensor_msgs/msg/Image", Image),
    TopicSpec("/camera/depth/image_raw", "sensor_msgs/msg/Image", Image),
)


def status_line(ok_count: int, total_count: int) -> str:
    return f"SIM TOPICS {ok_count}/{total_count}"


class SimTopicCheckNode(Node):
    def __init__(self, topic_specs: Iterable[TopicSpec]) -> None:
        super().__init__("sim_topic_check_node")
        self._seen = {spec.topic: False for spec in topic_specs}
        self._topic_subscriptions = []
        for spec in topic_specs:
            self._topic_subscriptions.append(
                self.create_subscription(spec.msg_class, spec.topic, self._mark_seen(spec.topic), 10)
            )

    def _mark_seen(self, topic: str) -> Callable[[object], None]:
        def callback(_msg: object) -> None:
            self._seen[topic] = True

        return callback

    @property
    def seen(self) -> dict[str, bool]:
        return dict(self._seen)

    def all_seen(self) -> bool:
        return all(self._seen.values())


def run_check(timeout_sec: float) -> int:
    if rclpy is None:
        raise RuntimeError("ROS 2 Python packages are required. Run this inside the WSL ROS 2 environment.")

    rclpy.init()
    node = SimTopicCheckNode(REQUIRED_SIM_TOPICS)
    deadline = time.monotonic() + timeout_sec
    try:
        while time.monotonic() < deadline and not node.all_seen():
            rclpy.spin_once(node, timeout_sec=0.1)

        seen = node.seen
        ok_count = 0
        for spec in REQUIRED_SIM_TOPICS:
            if seen[spec.topic]:
                ok_count += 1
                print(f"[OK] {spec.topic} ({spec.message_type})")
            else:
                print(f"[MISSING] {spec.topic} ({spec.message_type})")

        print(status_line(ok_count, len(REQUIRED_SIM_TOPICS)))
        return 0 if ok_count == len(REQUIRED_SIM_TOPICS) else 1
    finally:
        node.destroy_node()
        rclpy.shutdown()


def main() -> None:
    parser = argparse.ArgumentParser(description="Check that sim-only Gazebo publishes the required C15 topics.")
    parser.add_argument("--timeout", type=float, default=8.0, help="Seconds to wait for each required topic set.")
    args = parser.parse_args()
    raise SystemExit(run_check(args.timeout))


if __name__ == "__main__":
    main()
