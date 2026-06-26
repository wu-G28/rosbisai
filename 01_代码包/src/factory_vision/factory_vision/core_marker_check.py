"""Check that the core TAG11-TAG14 RViz MarkerArray is live."""

from __future__ import annotations

import argparse
import time

try:
    import rclpy
    from rclpy.node import Node
    from std_msgs.msg import String
    from visualization_msgs.msg import MarkerArray
except ImportError:
    rclpy = None
    Node = object
    String = None
    MarkerArray = None

from .core_targets import CoreMarkerCheckResult


DEFAULT_STATUS_TOPIC = "/factory_vision/core_targets"
DEFAULT_MARKER_TOPIC = "/factory_vision/core_target_markers"


class CoreMarkerCheckNode(Node):
    def __init__(self, status_topic: str, marker_topic: str, expected_targets: int) -> None:
        super().__init__("core_marker_check_node")
        self.expected_targets = expected_targets
        self.status_line = ""
        self.marker_count = 0
        self._status_sub = self.create_subscription(String, status_topic, self._on_status, 10)
        self._marker_sub = self.create_subscription(MarkerArray, marker_topic, self._on_markers, 10)

    def _on_status(self, msg: String) -> None:
        self.status_line = msg.data.strip()

    def _on_markers(self, msg: MarkerArray) -> None:
        self.marker_count = len(msg.markers)

    def result(self) -> CoreMarkerCheckResult:
        return CoreMarkerCheckResult(
            status_line=self.status_line,
            marker_count=self.marker_count,
            expected_targets=self.expected_targets,
        )


def run_check(timeout_sec: float, expected_targets: int, status_topic: str, marker_topic: str) -> int:
    if rclpy is None:
        raise RuntimeError("ROS 2 Python packages are required. Run this inside the WSL ROS 2 environment.")

    rclpy.init()
    node = CoreMarkerCheckNode(status_topic, marker_topic, expected_targets)
    deadline = time.monotonic() + timeout_sec
    try:
        result = node.result()
        while time.monotonic() < deadline and not result.ok:
            rclpy.spin_once(node, timeout_sec=0.1)
            result = node.result()

        print(f"[STATUS] {result.status_line or 'MISSING'}")
        print(result.output_line)
        return 0 if result.ok else 1
    finally:
        node.destroy_node()
        rclpy.shutdown()


def main() -> None:
    parser = argparse.ArgumentParser(description="Check that TAG11-TAG14 core markers are being published.")
    parser.add_argument("--timeout", type=float, default=8.0)
    parser.add_argument("--expected-targets", type=int, default=4)
    parser.add_argument("--status-topic", default=DEFAULT_STATUS_TOPIC)
    parser.add_argument("--marker-topic", default=DEFAULT_MARKER_TOPIC)
    args = parser.parse_args()
    raise SystemExit(run_check(args.timeout, args.expected_targets, args.status_topic, args.marker_topic))


if __name__ == "__main__":
    main()
