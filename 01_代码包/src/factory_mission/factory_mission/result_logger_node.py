"""Final result logger for the one-shot competition demo."""

from __future__ import annotations

try:
    import rclpy
    from rclpy.executors import ExternalShutdownException
    from rclpy.node import Node
    from std_msgs.msg import String
    from visualization_msgs.msg import MarkerArray
except ImportError:
    rclpy = None
    ExternalShutdownException = Exception
    Node = object
    String = None
    MarkerArray = None

from .state_machine import (
    CLEARING_STATUS_TOPIC,
    CORE_ENTRY_STATUS_TOPIC,
    CORE_TARGETS_STATUS_TOPIC,
    PRIMARY_STATUS_TOPIC,
)


def count_from_status(status_line: str, prefix: str, expected_count: int) -> str:
    normalized = status_line.strip()
    if normalized.startswith(prefix):
        return normalized.removeprefix(prefix).strip()
    return f"0/{expected_count}"


class ResultLoggerNode(Node):
    def __init__(self) -> None:
        super().__init__("result_logger_node")
        self.primary_status = ""
        self.clearing_status = ""
        self.core_entry_status = ""
        self.core_targets_status = ""
        self.core_marker_count = 0
        self.primary_sub = self.create_subscription(String, PRIMARY_STATUS_TOPIC, self._on_primary_status, 10)
        self.clearing_sub = self.create_subscription(String, CLEARING_STATUS_TOPIC, self._on_clearing_status, 10)
        self.core_entry_sub = self.create_subscription(String, CORE_ENTRY_STATUS_TOPIC, self._on_core_entry_status, 10)
        self.core_targets_sub = self.create_subscription(String, CORE_TARGETS_STATUS_TOPIC, self._on_core_targets_status, 10)
        self.marker_sub = self.create_subscription(
            MarkerArray,
            "/factory_vision/core_target_markers",
            self._on_core_markers,
            10,
        )
        self.timer = self.create_timer(5.0, self._print_result)

    def _on_primary_status(self, msg: String) -> None:
        self.primary_status = msg.data.strip()

    def _on_clearing_status(self, msg: String) -> None:
        self.clearing_status = msg.data.strip()

    def _on_core_entry_status(self, msg: String) -> None:
        self.core_entry_status = msg.data.strip()

    def _on_core_targets_status(self, msg: String) -> None:
        self.core_targets_status = msg.data.strip()

    def _on_core_markers(self, msg: MarkerArray) -> None:
        self.core_marker_count = len(msg.markers)

    def _print_result(self) -> None:
        primary_count = count_from_status(self.primary_status, "PRIMARY", 5)
        core_count = count_from_status(self.core_targets_status, "CORE", 4)
        clearing_state = self.clearing_status or "WAITING"
        core_entered = "YES" if "CORE ENTRY PASS" in self.core_entry_status else "NO"
        marker_state = "PUBLISHED" if self.core_marker_count >= 8 else "WAITING"
        mission_state = "V1_CORE_RECOGNITION_READY" if self.core_targets_status == "CORE 4/4" else "RUNNING"

        self.get_logger().info("========== MISSION RESULT ==========")
        self.get_logger().info(f"Primary markers detected: {primary_count}")
        self.get_logger().info(f"Blocking obstacle: {clearing_state}")
        self.get_logger().info(f"Core room entered: {core_entered}")
        self.get_logger().info(f"Core markers detected: {core_count}")
        self.get_logger().info(self.core_targets_status or "CORE 0/4")
        self.get_logger().info(f"RViz Marker: {marker_state}")
        self.get_logger().info(f"MISSION STATUS: {mission_state}")


def main() -> None:
    if rclpy is None or String is None or MarkerArray is None:
        raise RuntimeError("rclpy is required to run result_logger_node.")
    rclpy.init()
    node = ResultLoggerNode()
    try:
        rclpy.spin(node)
    except (KeyboardInterrupt, ExternalShutdownException, RuntimeError):
        pass
    finally:
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == "__main__":
    main()
