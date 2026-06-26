"""Mission manager for the C15 rebuild."""

from __future__ import annotations

import time

try:
    import rclpy
    from rclpy.executors import ExternalShutdownException
    from rclpy.node import Node
    from std_msgs.msg import String
except ImportError:  # Allows static import checks on machines without ROS 2.
    rclpy = None
    ExternalShutdownException = Exception
    Node = object
    String = None

from .state_machine import (
    CLEARING_STATUS_TOPIC,
    CORE_ENTRY_STATUS_TOPIC,
    CORE_TARGETS_STATUS_TOPIC,
    PRIMARY_STATUS_TOPIC,
    MissionGateStatus,
    MissionStateMachine,
)


class MissionManagerNode(Node):
    def __init__(self) -> None:
        super().__init__("mission_manager_node")
        self.machine = MissionStateMachine()
        self.gates = MissionGateStatus()
        self._success_logged = False
        self.state_pub = self.create_publisher(String, "/factory_mission/state", 10)
        self.primary_sub = self.create_subscription(
            String, PRIMARY_STATUS_TOPIC, lambda msg: self._on_status(PRIMARY_STATUS_TOPIC, msg), 10
        )
        self.clearing_sub = self.create_subscription(
            String, CLEARING_STATUS_TOPIC, lambda msg: self._on_status(CLEARING_STATUS_TOPIC, msg), 10
        )
        self.core_entry_sub = self.create_subscription(
            String, CORE_ENTRY_STATUS_TOPIC, lambda msg: self._on_status(CORE_ENTRY_STATUS_TOPIC, msg), 10
        )
        self.core_targets_sub = self.create_subscription(
            String, CORE_TARGETS_STATUS_TOPIC, lambda msg: self._on_status(CORE_TARGETS_STATUS_TOPIC, msg), 10
        )
        self.timer = self.create_timer(1.0, self._tick)
        self.get_logger().info("[MISSION] INIT")

    def _on_status(self, topic: str, msg: String) -> None:
        before = (
            self.gates.primary_complete,
            self.gates.clearing_complete,
            self.gates.core_entry_complete,
            self.gates.core_targets_complete,
        )
        self.gates.update_from_status(topic, msg.data)
        after = (
            self.gates.primary_complete,
            self.gates.clearing_complete,
            self.gates.core_entry_complete,
            self.gates.core_targets_complete,
        )
        if after != before:
            self.get_logger().info(f"[MISSION] gate satisfied from {topic}: {msg.data.strip()}")

    def _tick(self) -> None:
        msg = String()
        msg.data = self.machine.current_state
        self.state_pub.publish(msg)
        self.get_logger().info(f"[MISSION] {self.machine.current_state}")
        wait_message = self.gates.wait_message(self.machine.current_state)
        if not self.gates.gate_satisfied(self.machine.current_state):
            self.get_logger().info(f"[MISSION] {wait_message}")
            return
        if not self.machine.is_finished:
            self.machine.advance()
        elif not self._success_logged:
            self.get_logger().info("MISSION STATUS: SUCCESS")
            self._success_logged = True
            time.sleep(0.2)


def main() -> None:
    if rclpy is None:
        raise RuntimeError("rclpy is required to run mission_manager_node.")
    rclpy.init()
    node = MissionManagerNode()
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
