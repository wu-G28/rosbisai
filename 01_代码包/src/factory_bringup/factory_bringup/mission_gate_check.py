"""Validate mission-demo gate progression with deterministic PASS messages."""

from __future__ import annotations

import argparse
import time
from dataclasses import dataclass

try:
    import rclpy
    from rclpy.node import Node
    from std_msgs.msg import String
except ImportError:
    rclpy = None
    Node = object
    String = None

try:
    from factory_mission.state_machine import (
        CLEARING_STATUS_TOPIC,
        CORE_ENTRY_STATUS_TOPIC,
        CORE_TARGETS_STATUS_TOPIC,
        PRIMARY_STATUS_TOPIC,
        MissionStateMachine,
    )
except ImportError:
    CLEARING_STATUS_TOPIC = "/factory_mission/clearing_status"
    CORE_ENTRY_STATUS_TOPIC = "/factory_mission/core_entry_status"
    CORE_TARGETS_STATUS_TOPIC = "/factory_vision/core_targets"
    PRIMARY_STATUS_TOPIC = "/factory_vision/primary_targets"
    MissionStateMachine = None


EXPECTED_MISSION_STATES = (
    tuple(MissionStateMachine.STATES)
    if MissionStateMachine is not None
    else (
        "INIT",
        "CHECK_SYSTEM",
        "PRIMARY_SCAN",
        "VERIFY_PRIMARY_COMPLETE",
        "SEARCH_ENTRANCE",
        "PLAN_PUSH",
        "PUSH_OBSTACLE",
        "VERIFY_CLEARANCE",
        "ENTER_CORE",
        "CORE_SCAN_INIT",
        "CORE_360_SCAN",
        "CORE_TARGET_FUSION",
        "PUBLISH_CORE_MARKERS",
        "FINISH",
    )
)

MISSION_GATE_MESSAGES = {
    "VERIFY_PRIMARY_COMPLETE": (PRIMARY_STATUS_TOPIC, "PRIMARY 5/5"),
    "VERIFY_CLEARANCE": (CLEARING_STATUS_TOPIC, "CLEARING PASS displacement=0.369m"),
    "ENTER_CORE": (CORE_ENTRY_STATUS_TOPIC, "CORE ENTRY PASS forward_offset=0.456m"),
    "CORE_TARGET_FUSION": (CORE_TARGETS_STATUS_TOPIC, "CORE 4/4"),
}


@dataclass(frozen=True)
class MissionGateCheckResult:
    visited_states: tuple[str, ...]
    sent_gate_topics: tuple[str, ...]
    expected_states: tuple[str, ...] = EXPECTED_MISSION_STATES
    expected_gate_count: int = len(MISSION_GATE_MESSAGES)

    @property
    def final_state(self) -> str:
        return self.visited_states[-1] if self.visited_states else "NONE"

    @property
    def visited_in_order(self) -> bool:
        previous_index = -1
        for state in self.visited_states:
            if state not in self.expected_states:
                return False
            index = self.expected_states.index(state)
            if index < previous_index:
                return False
            previous_index = index
        return self.final_state == "FINISH"

    @property
    def covered_state_count(self) -> int:
        if not self.visited_states:
            return 0
        if self.visited_in_order:
            return self.expected_states.index(self.final_state) + 1
        unique_known_states = {state for state in self.visited_states if state in self.expected_states}
        return len(unique_known_states)

    @property
    def all_gates_sent(self) -> bool:
        return len(set(self.sent_gate_topics)) >= self.expected_gate_count

    @property
    def ok(self) -> bool:
        return self.final_state == "FINISH" and self.visited_in_order and self.all_gates_sent

    @property
    def output_line(self) -> str:
        status = "PASS" if self.ok else "FAIL"
        return (
            f"MISSION GATES {status} visited={self.covered_state_count}/{len(self.expected_states)} "
            f"gates={len(set(self.sent_gate_topics))}/{self.expected_gate_count} "
            f"final_state={self.final_state}"
        )


class MissionGateCheckNode(Node):
    def __init__(self, state_topic: str) -> None:
        super().__init__("mission_gate_check_node")
        self._current_state = ""
        self._visited_states: list[str] = []
        self._sent_gate_topics: list[str] = []
        self._gate_publishers = {
            topic: self.create_publisher(String, topic, 10)
            for topic in {topic for topic, _message in MISSION_GATE_MESSAGES.values()}
        }
        self.state_sub = self.create_subscription(String, state_topic, self._on_state, 10)

    def _on_state(self, msg: object) -> None:
        state = str(msg.data).strip()
        if not state:
            return
        self._current_state = state
        if not self._visited_states or self._visited_states[-1] != state:
            self._visited_states.append(state)
            self.get_logger().info(f"[MISSION_CHECK] observed state: {state}")

    @property
    def current_state(self) -> str:
        return self._current_state

    def publish_all_gates(self) -> None:
        for topic, data in MISSION_GATE_MESSAGES.values():
            msg = String()
            msg.data = data
            self._gate_publishers[topic].publish(msg)
            if topic not in self._sent_gate_topics:
                self._sent_gate_topics.append(topic)
                self.get_logger().info(f"[MISSION_CHECK] sent {data} on {topic}")

    def result(self) -> MissionGateCheckResult:
        return MissionGateCheckResult(
            visited_states=tuple(self._visited_states),
            sent_gate_topics=tuple(self._sent_gate_topics),
        )


def run_check(args: argparse.Namespace) -> int:
    if rclpy is None or String is None:
        raise RuntimeError("ROS 2 rclpy and std_msgs are required. Run this inside the WSL ROS 2 environment.")

    rclpy.init()
    node = MissionGateCheckNode(args.state_topic)
    try:
        deadline = time.monotonic() + args.timeout
        while time.monotonic() < deadline:
            node.publish_all_gates()
            rclpy.spin_once(node, timeout_sec=args.poll_period)
            if node.current_state == "FINISH":
                time.sleep(args.success_settle)
                rclpy.spin_once(node, timeout_sec=0.1)
                break

        result = node.result()
        print("[MISSION_CHECK] visited=" + " -> ".join(result.visited_states))
        print("[MISSION_CHECK] gates=" + ",".join(sorted(set(result.sent_gate_topics))))
        print(result.output_line)
        return 0 if result.ok else 1
    finally:
        node.destroy_node()
        rclpy.shutdown()


def main() -> None:
    parser = argparse.ArgumentParser(description="Publish mission-demo PASS gates and verify final FINISH state.")
    parser.add_argument("--timeout", type=float, default=45.0)
    parser.add_argument("--poll-period", type=float, default=0.20)
    parser.add_argument("--success-settle", type=float, default=0.6)
    parser.add_argument("--state-topic", default="/factory_mission/state")
    raise SystemExit(run_check(parser.parse_args()))


if __name__ == "__main__":
    main()
