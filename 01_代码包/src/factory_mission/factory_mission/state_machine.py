"""Deterministic mission state sequence for C15科目一."""

from __future__ import annotations

from dataclasses import dataclass, field
from typing import ClassVar, List


PRIMARY_STATUS_TOPIC = "/factory_vision/primary_targets"
CLEARING_STATUS_TOPIC = "/factory_mission/clearing_status"
CORE_ENTRY_STATUS_TOPIC = "/factory_mission/core_entry_status"
CORE_TARGETS_STATUS_TOPIC = "/factory_vision/core_targets"


@dataclass
class MissionGateStatus:
    primary_complete: bool = False
    clearing_complete: bool = False
    core_entry_complete: bool = False
    core_targets_complete: bool = False

    def update_from_status(self, topic: str, data: str) -> None:
        normalized = data.strip()
        if topic == PRIMARY_STATUS_TOPIC and normalized == "PRIMARY 5/5":
            self.primary_complete = True
        elif topic == CLEARING_STATUS_TOPIC and "CLEARING PASS" in normalized:
            self.clearing_complete = True
        elif topic == CORE_ENTRY_STATUS_TOPIC and "CORE ENTRY PASS" in normalized:
            self.core_entry_complete = True
        elif topic == CORE_TARGETS_STATUS_TOPIC and normalized == "CORE 4/4":
            self.core_targets_complete = True

    def gate_satisfied(self, state: str) -> bool:
        if state == "VERIFY_PRIMARY_COMPLETE":
            return self.primary_complete
        if state == "VERIFY_CLEARANCE":
            return self.clearing_complete
        if state == "ENTER_CORE":
            return self.core_entry_complete
        if state == "CORE_TARGET_FUSION":
            return self.core_targets_complete
        return True

    def wait_message(self, state: str) -> str:
        messages = {
            "VERIFY_PRIMARY_COMPLETE": "waiting for PRIMARY 5/5 before push planning",
            "VERIFY_CLEARANCE": "waiting for CLEARING PASS before entering core",
            "ENTER_CORE": "waiting for CORE ENTRY PASS before core scan",
            "CORE_TARGET_FUSION": "waiting for CORE 4/4 before publishing final markers",
        }
        return messages.get(state, "")


@dataclass
class MissionStateMachine:
    STATES: ClassVar[List[str]] = [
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
    ]
    _index: int = field(default=0, init=False)

    @property
    def current_state(self) -> str:
        return self.STATES[self._index]

    @property
    def is_finished(self) -> bool:
        return self.current_state == "FINISH"

    def advance(self) -> str:
        if not self.is_finished:
            self._index += 1
        return self.current_state

    def reset(self) -> None:
        self._index = 0
