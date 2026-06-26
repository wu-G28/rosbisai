"""Convert real AprilTag detections into RViz MarkerArray output."""

from __future__ import annotations

import json
from pathlib import Path

try:
    import rclpy
    from ament_index_python.packages import get_package_share_directory
    from rclpy.executors import ExternalShutdownException
    from rclpy.node import Node
    from std_msgs.msg import String
    from visualization_msgs.msg import Marker, MarkerArray
    try:
        from apriltag_msgs.msg import AprilTagDetectionArray
    except ImportError:
        AprilTagDetectionArray = None
except ImportError:
    rclpy = None
    get_package_share_directory = None
    ExternalShutdownException = Exception
    Node = object
    String = None
    Marker = None
    MarkerArray = None
    AprilTagDetectionArray = None

from .marker_math import CoreTargetMarker
from .core_targets import CoreTagDetectionTracker, coerce_apriltag_id, load_core_targets, target_by_tag_id


def core_entry_status_allows_detection(status_line: str) -> bool:
    return "CORE ENTRY PASS" in status_line.strip()


class AprilTagMarkerNode(Node):
    def __init__(self) -> None:
        super().__init__("apriltag_marker_node")
        self.declare_parameter("tag_map_path", "")
        self.declare_parameter("detection_topic", "/apriltag/detections")
        self.declare_parameter("marker_topic", "/factory_vision/core_target_markers")
        self.declare_parameter("status_topic", "/factory_vision/core_targets")
        self.declare_parameter("detail_topic", "/factory_vision/core_target_details")
        self.declare_parameter("core_entry_status_topic", "/factory_mission/core_entry_status")
        self.declare_parameter("marker_frame", "map")
        self.declare_parameter("min_stable_count", 3)
        self.declare_parameter("keep_last_pose_on_loss", True)
        self.declare_parameter("require_core_entry_status", True)
        self.targets = load_core_targets(self._tag_map_path())
        self.targets_by_id = target_by_tag_id(self.targets)
        self.detection_topic = self.get_parameter("detection_topic").get_parameter_value().string_value
        self.marker_topic = self.get_parameter("marker_topic").get_parameter_value().string_value
        self.status_topic = self.get_parameter("status_topic").get_parameter_value().string_value
        self.detail_topic = self.get_parameter("detail_topic").get_parameter_value().string_value
        self.core_entry_status_topic = (
            self.get_parameter("core_entry_status_topic").get_parameter_value().string_value
        )
        self.marker_frame = self.get_parameter("marker_frame").get_parameter_value().string_value
        self.require_core_entry_status = (
            self.get_parameter("require_core_entry_status").get_parameter_value().bool_value
        )
        self.core_entry_confirmed = not self.require_core_entry_status
        self.logged_core_entry_confirmed = False
        self.tracker = CoreTagDetectionTracker(
            self.targets_by_id,
            min_stable_count=self.get_parameter("min_stable_count").get_parameter_value().integer_value,
            keep_last_pose_on_loss=self.get_parameter("keep_last_pose_on_loss").get_parameter_value().bool_value,
        )
        self.marker_pub = self.create_publisher(MarkerArray, self.marker_topic, 10)
        self.status_pub = self.create_publisher(String, self.status_topic, 10)
        self.detail_pub = self.create_publisher(String, self.detail_topic, 10)
        self.logged_complete = False
        if AprilTagDetectionArray is None:
            self.get_logger().warning("[CORE] apriltag_msgs is missing; V1 config markers stay active until AprilTag is installed.")
            return
        if self.require_core_entry_status:
            self.core_entry_sub = self.create_subscription(
                String,
                self.core_entry_status_topic,
                self._on_core_entry_status,
                10,
            )
        self.sub = self.create_subscription(
            AprilTagDetectionArray,
            self.detection_topic,
            self._on_detections,
            10,
        )
        self.get_logger().info(f"[CORE] Real AprilTag Marker bridge active on {self.detection_topic}")

    def _on_core_entry_status(self, msg: String) -> None:
        if core_entry_status_allows_detection(msg.data):
            self.core_entry_confirmed = True
            if not self.logged_core_entry_confirmed:
                self.get_logger().info("[CORE] Core-entry gate open; AprilTag detections now count.")
                self.logged_core_entry_confirmed = True

    def _tag_map_path(self) -> Path:
        configured = self.get_parameter("tag_map_path").get_parameter_value().string_value
        if configured:
            return Path(configured)
        if get_package_share_directory is None:
            raise RuntimeError("ament_index_python is required to resolve factory_vision config.")
        return Path(get_package_share_directory("factory_vision")) / "config" / "tag_map.yaml"

    def _publish_status(self, status_line: str) -> None:
        status = String()
        status.data = status_line
        self.status_pub.publish(status)

    def _publish_detail(self, status_line: str, stable_tag_ids: tuple[int, ...]) -> None:
        stable_ids = list(stable_tag_ids)
        missing_ids = [tag_id for tag_id in sorted(self.targets_by_id) if tag_id not in stable_ids]
        detail = String()
        detail.data = json.dumps(
            {
                "status": status_line,
                "stable_tag_ids": stable_ids,
                "missing_tag_ids": missing_ids,
            },
            separators=(",", ":"),
        )
        self.detail_pub.publish(detail)

    def _on_detections(self, msg) -> None:
        if not self.core_entry_confirmed:
            self._publish_status("CORE 0/4")
            self._publish_detail("CORE 0/4", ())
            return

        detected_tag_ids: list[int] = []
        for detection in msg.detections:
            tag_id = coerce_apriltag_id(getattr(detection, "id", None))
            if tag_id is not None and tag_id in self.targets_by_id:
                detected_tag_ids.append(tag_id)

        summary = self.tracker.update(detected_tag_ids)
        markers = MarkerArray()
        stamp = self.get_clock().now().to_msg()
        for tag_id in self.tracker.stable_tag_ids:
            spec = self.targets_by_id[tag_id]
            target = CoreTargetMarker(spec.class_name, tag_id, spec.x, spec.y)
            markers.markers.extend(self._build_markers(target))
        if markers.markers:
            for marker in markers.markers:
                marker.header.stamp = stamp
            self.marker_pub.publish(markers)
        self._publish_status(summary.status_line)
        self._publish_detail(summary.status_line, self.tracker.stable_tag_ids)
        if summary.complete and not self.logged_complete:
            self.get_logger().info(f"[CORE][APRILTAG] {summary.status_line}")
            self.logged_complete = True

    def _build_markers(self, target: CoreTargetMarker) -> list[Marker]:
        position = Marker()
        position.header.frame_id = self.marker_frame
        position.ns = "core_apriltag_targets"
        position.id = target.marker_id
        position.type = Marker.CUBE
        position.action = Marker.ADD
        position.pose.position.x = target.x
        position.pose.position.y = target.y
        position.pose.position.z = 0.05
        position.scale.x = 0.12
        position.scale.y = 0.12
        position.scale.z = 0.04
        position.color.r = 0.55
        position.color.g = 0.20
        position.color.b = 1.00
        position.color.a = 0.90

        marker = Marker()
        marker.header.frame_id = self.marker_frame
        marker.ns = "core_apriltag_labels"
        marker.id = 1000 + target.marker_id
        marker.type = Marker.TEXT_VIEW_FACING
        marker.action = Marker.ADD
        marker.pose.position.x = target.x
        marker.pose.position.y = target.y
        marker.pose.position.z = 0.35
        marker.scale.z = 0.14
        marker.color.r = 0.2
        marker.color.g = 0.9
        marker.color.b = 1.0
        marker.color.a = 1.0
        marker.text = target.text_label()
        return [position, marker]


def main() -> None:
    if rclpy is None:
        raise RuntimeError("rclpy and visualization_msgs are required to run apriltag_marker_node.")
    rclpy.init()
    node = AprilTagMarkerNode()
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
