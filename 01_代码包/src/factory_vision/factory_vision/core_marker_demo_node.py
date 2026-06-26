"""Publish V1 core-room markers from the project tag map."""

from __future__ import annotations

from pathlib import Path

try:
    import rclpy
    from ament_index_python.packages import get_package_share_directory
    from rclpy.node import Node
    from std_msgs.msg import String
    from visualization_msgs.msg import Marker, MarkerArray
except ImportError:
    rclpy = None
    get_package_share_directory = None
    Node = object
    String = None
    Marker = None
    MarkerArray = None

from .core_targets import build_core_marker_records, load_core_targets, summarize_core_targets


class CoreMarkerDemoNode(Node):
    def __init__(self) -> None:
        super().__init__("core_marker_demo_node")
        self.marker_pub = self.create_publisher(MarkerArray, "/factory_vision/core_target_markers", 10)
        self.status_pub = self.create_publisher(String, "/factory_vision/core_targets", 10)
        self.declare_parameter("tag_map_path", "")
        self.targets = load_core_targets(self._tag_map_path())
        self.marker_records = build_core_marker_records(self.targets)
        self.summary = summarize_core_targets(self.targets)
        self.logged_once = False
        self.timer = self.create_timer(1.0, self._publish)
        self.get_logger().info("[CORE][V1_CONFIG] core_marker_demo_node active")

    def _tag_map_path(self) -> Path:
        configured = self.get_parameter("tag_map_path").get_parameter_value().string_value
        if configured:
            return Path(configured)
        if get_package_share_directory is None:
            raise RuntimeError("ament_index_python is required to resolve factory_vision config.")
        return Path(get_package_share_directory("factory_vision")) / "config" / "tag_map.yaml"

    def _publish(self) -> None:
        marker_array = MarkerArray()
        stamp = self.get_clock().now().to_msg()
        for record in self.marker_records:
            marker = Marker()
            marker.header.frame_id = "map"
            marker.header.stamp = stamp
            marker.ns = "core_v1_config_targets"
            marker.id = record.marker_id
            marker.action = Marker.ADD
            marker.pose.position.x = record.x
            marker.pose.position.y = record.y
            marker.pose.position.z = record.z
            if record.kind == "label":
                marker.type = Marker.TEXT_VIEW_FACING
                marker.scale.z = 0.12
                marker.color.r = 0.10
                marker.color.g = 0.95
                marker.color.b = 1.00
                marker.color.a = 1.00
                marker.text = record.text
            else:
                marker.type = Marker.CUBE
                marker.scale.x = 0.12
                marker.scale.y = 0.12
                marker.scale.z = 0.04
                marker.color.r = 0.55
                marker.color.g = 0.20
                marker.color.b = 1.00
                marker.color.a = 0.90
            marker_array.markers.append(marker)

        self.marker_pub.publish(marker_array)
        status = String()
        status.data = self.summary.status_line
        self.status_pub.publish(status)

        if not self.logged_once:
            self.get_logger().info(f"[CORE][V1_CONFIG] {self.summary.status_line}")
            for target in self.targets:
                self.get_logger().info(
                    f"[CORE][V1_CONFIG] tag_{target.tag_id} {target.class_name} map=({target.x:.2f},{target.y:.2f})"
                )
            self.logged_once = True


def main() -> None:
    if rclpy is None:
        raise RuntimeError("rclpy, std_msgs and visualization_msgs are required to run core_marker_demo_node.")
    rclpy.init()
    node = CoreMarkerDemoNode()
    try:
        rclpy.spin(node)
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == "__main__":
    main()
