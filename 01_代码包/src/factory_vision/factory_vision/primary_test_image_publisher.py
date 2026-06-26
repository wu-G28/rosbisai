"""Publish a synthetic H1-H5 image for local primary detector validation."""

from __future__ import annotations

from pathlib import Path

try:
    import cv2
    import rclpy
    from ament_index_python.packages import get_package_share_directory
    from cv_bridge import CvBridge
    from rclpy.node import Node
    from sensor_msgs.msg import Image
except ImportError:
    cv2 = None
    rclpy = None
    get_package_share_directory = None
    CvBridge = None
    Node = object
    Image = None

from .primary_detection import build_synthetic_primary_image, load_primary_vision_config


class PrimaryTestImagePublisher(Node):
    def __init__(self) -> None:
        super().__init__("primary_test_image_publisher")
        self.declare_parameter("vision_config_path", "")
        self.config = load_primary_vision_config(self._config_path())
        self.bridge = CvBridge()
        self.pub = self.create_publisher(Image, self.config.image_topic, 10)
        self.image = build_synthetic_primary_image(self.config)
        self._draw_labels()
        self.timer = self.create_timer(0.25, self._publish)
        self.get_logger().info(f"[PRIMARY_TEST] publishing synthetic H1-H5 image on {self.config.image_topic}")

    def _config_path(self) -> Path:
        configured = self.get_parameter("vision_config_path").get_parameter_value().string_value
        if configured:
            return Path(configured)
        if get_package_share_directory is None:
            raise RuntimeError("ament_index_python is required to resolve factory_vision config.")
        return Path(get_package_share_directory("factory_vision")) / "config" / "vision_params.yaml"

    def _draw_labels(self) -> None:
        if cv2 is None:
            return
        for index, template in enumerate(self.config.templates):
            cv2.putText(
                self.image,
                template.display_name,
                (22 + index * 122, 325),
                cv2.FONT_HERSHEY_SIMPLEX,
                0.55,
                (20, 20, 20),
                2,
            )

    def _publish(self) -> None:
        self.pub.publish(self.bridge.cv2_to_imgmsg(self.image, encoding="bgr8"))


def main() -> None:
    if rclpy is None:
        raise RuntimeError("ROS 2, cv_bridge, OpenCV and numpy are required.")
    rclpy.init()
    node = PrimaryTestImagePublisher()
    try:
        rclpy.spin(node)
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == "__main__":
    main()
