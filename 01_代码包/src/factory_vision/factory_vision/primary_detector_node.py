"""OpenCV-first primary hazard detector."""

from __future__ import annotations

from pathlib import Path

try:
    import cv2
    import rclpy
    from ament_index_python.packages import get_package_share_directory
    from cv_bridge import CvBridge
    from rclpy.executors import ExternalShutdownException
    from rclpy.node import Node
    from sensor_msgs.msg import Image
    from std_msgs.msg import String
except ImportError:
    cv2 = None
    rclpy = None
    get_package_share_directory = None
    CvBridge = None
    ExternalShutdownException = Exception
    Node = object
    Image = None
    String = None

from .primary_detection import PrimaryRecognitionState, detect_primary_templates, load_primary_vision_config


class PrimaryDetectorNode(Node):
    def __init__(self) -> None:
        super().__init__("primary_detector_node")
        self.declare_parameter("vision_config_path", "")
        self.config = load_primary_vision_config(self._config_path())
        self.state = PrimaryRecognitionState(self.config.templates, self.config.min_confirm_count)
        self._completion_logged = False
        self.bridge = CvBridge()
        self.pub = self.create_publisher(String, self.config.output_topic, 10)
        self.debug_pub = self.create_publisher(Image, self.config.debug_topic, 10)
        self.sub = self.create_subscription(Image, self.config.image_topic, self._on_image, 10)
        self.get_logger().info(
            f"[PRIMARY] detector active image={self.config.image_topic} output={self.config.output_topic}"
        )

    def _config_path(self) -> Path:
        configured = self.get_parameter("vision_config_path").get_parameter_value().string_value
        if configured:
            return Path(configured)
        if get_package_share_directory is None:
            raise RuntimeError("ament_index_python is required to resolve factory_vision config.")
        return Path(get_package_share_directory("factory_vision")) / "config" / "vision_params.yaml"

    def _on_image(self, msg: Image) -> None:
        image = self.bridge.imgmsg_to_cv2(msg, "bgr8")
        detections = detect_primary_templates(
            image,
            self.config.templates,
            self.config.color_tolerance,
            self.config.min_area_px,
        )
        for confirmation in self.state.update(detections):
            out = String()
            out.data = confirmation.output_line
            self.pub.publish(out)
            self.get_logger().info(out.data)

        if self.state.is_complete and not self._completion_logged:
            out = String()
            out.data = self.state.status_line()
            self.pub.publish(out)
            self.get_logger().info(out.data)
            self._completion_logged = True

        self._publish_debug_image(image)

    def _publish_debug_image(self, image) -> None:
        if cv2 is not None:
            debug = image.copy()
            cv2.rectangle(debug, (0, 0), (330, 28 + 22 * len(self.state.confirmed_codes)), (20, 20, 20), -1)
            cv2.putText(debug, self.state.status_line(), (10, 22), cv2.FONT_HERSHEY_SIMPLEX, 0.65, (0, 255, 255), 2)
            for index, code in enumerate(self.state.confirmed_codes):
                template = next(item for item in self.config.templates if item.code == code)
                cv2.putText(
                    debug,
                    template.display_name,
                    (10, 48 + index * 22),
                    cv2.FONT_HERSHEY_SIMPLEX,
                    0.55,
                    (255, 255, 255),
                    1,
                )
        else:
            debug = image
        self.debug_pub.publish(self.bridge.cv2_to_imgmsg(debug, encoding="bgr8"))


def main() -> None:
    if rclpy is None:
        raise RuntimeError("ROS 2, cv_bridge, OpenCV and numpy are required.")
    rclpy.init()
    node = PrimaryDetectorNode()
    try:
        rclpy.spin(node)
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    finally:
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == "__main__":
    main()
