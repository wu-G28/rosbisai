"""Relay Gazebo camera topics to the stable competition topic names."""

from __future__ import annotations

try:
    import rclpy
    from rclpy.executors import ExternalShutdownException
    from rclpy.node import Node
    from sensor_msgs.msg import CameraInfo, Image, PointCloud2
except ImportError:
    rclpy = None
    ExternalShutdownException = Exception
    Node = object
    CameraInfo = None
    Image = None
    PointCloud2 = None


class SensorTopicRelayNode(Node):
    def __init__(self) -> None:
        super().__init__("sensor_topic_relay_node")
        self._relay_publishers = []
        self._relay_subscriptions = []
        self._bridge(Image, "/rgbd_camera/image_raw", "/camera/color/image_raw")
        self._bridge(Image, "/rgbd_camera/depth/image_raw", "/camera/depth/image_raw")
        self._bridge(CameraInfo, "/rgbd_camera/camera_info", "/camera/camera_info")
        self._bridge(CameraInfo, "/rgbd_camera/camera_info", "/camera/color/camera_info")
        self._bridge(CameraInfo, "/rgbd_camera/depth/camera_info", "/camera/depth/camera_info")
        self._bridge(PointCloud2, "/rgbd_camera/points", "/camera/points")
        self.get_logger().info("[SENSOR] Relaying /rgbd_camera/* topics to /camera/* competition names")

    def _bridge(self, msg_type, source: str, target: str) -> None:
        pub = self.create_publisher(msg_type, target, 10)
        self._relay_publishers.append(pub)

        def _callback(msg):
            pub.publish(msg)

        self._relay_subscriptions.append(self.create_subscription(msg_type, source, _callback, 10))


def main() -> None:
    if rclpy is None:
        raise RuntimeError("rclpy and sensor_msgs are required to run sensor_topic_relay_node.")
    rclpy.init()
    node = SensorTopicRelayNode()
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
