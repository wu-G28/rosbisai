"""Physics-only push controller.

This node publishes low-speed /cmd_vel commands. It never calls Gazebo state
teleport services, which keeps the rebuild aligned with the new design goal.
"""

from __future__ import annotations

try:
    import rclpy
    from geometry_msgs.msg import Twist
    from rclpy.node import Node
    from std_msgs.msg import String
except ImportError:
    rclpy = None
    Node = object
    Twist = None
    String = None


class PushControllerNode(Node):
    def __init__(self) -> None:
        super().__init__("push_controller_node")
        self.cmd_pub = self.create_publisher(Twist, "/cmd_vel", 10)
        self.status_pub = self.create_publisher(String, "/factory_mission/clearing_status", 10)
        self.declare_parameter("push_speed", 0.08)
        self.declare_parameter("max_push_time", 12.0)
        self.start_time = self.get_clock().now()
        self.timer = self.create_timer(0.05, self._tick)
        self.get_logger().info("[CLEARING] physics_contact_only push controller active")

    def _tick(self) -> None:
        elapsed = (self.get_clock().now() - self.start_time).nanoseconds / 1e9
        max_time = float(self.get_parameter("max_push_time").value)
        cmd = Twist()
        status = String()
        if elapsed < max_time:
            cmd.linear.x = float(self.get_parameter("push_speed").value)
            cmd.angular.z = 0.0
            status.data = f"[CLEARING] pushing by contact elapsed={elapsed:.1f}s"
        else:
            status.data = "[CLEARING] push window complete; verify LiDAR/Nav2 clearance"
        self.cmd_pub.publish(cmd)
        self.status_pub.publish(status)


def main() -> None:
    if rclpy is None:
        raise RuntimeError("rclpy is required to run push_controller_node.")
    rclpy.init()
    node = PushControllerNode()
    try:
        rclpy.spin(node)
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == "__main__":
    main()

