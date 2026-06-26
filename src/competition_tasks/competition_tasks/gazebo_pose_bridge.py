#!/usr/bin/env python3
"""
Gazebo → RViz 位姿同步桥接
直接读取Gazebo中车辆的真实物理位姿, 发布为odom→base_link的TF变换
RViz订阅TF后显示的就是Gazebo实际位置, 完全同步
"""

import rclpy
from rclpy.node import Node
from gazebo_msgs.msg import ModelStates
from nav_msgs.msg import Odometry
from geometry_msgs.msg import TransformStamped, Quaternion
from tf2_ros import TransformBroadcaster
import math


class GazeboPoseBridge(Node):

    def __init__(self):
        super().__init__('gazebo_pose_bridge')

        self.declare_parameter('robot_name', 'rescue_vehicle')
        self.robot_name = self.get_parameter('robot_name').value

        # 订阅Gazebo模型状态(真实物理位姿)
        self.model_sub = self.create_subscription(
            ModelStates, '/gazebo/model_states', self.model_cb, 10)

        # 发布地面真实里程计(替代diff_drive的编码器里程计)
        self.odom_pub = self.create_publisher(
            Odometry, '/rescue_vehicle/ground_truth_odom', 10)

        # TF广播(odom → base_link)
        self.tf_broadcaster = TransformBroadcaster(self)

        self.last_log = self.get_clock().now()

        self.get_logger().info(' Gazebo位姿桥接已启动, 等待/model_states...')

    def model_cb(self, msg: ModelStates):
        """从Gazebo获取车辆真实位姿"""
        try:
            idx = msg.name.index(self.robot_name)
        except ValueError:
            # 车辆还没加载
            return

        pose = msg.pose[idx]
        twist = msg.twist[idx]
        stamp = self.get_clock().now().to_msg()

        # --- 发布地面真实里程计 ---
        odom = Odometry()
        odom.header.stamp = stamp
        odom.header.frame_id = 'odom'
        odom.child_frame_id = 'base_link'
        odom.pose.pose = pose
        odom.twist.twist = twist
        self.odom_pub.publish(odom)

        # --- 发布TF: odom → base_link ---
        t = TransformStamped()
        t.header.stamp = stamp
        t.header.frame_id = 'odom'
        t.child_frame_id = 'base_link'
        t.transform.translation.x = pose.position.x
        t.transform.translation.y = pose.position.y
        t.transform.translation.z = pose.position.z
        t.transform.rotation = pose.orientation
        self.tf_broadcaster.sendTransform(t)

        # 每秒打印一次
        now = self.get_clock().now()
        if (now - self.last_log).nanoseconds > 1e9:
            q = pose.orientation
            yaw = math.atan2(2*(q.w*q.z+q.x*q.y), 1-2*(q.y*q.y+q.z*q.z))
            self.get_logger().info(
                f'  Gazebo真值: x={pose.position.x:.2f}, y={pose.position.y:.2f}, '
                f'yaw={math.degrees(yaw):.0f}°')
            self.last_log = now


def main(args=None):
    rclpy.init(args=args)
    rclpy.spin(GazeboPoseBridge())

if __name__ == '__main__':
    main()
