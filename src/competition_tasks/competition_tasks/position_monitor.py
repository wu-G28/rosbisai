#!/usr/bin/env python3
"""
LiDAR位置监控节点
通过激光雷达检测4面墙壁, 实时计算车辆在3m×3m竞技场中的位置
"""

import rclpy
from rclpy.node import Node
from sensor_msgs.msg import LaserScan
from nav_msgs.msg import Odometry
import math


class PositionMonitor(Node):
    """通过LiDAR实时定位"""

    def __init__(self):
        super().__init__('position_monitor')

        # ===== 状态 =====
        self.odom_x = 0.0
        self.odom_y = 0.0
        self.lidar_x = None
        self.lidar_y = None

        # ===== 订阅 =====
        self.scan_sub = self.create_subscription(
            LaserScan, '/rescue_vehicle/scan', self.scan_cb, 10)
        self.odom_sub = self.create_subscription(
            Odometry, '/rescue_vehicle/odom', self.odom_cb, 10)

        # 每秒打印位置
        self.timer = self.create_timer(1.0, self.log_position)

        self.get_logger().info('📍 LiDAR位置监控已启动')

    def odom_cb(self, msg):
        self.odom_x = msg.pose.pose.position.x
        self.odom_y = msg.pose.pose.position.y

    def scan_cb(self, msg: LaserScan):
        """从LiDAR扫描计算墙壁距离"""
        ranges = msg.ranges
        if not ranges:
            return

        n = len(ranges)
        angle_min = msg.angle_min
        angle_inc = msg.angle_increment

        # 提取4个方向的最近距离(前后左右)
        # 前(0°=车辆前方=X+), 后(180°=X-), 左(90°=Y+), 右(-90°=Y-)
        front_dists = []
        back_dists = []
        left_dists = []
        right_dists = []

        for i, r in enumerate(ranges):
            if not msg.range_min < r < msg.range_max:
                continue
            angle = angle_min + i * angle_inc
            # 归一化到 [-pi, pi]
            while angle > math.pi:
                angle -= 2 * math.pi
            while angle < -math.pi:
                angle += 2 * math.pi

            # 前: -30°到+30°
            if abs(angle) < math.radians(30):
                front_dists.append(r)
            # 后: 150°到180° 和 -180°到-150°
            elif abs(angle) > math.radians(150):
                back_dists.append(r)
            # 左: 60°到120°
            elif math.radians(60) < angle < math.radians(120):
                left_dists.append(r)
            # 右: -120°到-60°
            elif math.radians(-120) < angle < math.radians(-60):
                right_dists.append(r)

        # 计算各方位的最近距离
        front = min(front_dists) if front_dists else None
        back = min(back_dists) if back_dists else None
        left = min(left_dists) if left_dists else None
        right = min(right_dists) if right_dists else None

        # 竞技场 3m × 3m, 墙壁在 X=0, X=3, Y=0, Y=3
        # 车辆 yaw (从里程计获取朝向) 决定 LiDAR 朝向与实际墙壁的对应关系
        if front is not None and back is not None:
            pass  # 可用

        # 存储原始四面距离供日志使用
        self.front_dist = front
        self.back_dist = back
        self.left_dist = left
        self.right_dist = right

    def log_position(self):
        """打印实时位置"""
        fl = f'{self.front_dist:.2f}' if self.front_dist else '??'
        bl = f'{self.back_dist:.2f}' if self.back_dist else '??'
        ll = f'{self.left_dist:.2f}' if self.left_dist else '??'
        rl = f'{self.right_dist:.2f}' if self.right_dist else '??'

        self.get_logger().info(
            f'📍 里程计:({self.odom_x:.3f},{self.odom_y:.3f}) | '
            f'LiDAR(m) 前:{fl} 后:{bl} 左:{ll} 右:{rl}')


def main(args=None):
    rclpy.init(args=args)
    node = PositionMonitor()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()


if __name__ == '__main__':
    main()
