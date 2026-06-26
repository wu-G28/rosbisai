#!/usr/bin/env python3
"""
LiDAR靠墙巡线 + 避障 + 推箱任务节点

策略:
  1. 沿左墙行驶, LiDAR维持左侧距离
  2. 前方有墙 → 右转
  3. 左侧出现开口(无墙) → 左转拐弯
  4. 5个灾害识别完成后 → 寻找箱子 → 推箱 → 进入核心区
"""

import rclpy
from rclpy.node import Node
from geometry_msgs.msg import Twist
from sensor_msgs.msg import LaserScan
from std_msgs.msg import String
import math


class WallFollower(Node):

    def __init__(self):
        super().__init__('wall_follower')

        # ===== 参数 =====
        self.target_left_dist = 0.35    # 目标左墙距离 (m)
        self.min_front_dist = 0.5       # 前方安全距离
        self.wall_lost_threshold = 1.5  # 左墙消失阈值 (距离突然变大)
        self.speed = 0.15               # 直线速度
        self.turn_speed = 0.5           # 转向速度

        # ===== LiDAR数据 =====
        self.front_dist = float('inf')
        self.left_dist = float('inf')
        self.right_dist = float('inf')

        # ===== 状态 =====
        self.corridor_hazards = set()
        self.room_tags = set()
        self.active = False
        self.wall_was_lost = False
        self.turning_left = False
        self.turn_start_time = 0.0
        self.push_mode = False
        self.push_start_time = 0.0
        self.scan_mode = False
        self.scan_start_time = 0.0

        # ===== 订阅 =====
        self.scan_sub = self.create_subscription(
            LaserScan, '/rescue_vehicle/scan', self.scan_cb, 10)
        self.cmd_sub = self.create_subscription(
            String, '/competition/command', self.command_cb, 10)
        self.hazard_sub = self.create_subscription(
            String, '/competition/hazard_detected', self.hazard_cb, 10)
        self.tag_sub = self.create_subscription(
            String, '/competition/tag_detected', self.tag_cb, 10)

        # ===== 发布 =====
        self.cmd_pub = self.create_publisher(Twist, '/rescue_vehicle/cmd_vel', 10)

        # ===== 10Hz控制循环 =====
        self.timer = self.create_timer(0.1, self.control_loop)

        self.get_logger().info('=' * 60)
        self.get_logger().info('  靠墙巡线任务节点就绪')
        self.get_logger().info('  策略: 沿左墙 → 拐弯 → 推箱 → 进核心区')
        self.get_logger().info('  等待 START 指令...')
        self.get_logger().info('=' * 60)

    # ==================== 回调 ====================

    def scan_cb(self, msg: LaserScan):
        """提取前/左/右方向的最近障碍物距离"""
        ranges = msg.ranges
        n = len(ranges)
        a0, ai = msg.angle_min, msg.angle_increment

        def safe_min(indices):
            vals = []
            for i in indices:
                if 0 <= i < n and msg.range_min < ranges[i] < msg.range_max:
                    vals.append(ranges[i])
            return min(vals) if vals else float('inf')

        # 前: -25° ~ +25° (车辆前方)
        front_idx = [int((-math.radians(d) - a0) / ai) for d in range(-25, 26)]
        # 左: +45° ~ +135° (车辆左侧)
        left_idx = [int((math.radians(d) - a0) / ai) for d in range(45, 136)]
        # 右: -135° ~ -45° (车辆右侧)
        right_idx = [int((math.radians(d) - a0) / ai) for d in range(-135, -44)]

        self.front_dist = safe_min(front_idx)
        self.left_dist = safe_min(left_idx)
        self.right_dist = safe_min(right_idx)

    def command_cb(self, msg):
        if msg.data.upper() == 'START':
            self.active = True
            self.get_logger().info('▶️  任务启动! 开始靠左墙巡线...')

    def hazard_cb(self, msg):
        if msg.data not in self.corridor_hazards:
            self.corridor_hazards.add(msg.data)
            self.get_logger().info(f'  🚨 [{len(self.corridor_hazards)}/5] {msg.data}')

    def tag_cb(self, msg):
        if msg.data not in self.room_tags:
            self.room_tags.add(msg.data)
            self.get_logger().info(f'  🏷️  [{len(self.room_tags)}/5] Tag {msg.data}')

    # ==================== 控制循环 ====================

    def control_loop(self):
        if not self.active:
            return

        cmd = Twist()

        # ===== 房间扫描模式 =====
        if self.scan_mode:
            elapsed = self.get_clock().now().nanoseconds / 1e9 - self.scan_start_time
            if elapsed < 30.0:
                cmd.angular.z = 0.3
            else:
                self.scan_mode = False
                self._report_done()
            self.cmd_pub.publish(cmd)
            return

        # ===== 推箱模式 =====
        if self.push_mode:
            elapsed = self.get_clock().now().nanoseconds / 1e9 - self.push_start_time
            if self.front_dist < 0.3:
                # 前方有障碍 → 推
                cmd.linear.x = 0.3
                self.get_logger().info('  💪 正在推箱...')
            else:
                cmd.linear.x = 0.2
            if elapsed > 15.0:
                self.push_mode = False
                self.scan_mode = True
                self.scan_start_time = self.get_clock().now().nanoseconds / 1e9
                self.get_logger().info('  🏠 已推箱完成, 进入扫描...')
            self.cmd_pub.publish(cmd)
            return

        # ===== 正常巡线模式 =====
        # 检查是否需要推箱
        if len(self.corridor_hazards) >= 5 and not self.push_mode:
            # 5个标识已完成, 进入推箱模式 (前方应该就是箱子)
            if self.front_dist < 1.0:
                self.push_mode = True
                self.push_start_time = self.get_clock().now().nanoseconds / 1e9
                self.get_logger().info('  📦 发现前方障碍物(箱子), 开始推!')
                cmd.linear.x = 0.3
                self.cmd_pub.publish(cmd)
                return

        # ===== 转弯中 =====
        if self.turning_left:
            elapsed = self.get_clock().now().nanoseconds / 1e9 - self.turn_start_time
            if elapsed < 2.0 or (self.left_dist < self.wall_lost_threshold and elapsed < 8.0):
                cmd.angular.z = self.turn_speed
            else:
                self.turning_left = False
                self.get_logger().info('  ✅ 左转完成')
                cmd.angular.z = 0.0
            self.cmd_pub.publish(cmd)
            return

        # ===== 决策逻辑 =====
        fl, ll = self.front_dist, self.left_dist

        # 1. 前方有墙 → 右转避障
        if fl < self.min_front_dist:
            self.get_logger().info(f'  ⚠️ 前方{fl:.2f}m有墙, 右转避障')
            cmd.angular.z = -self.turn_speed

        # 2. 左侧墙消失→ 左转拐弯
        elif ll > self.wall_lost_threshold:
            if not self.wall_was_lost:
                self.get_logger().info(f'  🔄 左墙消失({ll:.2f}m), 左转拐弯!')
                self.wall_was_lost = True
                self.turning_left = True
                self.turn_start_time = self.get_clock().now().nanoseconds / 1e9
                cmd.angular.z = self.turn_speed
            else:
                cmd.angular.z = self.turn_speed

        # 3. 正常靠左墙行驶
        else:
            self.wall_was_lost = False
            error = self.target_left_dist - ll  # 正值=太近需右偏, 负值=太远需左偏
            cmd.linear.x = self.speed
            cmd.angular.z = max(-0.3, min(0.3, -error * 1.5))
            # 也检查右侧避免撞右墙
            if self.right_dist < 0.25:
                cmd.angular.z = 0.3

        self.cmd_pub.publish(cmd)

    def _report_done(self):
        self.get_logger().info('=' * 60)
        self.get_logger().info('  🎉 任务完成!')
        self.get_logger().info(f'  走廊识别: {len(self.corridor_hazards)}/5')
        self.get_logger().info(f'  推箱: ✅')
        self.get_logger().info(f'  AprilTag: {len(self.room_tags)}/5')
        self.get_logger().info('=' * 60)


def main(args=None):
    rclpy.init(args=args)
    rclpy.spin(WallFollower())

if __name__ == '__main__':
    main()
