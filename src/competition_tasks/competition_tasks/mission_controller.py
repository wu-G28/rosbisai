#!/usr/bin/env python3
"""
科目一：事故勘探与处理 - 任务主控节点
关键改进: 每个状态等条件满足才切换, 不等则继续等待
"""

import rclpy
from rclpy.node import Node
from geometry_msgs.msg import Twist
from nav_msgs.msg import Odometry
from std_msgs.msg import String
import math
import time


# 阈值
YAW_TOLERANCE = 0.2        # 转向到位容差 (rad), 约11°
STRAIGHT_TIME = 15.0       # 直线行驶时间 (秒)
TURN_TIMEOUT = 20.0        # 转向超时 (秒)
PUSH_TIME = 10.0           # 推门时间
SCAN_TIME = 30.0           # 房间扫描时间


class MissionController(Node):
    (IDLE, CORRIDOR_WEST, TURN_NORTH, CORRIDOR_NORTH,
     TURN_EAST, PUSH_DOOR, ENTER_ROOM, ROOM_SCAN, DONE) = range(9)

    STATE_NAMES = {
        0: '待命', 1: '走廊西行', 2: '转向北(等转到位)',
        3: '走廊北行', 4: '转向东(等转到位)',
        5: '推门', 6: '进入房间', 7: '房间扫描', 8: '完成'
    }

    def __init__(self):
        super().__init__('mission_controller')
        self.x = 0.0; self.y = 0.0; self.yaw = 0.0
        self.state = self.IDLE
        self.state_start_time = 0.0
        self.corridor_hazards = set()
        self.room_tags = set()
        self.obstacle_pushed = False
        self.last_yaw_log = 0.0

        self.odom_sub = self.create_subscription(Odometry, '/rescue_vehicle/odom', self.odom_cb, 10)
        self.cmd_sub = self.create_subscription(String, '/competition/command', self.command_cb, 10)
        self.hazard_sub = self.create_subscription(String, '/competition/hazard_detected', self.hazard_cb, 10)
        self.tag_sub = self.create_subscription(String, '/competition/tag_detected', self.tag_cb, 10)
        self.cmd_pub = self.create_publisher(Twist, '/rescue_vehicle/cmd_vel', 10)
        self.timer = self.create_timer(0.1, self.control_loop)

        self.get_logger().info('=' * 60)
        self.get_logger().info('  科目一主控就绪, 等待 START 指令')
        self.get_logger().info('=' * 60)

    def odom_cb(self, msg):
        self.x = msg.pose.pose.position.x
        self.y = msg.pose.pose.position.y
        q = msg.pose.pose.orientation
        self.yaw = math.atan2(2*(q.w*q.z+q.x*q.y), 1-2*(q.y*q.y+q.z*q.z))

    def command_cb(self, msg):
        if msg.data.upper() == 'START' and self.state == self.IDLE:
            self.transition(self.CORRIDOR_WEST)
            self.get_logger().info('▶️  任务启动!')

    def hazard_cb(self, msg):
        if msg.data not in self.corridor_hazards:
            self.corridor_hazards.add(msg.data)
            self.get_logger().info(f'  🚨 [{len(self.corridor_hazards)}/5] {msg.data}')

    def tag_cb(self, msg):
        if msg.data not in self.room_tags:
            self.room_tags.add(msg.data)
            self.get_logger().info(f'  🏷️  [{len(self.room_tags)}/5] Tag {msg.data}')

    def transition(self, new_state):
        old = self.STATE_NAMES.get(self.state, '?')
        new = self.STATE_NAMES.get(new_state, '?')
        yaw_deg = round(math.degrees(self.yaw) % 360)
        self.get_logger().info(f'  🔄 {old} → {new}  (yaw={yaw_deg}°)')
        self.state = new_state
        self.state_start_time = time.time()
        self.last_yaw_log = time.time()

    # ==================== 控制循环 ====================

    def control_loop(self):
        if self.state in (self.IDLE, self.DONE):
            return

        cmd = Twist()
        elapsed = time.time() - self.state_start_time

        # --- 走廊西行 ---
        if self.state == self.CORRIDOR_WEST:
            self._drive_straight(cmd, target_yaw=math.pi, speed=0.15)
            if elapsed > STRAIGHT_TIME:
                self.transition(self.TURN_NORTH)

        # --- 转向北 / 转向东 (等待转到位才切换) ---
        elif self.state in (self.TURN_NORTH, self.TURN_EAST):
            target = math.pi/2 if self.state == self.TURN_NORTH else 0.0
            next_s = self.CORRIDOR_NORTH if self.state == self.TURN_NORTH else self.PUSH_DOOR

            error = self._angle_diff(target, self.yaw)

            # 每2秒打印进度
            if time.time() - self.last_yaw_log > 2.0:
                self.get_logger().info(
                    f'  ⏳ yaw当前={math.degrees(self.yaw):.1f}° '
                    f'目标={math.degrees(target):.1f}° '
                    f'误差={math.degrees(error):.1f}° '
                    f'耗时{elapsed:.0f}s')
                self.last_yaw_log = time.time()

            if abs(error) < YAW_TOLERANCE:
                self.get_logger().info(f'  ✅ 到位! 误差{math.degrees(error):.1f}°')
                self.transition(next_s)
            elif elapsed > TURN_TIMEOUT:
                self.get_logger().warn(
                    f'  ⚠️ 超时{int(elapsed)}s, yaw={math.degrees(self.yaw):.0f}°, '
                    f'误差={math.degrees(error):.0f}°, 强制切')
                self.transition(next_s)
            else:
                cmd.angular.z = 0.5 if error > 0 else -0.5

        # --- 走廊北行 ---
        elif self.state == self.CORRIDOR_NORTH:
            self._drive_straight(cmd, target_yaw=math.pi/2, speed=0.15)
            if elapsed > STRAIGHT_TIME:
                self.transition(self.TURN_EAST)

        # --- 推门 ---
        elif self.state == self.PUSH_DOOR:
            cmd.linear.x = 0.25
            cmd.angular.z = 0.0
            if elapsed > PUSH_TIME:
                self.obstacle_pushed = True
                self.get_logger().info('  💪 障碍物已推开!')
                self.transition(self.ENTER_ROOM)

        # --- 进入房间 ---
        elif self.state == self.ENTER_ROOM:
            if elapsed > 3.0:
                self.get_logger().info('  🏠 已进入核心区, 开始扫描...')
                self.transition(self.ROOM_SCAN)

        # --- 房间扫描 ---
        elif self.state == self.ROOM_SCAN:
            if elapsed < SCAN_TIME:
                cmd.angular.z = 0.3
            else:
                self.transition(self.DONE)
                self._report_final()

        self.cmd_pub.publish(cmd)

    # ==================== 导航函数 ====================

    def _drive_straight(self, cmd, target_yaw, speed):
        """直线行驶, P控制保持朝向"""
        error = self._angle_diff(target_yaw, self.yaw)
        cmd.linear.x = speed
        cmd.angular.z = max(-0.3, min(0.3, error * 1.2))

    def _turn_cmd(self, cmd, error):
        """发送转向命令"""
        speed = 0.5 if abs(error) > 1.0 else 0.3
        cmd.angular.z = speed if error > 0 else -speed

    @staticmethod
    def _angle_diff(target, current):
        d = target - current
        while d > math.pi: d -= 2*math.pi
        while d < -math.pi: d += 2*math.pi
        return d

    def _report_final(self):
        self.get_logger().info('=' * 60)
        self.get_logger().info('  🎉 科目一任务完成!')
        self.get_logger().info(f'  走廊识别: {len(self.corridor_hazards)}/5')
        self.get_logger().info(f'  障碍物: {"✅" if self.obstacle_pushed else "❌"}')
        self.get_logger().info(f'  AprilTag: {len(self.room_tags)}/5')
        self.get_logger().info('=' * 60)

def main(args=None):
    rclpy.init(args=args)
    rclpy.spin(MissionController())

if __name__ == '__main__':
    main()
