#!/usr/bin/env python3
"""
核心区入口清障 - 简化航点导航版

路径: 起点(2.5,0.5,西) → 西行 → 拐角北转 → 北行 → 推障碍物 → 进入
"""

import rclpy
from rclpy.node import Node
from geometry_msgs.msg import Twist
from nav_msgs.msg import Odometry
from std_msgs.msg import String
import math


class ObstaclePusher(Node):

    # 航点序列
    WAYPOINTS = [
        # (目标yaw, 持续时间, 线速度, 角速度, 描述)
        # 线性wp: target_yaw=None, 按时间执行
        # 旋转wp: target_yaw=目标角度, duration=稳定时间, 先转到位再计时
        (None, 14.0, 0.15, 0.0, '沿下走廊西行'),
        (math.pi/2, 1.0, 0.0, 10.0, '转向朝北'),
        (None, 10.0, 0.15, 0.0, '沿左走廊北行'),
        (0.0, 1.0, 0.0, 10.0, '转向朝东面对门口'),
        (None, 8.0, 0.15, 0.0, '推障碍物驶入核心区'),
    ]

    def __init__(self):
        super().__init__('obstacle_pusher')

        self.declare_parameter('cmd_vel_topic', '/rescue_vehicle/cmd_vel')
        self.cmd_vel_topic = self.get_parameter('cmd_vel_topic').value

        self.current_yaw = 0.0
        self.wp_index = -1  # -1 = 空闲
        self.wp_timer = 0
        self.dt = 0.1  # 10Hz

        # 订阅里程计获取朝向
        self.odom_sub = self.create_subscription(
            Odometry, '/rescue_vehicle/odom', self.odom_callback, 10)

        # 订阅指令
        self.command_sub = self.create_subscription(
            String, '/competition/command', self.command_callback, 10)

        # 发布速度
        self.cmd_vel_pub = self.create_publisher(Twist, self.cmd_vel_topic, 10)

        # 10Hz 控制循环
        self.timer = self.create_timer(self.dt, self.control_loop)

        self.get_logger().info('🚧 清障节点就绪，等待 START 指令')

    def odom_callback(self, msg: Odometry):
        q = msg.pose.pose.orientation
        siny = 2.0 * (q.w * q.z + q.x * q.y)
        cosy = 1.0 - 2.0 * (q.y * q.y + q.z * q.z)
        self.current_yaw = math.atan2(siny, cosy)

    def command_callback(self, msg: String):
        if msg.data.upper() == 'START' and self.wp_index < 0:
            self.wp_index = 0
            self.wp_timer = 0
            self.get_logger().info('▶️  开始清障任务!')

    def control_loop(self):
        if self.wp_index < 0 or self.wp_index >= len(self.WAYPOINTS):
            return

        target_yaw, duration, lv, av, desc = self.WAYPOINTS[self.wp_index]
        cmd = Twist()

        if target_yaw is not None:
            # === 旋转航点: 先转到位, 再计时稳定 ===
            error = self._angle_diff(target_yaw, self.current_yaw)
            if abs(error) < 0.05:
                # 已到位, 计时
                self.wp_timer += self.dt
                cmd.angular.z = 0.0
            else:
                # 继续转, 不计时
                cmd.angular.z = av if error > 0 else -av
        else:
            # === 直线航点: 按时长执行 ===
            self.wp_timer += self.dt
            cmd.linear.x = lv
            cmd.angular.z = av

        if self.wp_timer >= duration:
            self.get_logger().info(f'✅ {desc} 完成')
            self.wp_index += 1
            self.wp_timer = 0
            if self.wp_index >= len(self.WAYPOINTS):
                self.get_logger().info('🎉 清障任务全部完成!')
                self.stop()
                return
            _, nd, nlv, nav, ndesc = self.WAYPOINTS[self.wp_index]
            self.get_logger().info(f'➡️  开始: {ndesc}')
            return

        self.cmd_vel_pub.publish(cmd)

    def _angle_diff(self, target, current):
        d = target - current
        while d > math.pi:
            d -= 2 * math.pi
        while d < -math.pi:
            d += 2 * math.pi
        return d

    def stop(self):
        self.cmd_vel_pub.publish(Twist())


def main(args=None):
    rclpy.init(args=args)
    node = ObstaclePusher()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        try:
            node.destroy_node()
        except Exception:
            pass


if __name__ == '__main__':
    main()
