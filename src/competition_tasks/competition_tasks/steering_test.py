#!/usr/bin/env python3
"""
转向诊断脚本 - 发送固定 cmd_vel 命令并观察车辆行为

用法:
    ros2 run competition_tasks steering_test
    或者在另一个终端运行:
    python3 steering_test.py
"""

import rclpy
from rclpy.node import Node
from geometry_msgs.msg import Twist
import time


class SteeringTest(Node):
    def __init__(self):
        super().__init__('steering_test')
        self.pub = self.create_publisher(Twist, '/rescue_vehicle/cmd_vel', 10)
        self.get_logger().info('=' * 60)
        self.get_logger().info('🔧 转向诊断工具')
        self.get_logger().info('=' * 60)

    def send_cmd(self, linear_x, angular_z, duration, desc):
        """发送速度命令并保持指定时长"""
        cmd = Twist()
        cmd.linear.x = linear_x
        cmd.angular.z = angular_z
        self.get_logger().info(f'>>> {desc}: linear.x={linear_x}, angular.z={angular_z}')
        end = time.time() + duration
        while time.time() < end:
            self.pub.publish(cmd)
            time.sleep(0.05)
        # 停止
        self.pub.publish(Twist())
        time.sleep(0.5)

    def run_tests(self):
        self.get_logger().info('')
        self.get_logger().info('⏳ 3秒后开始测试，请观察车辆行为...')
        time.sleep(3)

        # 测试1: 纯前进
        self.send_cmd(0.2, 0.0, 2.0, '测试1: 纯前进 (linear.x=0.2)')

        # 测试2: 纯后退
        self.send_cmd(-0.2, 0.0, 2.0, '测试2: 纯后退 (linear.x=-0.2)')

        # 测试3: 纯左转 (原地)
        self.send_cmd(0.0, 1.0, 3.0, '测试3: 原地左转 (angular.z=1.0)')

        # 测试4: 纯右转 (原地)
        self.send_cmd(0.0, -1.0, 3.0, '测试4: 原地右转 (angular.z=-1.0)')

        # 测试5: 前进+左转
        self.send_cmd(0.15, 0.5, 3.0, '测试5: 前进+左转 (0.15, 0.5)')

        self.get_logger().info('')
        self.get_logger().info('=' * 60)
        self.get_logger().info('✅ 测试完成!')
        self.get_logger().info('')
        self.get_logger().info('如果测试3/4中车辆原地旋转 → URDF正常, teleop有问题')
        self.get_logger().info('如果测试3/4中车辆前进/后退 → URDF有问题, 差速驱动失效')
        self.get_logger().info('=' * 60)


def main(args=None):
    rclpy.init(args=args)
    node = SteeringTest()
    try:
        node.run_tests()
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == '__main__':
    main()
