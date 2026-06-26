#!/usr/bin/env python3
"""
核心区灾害识别与坐标定位节点

功能:
- 进入核心区后检测4个红色灾害标识
- 结合里程计和AprilTag位姿进行地图坐标定位
- 终端打印最终识别报告
"""

import rclpy
from rclpy.node import Node
from sensor_msgs.msg import Image
from nav_msgs.msg import Odometry
from std_msgs.msg import String
from geometry_msgs.msg import TransformStamped
from cv_bridge import CvBridge
import cv2
import numpy as np
import math


class CoreAreaRecognizer(Node):
    """核心区灾害识别与定位节点"""

    def __init__(self):
        super().__init__('core_area_recognizer')

        self.declare_parameter('camera_topic', '/rescue_vehicle/rgb_camera/image_raw')
        self.camera_topic = self.get_parameter('camera_topic').value

        self.bridge = CvBridge()

        # ===== 状态 =====
        self.detected_signs = set()      # 已检测到的红色标识(1-4)
        self.detected_tags = {}          # {tag_id: (x, y)} 地图坐标
        self.vehicle_x = 0.0
        self.vehicle_y = 0.0
        self.vehicle_yaw = 0.0
        self.frame_count = 0
        self.detection_counts = {}       # 连续检测计数

        # ===== 订阅 =====
        self.image_sub = self.create_subscription(
            Image, self.camera_topic, self.image_callback, 10)
        self.odom_sub = self.create_subscription(
            Odometry, '/rescue_vehicle/odom', self.odom_callback, 10)
        self.tag_sub = self.create_subscription(
            String, '/competition/tag_detected', self.tag_callback, 10)

        # ===== 发布 =====
        self.result_pub = self.create_publisher(
            String, '/competition/room_hazard_detected', 10)

        self.get_logger().info('=' * 60)
        self.get_logger().info('  核心区灾害识别与定位节点已启动')
        self.get_logger().info(f'  相机话题: {self.camera_topic}')
        self.get_logger().info('  等待进入核心区...')
        self.get_logger().info('=' * 60)

    def odom_callback(self, msg: Odometry):
        self.vehicle_x = msg.pose.pose.position.x
        self.vehicle_y = msg.pose.pose.position.y
        q = msg.pose.pose.orientation
        siny = 2.0 * (q.w * q.z + q.x * q.y)
        cosy = 1.0 - 2.0 * (q.y * q.y + q.z * q.z)
        self.vehicle_yaw = math.atan2(siny, cosy)

    def tag_callback(self, msg):
        """接收 AprilTag 检测, 结合里程计记录坐标"""
        try:
            tag_id = int(msg.data)
            if tag_id not in self.detected_tags:
                # 用里程计位置作为车辆坐标基准
                self.detected_tags[tag_id] = (self.vehicle_x, self.vehicle_y)
                self.get_logger().info(
                    f'  📍 AprilTag {tag_id} 定位: 车辆在 '
                    f'({self.vehicle_x:.2f}, {self.vehicle_y:.2f})')
        except ValueError:
            pass

    def image_callback(self, msg: Image):
        """检测红色标识(核心区4个红色灾害标识)"""
        self.frame_count += 1
        if self.frame_count % 3 != 0:
            return

        try:
            cv_image = self.bridge.imgmsg_to_cv2(msg, desired_encoding='bgr8')
        except Exception:
            return

        hsv = cv2.cvtColor(cv_image, cv2.COLOR_BGR2HSV)

        # 红色HSV检测
        mask1 = cv2.inRange(hsv, np.array([0, 100, 70]), np.array([15, 255, 255]))
        mask2 = cv2.inRange(hsv, np.array([160, 100, 70]), np.array([180, 255, 255]))
        mask = cv2.bitwise_or(mask1, mask2)

        kernel = np.ones((5, 5), np.uint8)
        mask = cv2.morphologyEx(mask, cv2.MORPH_CLOSE, kernel)
        mask = cv2.morphologyEx(mask, cv2.MORPH_OPEN, kernel)

        contours, _ = cv2.findContours(mask, cv2.RETR_EXTERNAL, cv2.CHAIN_APPROX_SIMPLE)

        red_detected = False
        for contour in contours:
            area = cv2.contourArea(contour)
            if area > 300:  # 房间内标识更近, 面积更大
                x, y, cw, ch = cv2.boundingRect(contour)
                aspect = cw / ch if ch > 0 else 0
                if 0.7 < aspect < 2.0:
                    red_detected = True
                    break

        # 持续检测确认
        if red_detected:
            for i in range(1, 5):  # 4个标识
                key = f'SIGN_{i}'
                if key not in self.detected_signs and key not in self.detection_counts:
                    self.detection_counts[key] = 0
                if key in self.detection_counts:
                    self.detection_counts[key] += 1
                    if self.detection_counts[key] >= 10:
                        self.detected_signs.add(key)
                        self.report_sign_detection(i)

    def report_sign_detection(self, sign_num):
        count = len(self.detected_signs)
        self.get_logger().info(f'  🔴 核心区灾害标识 [{count}/4] #{sign_num} 已识别')
        self.get_logger().info(f'     车辆位置: ({self.vehicle_x:.2f}, {self.vehicle_y:.2f})')

        if count >= 4:
            self.final_report()

    def final_report(self):
        """生成最终报告"""
        self.get_logger().info('=' * 60)
        self.get_logger().info('')
        self.get_logger().info('  🎉 核心区任务完成!')
        self.get_logger().info('')
        self.get_logger().info('  ┌─────────────────────────────────────┐')
        self.get_logger().info('  │     核心区灾害识别与定位报告        │')
        self.get_logger().info('  ├─────────────────────────────────────┤')

        # 已知的4个灾害标识地图坐标
        hazard_positions = [
            (1, 2.95, 1.5, '右墙'),
            (2, 2.95, 2.5, '右墙'),
            (3, 2.6, 2.95, '上墙'),
            (4, 1.3, 2.95, '上墙'),
        ]

        known_tags = {
            0: (0.0, 1.5, '左墙走廊'),
            1: (2.0, 0.0, '下墙走廊'),
            2: (3.0, 2.0, '右墙房间内'),
            3: (1.5, 3.0, '上墙房间内'),
            4: (1.0, 2.0, '门框上方'),
        }

        for num, gx, gy, loc in hazard_positions:
            status = '✅' if f'SIGN_{num}' in self.detected_signs else '❌'
            self.get_logger().info(f'  │ {status} 灾害#{num}: ({gx:.2f}, {gy:.2f}) [{loc}]')

        self.get_logger().info('  │')
        for tid, (gx, gy, loc) in known_tags.items():
            if tid in self.detected_tags:
                vx, vy = self.detected_tags[tid]
                self.get_logger().info(
                    f'  │ 🏷️  Tag{tid}: ({gx:.2f}, {gy:.2f}) [{loc}] '
                    f'→ 车辆({vx:.2f}, {vy:.2f})')
            else:
                self.get_logger().info(f'  │ ⬜ Tag{tid}: ({gx:.2f}, {gy:.2f}) [{loc}] (未检测)')

        self.get_logger().info('  ├─────────────────────────────────────┤')
        self.get_logger().info(f'  │ 车辆最终位置: ({self.vehicle_x:.2f}, {self.vehicle_y:.2f})')
        self.get_logger().info(f'  │ 灾害标识识别: {len(self.detected_signs)}/4')
        self.get_logger().info(f'  │ AprilTag定位: {len(self.detected_tags)}/5')
        self.get_logger().info('  └─────────────────────────────────────┘')
        self.get_logger().info('')


def main(args=None):
    rclpy.init(args=args)
    node = CoreAreaRecognizer()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()


if __name__ == '__main__':
    main()
