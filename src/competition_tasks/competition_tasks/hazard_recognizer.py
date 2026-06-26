#!/usr/bin/env python3
"""
走廊灾害标识识别节点

功能：
- 订阅 RGB 相机图像
- 通过颜色检测识别5个走廊灾害标识
- 在终端打印识别结果

灾害类型（颜色 → 类别）：
  红色   → 火灾 (FIRE)
  橙色   → 爆炸 (EXPLOSION)
  黄色   → 触电 (ELECTRIC_SHOCK)
  绿色   → 中毒 (TOXIC)
  蓝色   → 坍塌 (COLLAPSE)
"""

import rclpy
from rclpy.node import Node
from sensor_msgs.msg import Image
from std_msgs.msg import String
from cv_bridge import CvBridge
import cv2
import numpy as np


class HazardRecognizer(Node):
    """走廊灾害标识识别节点"""

    # 颜色 → 灾害类别映射
    HAZARD_TYPES = {
        'FIRE': {
            'lower1': np.array([0, 80, 50]),
            'upper1': np.array([15, 255, 255]),
            'lower2': np.array([160, 80, 50]),
            'upper2': np.array([180, 255, 255]),
            'label': '火灾 (FIRE)',
        },
        'EXPLOSION': {
            'lower1': np.array([5, 80, 80]),
            'upper1': np.array([25, 255, 255]),
            'lower2': None,
            'upper2': None,
            'label': '爆炸 (EXPLOSION)',
        },
        'ELECTRIC_SHOCK': {
            'lower1': np.array([20, 80, 80]),
            'upper1': np.array([40, 255, 255]),
            'lower2': None,
            'upper2': None,
            'label': '触电 (ELECTRIC_SHOCK)',
        },
        'TOXIC': {
            'lower1': np.array([35, 60, 40]),
            'upper1': np.array([90, 255, 255]),
            'lower2': None,
            'upper2': None,
            'label': '中毒 (TOXIC)',
        },
        'COLLAPSE': {
            'lower1': np.array([95, 60, 50]),
            'upper1': np.array([135, 255, 255]),
            'lower2': None,
            'upper2': None,
            'label': '坍塌 (COLLAPSE)',
        },
    }

    def __init__(self):
        super().__init__('hazard_recognizer')

        self.declare_parameter('camera_topic', '/rescue_vehicle/rgb_camera/image_raw')
        self.declare_parameter('min_contour_area', 200)
        self.declare_parameter('detection_frames', 5)  # 连续检测帧数确认

        self.camera_topic = self.get_parameter('camera_topic').value
        self.min_area = self.get_parameter('min_contour_area').value
        self.detection_frames = self.get_parameter('detection_frames').value

        self.bridge = CvBridge()

        # 状态跟踪
        self.detected_count = {}      # {type: 连续帧计数}
        self.recognized = set()       # 已确认识别的类型
        self.frame_count = 0

        self.image_sub = self.create_subscription(
            Image, self.camera_topic, self.image_callback, 10
        )

        # 发布识别结果给 mission_controller
        self.result_pub = self.create_publisher(
            String, '/competition/hazard_detected', 10
        )

        self.get_logger().info('=' * 60)
        self.get_logger().info('  走廊灾害标识识别节点已启动')
        self.get_logger().info(f'  相机话题: {self.camera_topic}')
        self.get_logger().info(f'  最小轮廓面积: {self.min_area}')
        self.get_logger().info(f'  确认帧数: {self.detection_frames}')
        self.get_logger().info(f'  目标: 识别5个走廊灾害标识')
        self.get_logger().info('=' * 60)

    def image_callback(self, msg: Image):
        self.frame_count += 1

        # 每3帧处理一次（性能优化）
        if self.frame_count % 3 != 0:
            return

        try:
            cv_image = self.bridge.imgmsg_to_cv2(msg, desired_encoding='bgr8')
        except Exception as e:
            self.get_logger().error(f'图像转换失败: {e}')
            return

        hsv = cv2.cvtColor(cv_image, cv2.COLOR_BGR2HSV)

        frame_detections = []

        for hazard_type, config in self.HAZARD_TYPES.items():
            if hazard_type in self.recognized:
                continue  # 已识别，跳过

            mask = self.create_color_mask(hsv, config)

            # 形态学处理
            kernel = np.ones((5, 5), np.uint8)
            mask = cv2.morphologyEx(mask, cv2.MORPH_CLOSE, kernel)
            mask = cv2.morphologyEx(mask, cv2.MORPH_OPEN, kernel)

            # 查找轮廓
            contours, _ = cv2.findContours(mask, cv2.RETR_EXTERNAL,
                                           cv2.CHAIN_APPROX_SIMPLE)

            for contour in contours:
                area = cv2.contourArea(contour)
                if area < self.min_area:
                    continue

                x, y, cw, ch = cv2.boundingRect(contour)
                aspect_ratio = cw / ch if ch > 0 else 0

                # 灾害标识牌宽高比约 1.5
                if 0.5 < aspect_ratio < 3.0:
                    frame_detections.append(hazard_type)

        # 统计当前帧每种类型是否出现
        found_types = set(frame_detections)

        for htype in found_types:
            if htype not in self.detected_count:
                self.detected_count[htype] = 0
            self.detected_count[htype] += 1

        # 清除未出现的类型计数
        for htype in list(self.detected_count.keys()):
            if htype not in found_types:
                self.detected_count[htype] = max(0, self.detected_count[htype] - 1)

        # 检查是否达到确认阈值
        for htype, count in list(self.detected_count.items()):
            if count >= self.detection_frames and htype not in self.recognized:
                self.recognized.add(htype)
                self.report_detection(htype)

    def create_color_mask(self, hsv, config):
        """创建颜色掩码（红色需要两段HSV）"""
        mask = cv2.inRange(hsv, config['lower1'], config['upper1'])
        if config['lower2'] is not None:
            mask2 = cv2.inRange(hsv, config['lower2'], config['upper2'])
            mask = cv2.bitwise_or(mask, mask2)
        return mask

    def report_detection(self, htype):
        """终端打印识别结果并发布"""
        label = self.HAZARD_TYPES[htype]['label']
        count = len(self.recognized)
        self.get_logger().info('=' * 50)
        self.get_logger().info(f'  [{count}/5] 识别到灾害标识: {label}')
        self.get_logger().info(f'     类别代码: {htype}')
        self.get_logger().info('=' * 50)

        # 发布给 mission_controller
        msg = String()
        msg.data = htype
        self.result_pub.publish(msg)

        if count >= 5:
            self.get_logger().info('=' * 50)
            self.get_logger().info('  走廊5个灾害标识全部识别完成!')
            self.get_logger().info('  可以继续前往核心区入口')
            self.get_logger().info('=' * 50)


def main(args=None):
    rclpy.init(args=args)
    node = HazardRecognizer()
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
