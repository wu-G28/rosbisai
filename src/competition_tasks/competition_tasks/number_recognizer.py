#!/usr/bin/env python3
"""
走廊初级灾害标识识别节点

功能：
- 订阅 RGB 相机图像
- 通过颜色检测识别5个灾害标识
- 在终端打印类别
- 每个正确识别得3分，满分15分，误报/漏报扣3分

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

    # 颜色 → 灾害类别映射 (HSV 范围)
    HAZARD_TYPES = {
        'FIRE': {  # 红色
            'lower1': np.array([0, 120, 70]),
            'upper1': np.array([10, 255, 255]),
            'lower2': np.array([170, 120, 70]),
            'upper2': np.array([180, 255, 255]),
            'label': '火灾 (FIRE)',
        },
        'EXPLOSION': {  # 橙色
            'lower1': np.array([10, 100, 100]),
            'upper1': np.array([25, 255, 255]),
            'lower2': None,
            'upper2': None,
            'label': '爆炸 (EXPLOSION)',
        },
        'ELECTRIC_SHOCK': {  # 黄色
            'lower1': np.array([25, 100, 100]),
            'upper1': np.array([35, 255, 255]),
            'lower2': None,
            'upper2': None,
            'label': '触电 (ELECTRIC_SHOCK)',
        },
        'TOXIC': {  # 绿色
            'lower1': np.array([35, 80, 60]),
            'upper1': np.array([85, 255, 255]),
            'lower2': None,
            'upper2': None,
            'label': '中毒 (TOXIC)',
        },
        'COLLAPSE': {  # 蓝色
            'lower1': np.array([100, 100, 60]),
            'upper1': np.array([130, 255, 255]),
            'lower2': None,
            'upper2': None,
            'label': '坍塌 (COLLAPSE)',
        },
    }

    def __init__(self):
        super().__init__('hazard_recognizer')

        # ==================== 参数 ====================
        self.declare_parameter('camera_topic', '/rescue_vehicle/rgb_camera/image_raw')
        self.declare_parameter('min_contour_area', 300)
        self.declare_parameter('debug_display', False)

        self.camera_topic = self.get_parameter('camera_topic').value
        self.min_area = self.get_parameter('min_contour_area').value
        self.debug_display = self.get_parameter('debug_display').value

        # ==================== CV Bridge ====================
        self.bridge = CvBridge()

        # ==================== 状态 ====================
        self.detected_hazards = {}  # {type: count}
        self.recognized_set = set()  # 已确认识别的灾害类型

        # ==================== 订阅者 ====================
        self.image_sub = self.create_subscription(
            Image, self.camera_topic, self.image_callback, 10
        )

        # ==================== 发布者 ====================
        self.result_pub = self.create_publisher(
            String, '/competition/hazard_detected', 10
        )

        self.get_logger().info('=' * 60)
        self.get_logger().info('🔍 走廊灾害标识识别节点已启动')
        self.get_logger().info(f'   订阅话题: {self.camera_topic}')
        self.get_logger().info(f'   最小轮廓面积: {self.min_area}')
        self.get_logger().info('   目标: 识别5个走廊灾害标识')
        self.get_logger().info('=' * 60)

    def image_callback(self, msg: Image):
        """图像回调"""
        try:
            cv_image = self.bridge.imgmsg_to_cv2(msg, desired_encoding='bgr8')
        except Exception as e:
            self.get_logger().error(f'图像转换失败: {e}')
            return

        h, w = cv_image.shape[:2]
        hsv = cv2.cvtColor(cv_image, cv2.COLOR_BGR2HSV)

        # 对每种灾害类型进行颜色检测
        frame_detections = []

        for hazard_type, config in self.HAZARD_TYPES.items():
            mask = self.create_color_mask(hsv, config)

            # 形态学处理
            kernel = cv2.getStructuringElement(cv2.MORPH_RECT, (5, 5))
            mask = cv2.morphologyEx(mask, cv2.MORPH_CLOSE, kernel)
            mask = cv2.morphologyEx(mask, cv2.MORPH_OPEN, kernel)

            # 查找轮廓
            contours, _ = cv2.findContours(mask, cv2.RETR_EXTERNAL, cv2.CHAIN_APPROX_SIMPLE)

            for contour in contours:
                area = cv2.contourArea(contour)
                if area < self.min_area:
                    continue

                x, y, cw, ch = cv2.boundingRect(contour)
                aspect_ratio = cw / ch if ch > 0 else 0

                # 过滤：宽高比在合理范围（标志牌 ~1.5）
                if 0.8 < aspect_ratio < 2.5:
                    frame_detections.append((hazard_type, area, (x, y, cw, ch)))

        # 去重：同一类型只取面积最大的
        best_per_type = {}
        for htype, area, bbox in frame_detections:
            if htype not in best_per_type or area > best_per_type[htype][0]:
                best_per_type[htype] = (area, bbox)

        # 处理检测结果
        for htype, (area, bbox) in best_per_type.items():
            x, y, cw, ch = bbox
            label = self.HAZARD_TYPES[htype]['label']

            # 更新计数
            if htype not in self.detected_hazards:
                self.detected_hazards[htype] = 0
            self.detected_hazards[htype] += 1

            # 连续检测到足够帧才确认（防误报）
            if self.detected_hazards[htype] >= 10 and htype not in self.recognized_set:
                self.recognized_set.add(htype)
                self.report_detection(htype, label)

            # 绘制检测框
            color_map = {
                'FIRE': (0, 0, 255),
                'EXPLOSION': (0, 140, 255),
                'ELECTRIC_SHOCK': (0, 255, 255),
                'TOXIC': (0, 255, 0),
                'COLLAPSE': (255, 0, 0),
            }
            color = color_map.get(htype, (255, 255, 255))
            cv2.rectangle(cv_image, (x, y), (x + cw, y + ch), color, 2)
            cv2.putText(cv_image, label[:4], (x, y - 8),
                        cv2.FONT_HERSHEY_SIMPLEX, 0.5, color, 2)

        # 显示状态
        status = f'Detected: {len(self.recognized_set)}/5'
        cv2.putText(cv_image, status, (10, 25),
                    cv2.FONT_HERSHEY_SIMPLEX, 0.7, (0, 255, 0), 2)

        y_off = 45
        for htype in sorted(self.recognized_set):
            label = self.HAZARD_TYPES[htype]['label']
            cv2.putText(cv_image, f'  {label} V', (10, y_off),
                        cv2.FONT_HERSHEY_SIMPLEX, 0.45, (0, 255, 0), 1)
            y_off += 18

        if self.debug_display:
            cv2.imshow('Hazard Recognizer', cv_image)
            cv2.waitKey(1)

    def create_color_mask(self, hsv, config):
        """创建颜色掩码（处理红色需要两段HSV）"""
        mask = cv2.inRange(hsv, config['lower1'], config['upper1'])
        if config['lower2'] is not None:
            mask2 = cv2.inRange(hsv, config['lower2'], config['upper2'])
            mask = cv2.bitwise_or(mask, mask2)
        return mask

    def report_detection(self, htype, label):
        """终端打印识别结果"""
        self.get_logger().info('=' * 50)
        self.get_logger().info(f'  ⚠️  识别到灾害标识: [{label}]')
        self.get_logger().info(f'     类别代码: {htype}')
        self.get_logger().info(f'     已识别: {len(self.recognized_set)}/5')
        self.get_logger().info('=' * 50)

        # 发布结果
        msg = String()
        msg.data = htype
        self.result_pub.publish(msg)

        # 全部识别完成
        if len(self.recognized_set) >= 5:
            self.get_logger().info('=' * 50)
            self.get_logger().info('  ✅ 走廊5个灾害标识全部识别完成!')
            self.get_logger().info('=' * 50)


def main(args=None):
    rclpy.init(args=args)
    node = HazardRecognizer()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    except Exception:
        pass
    finally:
        cv2.destroyAllWindows()
        try:
            node.destroy_node()
        except Exception:
            pass


if __name__ == '__main__':
    main()
