#!/usr/bin/env python3
"""
AprilTag 检测与 RViz 标定节点

功能：
- 订阅 RGB 相机图像
- 检测 AprilTag (tag36h11 family, 默认)
- 计算 Tag 相对于相机的位姿
- 发布 TF 变换（camera -> tag）
- 发布 MarkerArray 在 RViz 中实时显示

评分标准 (20分)：正确识别并实时在RViz中标记，标定准确得20分
"""

import rclpy
from rclpy.node import Node
from sensor_msgs.msg import Image, CameraInfo
from visualization_msgs.msg import Marker, MarkerArray
from geometry_msgs.msg import Point, Pose, Quaternion
from std_msgs.msg import ColorRGBA, Header, String
from cv_bridge import CvBridge
from tf2_ros import TransformBroadcaster
from geometry_msgs.msg import TransformStamped

import cv2
import numpy as np


class AprilTagDetector(Node):
    """AprilTag 检测节点"""

    # tag36h11 族中 tag ID 0-4 的标准尺寸
    TAG_SIZE = 0.3  # 米（与 world 文件中定义的尺寸一致）

    # 每个 Tag ID 对应的颜色（用于 RViz 显示区分）
    TAG_COLORS = {
        0: (1.0, 0.2, 0.2, 1.0),   # 红
        1: (0.2, 1.0, 0.2, 1.0),   # 绿
        2: (0.2, 0.2, 1.0, 1.0),   # 蓝
        3: (1.0, 1.0, 0.2, 1.0),   # 黄
        4: (1.0, 0.2, 1.0, 1.0),   # 紫
    }

    # Tag 位置描述
    TAG_DESCRIPTIONS = {
        0: 'Building 01 - 主厂房',
        1: 'Building 02 - 仓库',
        2: 'Building 03 - 加工车间',
        3: 'Building 04 - 原料仓库',
        4: 'Rescue Room - 救援室',
    }

    def __init__(self):
        super().__init__('april_tag_detector')

        # ==================== 参数 ====================
        self.declare_parameter('camera_topic', '/rescue_vehicle/rgb_camera/image_raw')
        self.declare_parameter('camera_info_topic', '/rescue_vehicle/rgb_camera/camera_info')
        self.declare_parameter('tag_family', 'tag36h11')
        self.declare_parameter('tag_size', self.TAG_SIZE)  # 米
        self.declare_parameter('decimate_factor', 2.0)     # 降采样因子（加速检测）
        self.declare_parameter('blur_sigma', 0.0)          # 高斯模糊
        self.declare_parameter('debug_display', False)

        self.camera_topic = self.get_parameter('camera_topic').value
        self.camera_info_topic = self.get_parameter('camera_info_topic').value
        self.tag_family = self.get_parameter('tag_family').value
        self.tag_size = self.get_parameter('tag_size').value
        self.decimate = self.get_parameter('decimate_factor').value
        self.blur = self.get_parameter('blur_sigma').value
        self.debug_display = self.get_parameter('debug_display').value

        # ==================== CV Bridge ====================
        self.bridge = CvBridge()

        # ==================== 初始化 AprilTag 检测器 ====================
        self.detector = None
        self.init_detector()

        # ==================== 相机内参（默认值，会被 camera_info 更新） ====================
        self.camera_matrix = None
        self.dist_coeffs = None
        self.fx = 640.0  # 默认焦距（若未收到 camera_info）
        self.fy = 640.0
        self.cx = 320.0
        self.cy = 240.0

        # ==================== TF 广播器 ====================
        self.tf_broadcaster = TransformBroadcaster(self)

        # ==================== 状态 ====================
        self.detected_tags = {}  # {tag_id: (pose, timestamp)}

        # ==================== 订阅者 ====================
        self.image_sub = self.create_subscription(
            Image, self.camera_topic, self.image_callback, 10
        )
        self.camera_info_sub = self.create_subscription(
            CameraInfo, self.camera_info_topic, self.camera_info_callback, 10
        )

        # ==================== 发布者 ====================
        self.marker_pub = self.create_publisher(
            MarkerArray, '/apriltag/markers', 10
        )
        self.debug_image_pub = self.create_publisher(
            Image, '/apriltag/debug_image', 10
        )
        # 发布标签ID给 mission_controller
        self.tag_pub = self.create_publisher(
            String, '/competition/tag_detected', 10
        )

        self.get_logger().info('🏷️  AprilTag 检测节点已启动')
        self.get_logger().info(f'   标签族: {self.tag_family}')
        self.get_logger().info(f'   标签尺寸: {self.tag_size}m')
        self.get_logger().info(f'   订阅话题: {self.camera_topic}')

    def init_detector(self):
        """初始化 AprilTag 检测器"""
        try:
            import apriltag
            # 创建检测器选项 - 兼容新旧版本 apriltag
            opts = {'families': self.tag_family, 'refine_edges': True,
                    'refine_decode': True, 'refine_pose': True}
            try:
                options = apriltag.DetectorOptions(**opts, quad_decimate=float(self.decimate))
            except TypeError:
                try:
                    options = apriltag.DetectorOptions(**opts, decimate=float(self.decimate))
                except TypeError:
                    options = apriltag.DetectorOptions(**opts)
            self.detector = apriltag.Detector(options)
            self.get_logger().info('✅ 使用 apriltag 库')

        except ImportError:
            self.get_logger().warn('⚠️  apriltag 库未安装，尝试使用 OpenCV Aruco...')
            try:
                # 使用 OpenCV 的 Aruco 模块作为替代
                aruco_dict = cv2.aruco.getPredefinedDictionary(cv2.aruco.DICT_APRILTAG_36h11)
                aruco_params = cv2.aruco.DetectorParameters()
                self.detector = cv2.aruco.ArucoDetector(aruco_dict, aruco_params)
                self.get_logger().info('✅ 使用 OpenCV Aruco 检测器')
                self.use_opencv = True
                return
            except Exception:
                self.get_logger().error('❌ OpenCV Aruco 也不可用，无法检测 AprilTag')
                self.detector = None
                self.use_opencv = False
                return

        self.use_opencv = False

    def camera_info_callback(self, msg: CameraInfo):
        """处理相机内参"""
        self.fx = msg.k[0]
        self.fy = msg.k[4]
        self.cx = msg.k[2]
        self.cy = msg.k[5]

        self.camera_matrix = np.array(msg.k).reshape(3, 3)
        self.dist_coeffs = np.array(msg.d)

        # 收到相机内参后取消订阅（参数不会变）
        self.destroy_subscription(self.camera_info_sub)

    def image_callback(self, msg: Image):
        """图像回调"""
        try:
            cv_image = self.bridge.imgmsg_to_cv2(msg, desired_encoding='bgr8')
            gray = cv2.cvtColor(cv_image, cv2.COLOR_BGR2GRAY)
        except Exception as e:
            self.get_logger().error(f'图像转换失败: {e}')
            return

        if self.detector is None:
            return

        # 检测 AprilTag
        if self.use_opencv:
            detections = self.detect_opencv(gray)
        else:
            detections = self.detect_apriltag(gray)

        # 处理检测结果
        markers = []
        for detection in detections:
            tag_id, corners, pose_R, pose_t = detection

            # 发布 TF
            self.publish_tag_tf(tag_id, pose_R, pose_t, msg.header.stamp)

            # 创建 RViz Marker
            marker = self.create_tag_marker(tag_id, pose_R, pose_t, msg.header)
            markers.append(marker)

            # 在图像上绘制
            self.draw_tag(cv_image, corners, tag_id)

            # 记录检测
            self.detected_tags[tag_id] = (pose_R, pose_t, msg.header.stamp)

        # 发布 MarkerArray
        marker_array = MarkerArray()
        marker_array.markers = markers
        self.marker_pub.publish(marker_array)

        # 调试显示
        if self.debug_display:
            self.show_debug(cv_image)

        # 发布调试图像
        debug_msg = self.bridge.cv2_to_imgmsg(cv_image, encoding='bgr8')
        debug_msg.header = msg.header
        self.debug_image_pub.publish(debug_msg)

    def detect_apriltag(self, gray: np.ndarray) -> list:
        """使用 apriltag 库检测"""
        try:
            raw_detections = self.detector.detect(gray)
        except Exception as e:
            self.get_logger().error(f'检测失败: {e}')
            return []

        results = []
        for det in raw_detections:
            tag_id = det.tag_id
            # corners: 4x2 数组，顺序: (左下, 右下, 右上, 左上)
            corners = det.corners.astype(int)

            # 通过 solvePnP 估计位姿
            pose_R, pose_t = self.estimate_pose_opencv(corners)

            results.append((tag_id, corners, pose_R, pose_t))

        return results

    def detect_opencv(self, gray: np.ndarray) -> list:
        """使用 OpenCV Aruco 检测"""
        corners_list, ids, _ = self.detector.detectMarkers(gray)

        results = []
        if ids is not None:
            for i, tag_id in enumerate(ids.flatten()):
                corners = corners_list[i][0].astype(int)
                pose_R, pose_t = self.estimate_pose_opencv(corners)
                results.append((int(tag_id), corners, pose_R, pose_t))

        return results

    def estimate_pose_opencv(self, corners: np.ndarray):
        """
        使用 solvePnP 估计 AprilTag 位姿

        参数:
            corners: 4个角点 (像素坐标)
        返回:
            R: 旋转矩阵 (3x3)
            t: 平移向量 (3x1)
        """
        # 世界坐标系中的 Tag 角点 (假设 Tag 中心在原点)
        half = self.tag_size / 2.0
        world_points = np.array([
            [-half, -half, 0],  # 左下
            [ half, -half, 0],  # 右下
            [ half,  half, 0],  # 右上
            [-half,  half, 0],  # 左上
        ], dtype=np.float32)

        corners_f = corners.astype(np.float32)

        # 相机内参矩阵
        K = np.array([
            [self.fx, 0, self.cx],
            [0, self.fy, self.cy],
            [0, 0, 1]
        ], dtype=np.float32)

        dist = np.zeros((4, 1), dtype=np.float32)

        # PnP 求解
        success, rvec, tvec = cv2.solvePnP(
            world_points, corners_f, K, dist,
            flags=cv2.SOLVEPNP_IPPE_SQUARE
        )

        if not success:
            return np.eye(3), np.zeros((3, 1))

        # 旋转向量 -> 旋转矩阵
        R, _ = cv2.Rodrigues(rvec)

        return R, tvec

    def publish_tag_tf(self, tag_id: int, R: np.ndarray, t: np.ndarray, stamp):
        """发布 Tag 相对于相机的 TF 变换"""
        t_tag = TransformStamped()
        t_tag.header.stamp = stamp
        t_tag.header.frame_id = 'camera_link'
        t_tag.child_frame_id = f'apriltag_{tag_id}'

        # 平移
        t_tag.transform.translation.x = float(t[0])
        t_tag.transform.translation.y = float(t[1])
        t_tag.transform.translation.z = float(t[2])

        # 旋转（旋转矩阵 -> 四元数）
        q = self.rotation_matrix_to_quaternion(R)
        t_tag.transform.rotation.x = q[0]
        t_tag.transform.rotation.y = q[1]
        t_tag.transform.rotation.z = q[2]
        t_tag.transform.rotation.w = q[3]

        self.tf_broadcaster.sendTransform(t_tag)

    def create_tag_marker(self, tag_id: int, R: np.ndarray, t: np.ndarray,
                          header: Header) -> Marker:
        """创建 RViz Marker"""
        marker = Marker()
        marker.header = header
        marker.header.frame_id = 'camera_link'
        marker.ns = 'apriltag'
        marker.id = tag_id
        marker.type = Marker.CUBE
        marker.action = Marker.ADD

        # 位姿
        marker.pose.position.x = float(t[0])
        marker.pose.position.y = float(t[1])
        marker.pose.position.z = float(t[2])

        q = self.rotation_matrix_to_quaternion(R)
        marker.pose.orientation.x = q[0]
        marker.pose.orientation.y = q[1]
        marker.pose.orientation.z = q[2]
        marker.pose.orientation.w = q[3]

        # 尺寸
        marker.scale.x = self.tag_size
        marker.scale.y = self.tag_size
        marker.scale.z = 0.01

        # 颜色
        color = self.TAG_COLORS.get(tag_id, (1.0, 1.0, 1.0, 0.8))
        marker.color = ColorRGBA(r=color[0], g=color[1], b=color[2], a=color[3])

        # 文字标签
        marker.text = f'Tag {tag_id}: {self.TAG_DESCRIPTIONS.get(tag_id, "Unknown")}'

        # 终端打印检测信息
        if tag_id not in [k for k in self.detected_tags]:
            self.get_logger().info('=' * 50)
            self.get_logger().info(f'  🏷️  检测到 AprilTag ID: {tag_id}')
            self.get_logger().info(f'     位置: {self.TAG_DESCRIPTIONS.get(tag_id, "未知")}')
            self.get_logger().info(f'     位姿: [{t[0][0]:.2f}, {t[1][0]:.2f}, {t[2][0]:.2f}]m')
            self.get_logger().info('=' * 50)
            # 发布给 mission_controller
            tag_msg = String()
            tag_msg.data = str(tag_id)
            self.tag_pub.publish(tag_msg)

        return marker

    def rotation_matrix_to_quaternion(self, R: np.ndarray) -> tuple:
        """旋转矩阵 -> 四元数 (x, y, z, w)"""
        # 确保 R 是 3x3
        R = R.reshape(3, 3)

        trace = np.trace(R)
        if trace > 0:
            s = 0.5 / np.sqrt(trace + 1.0)
            w = 0.25 / s
            x = (R[2, 1] - R[1, 2]) * s
            y = (R[0, 2] - R[2, 0]) * s
            z = (R[1, 0] - R[0, 1]) * s
        elif R[0, 0] > R[1, 1] and R[0, 0] > R[2, 2]:
            s = 2.0 * np.sqrt(1.0 + R[0, 0] - R[1, 1] - R[2, 2])
            w = (R[2, 1] - R[1, 2]) / s
            x = 0.25 * s
            y = (R[0, 1] + R[1, 0]) / s
            z = (R[0, 2] + R[2, 0]) / s
        elif R[1, 1] > R[2, 2]:
            s = 2.0 * np.sqrt(1.0 + R[1, 1] - R[0, 0] - R[2, 2])
            w = (R[0, 2] - R[2, 0]) / s
            x = (R[0, 1] + R[1, 0]) / s
            y = 0.25 * s
            z = (R[1, 2] + R[2, 1]) / s
        else:
            s = 2.0 * np.sqrt(1.0 + R[2, 2] - R[0, 0] - R[1, 1])
            w = (R[1, 0] - R[0, 1]) / s
            x = (R[0, 2] + R[2, 0]) / s
            y = (R[1, 2] + R[2, 1]) / s
            z = 0.25 * s

        return (x, y, z, w)

    def draw_tag(self, image: np.ndarray, corners: np.ndarray, tag_id: int):
        """在图像上绘制检测到的 Tag"""
        corners_i = corners.reshape(-1, 2)
        # 绘制边框
        cv2.polylines(image, [corners_i], True, (0, 255, 0), 2)
        # 绘制 ID
        cx, cy = corners_i[0]
        cv2.putText(image, f'Tag {tag_id}', (int(cx), int(cy) - 10),
                    cv2.FONT_HERSHEY_SIMPLEX, 0.6, (0, 255, 255), 2)

    def show_debug(self, image: np.ndarray):
        """显示调试窗口"""
        status = f'Detected: {len(self.detected_tags)} tags'
        cv2.putText(image, status, (10, 30),
                    cv2.FONT_HERSHEY_SIMPLEX, 0.8, (0, 255, 0), 2)
        cv2.imshow('AprilTag Detector - Debug', image)
        cv2.waitKey(1)


def main(args=None):
    rclpy.init(args=args)
    node = AprilTagDetector()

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
