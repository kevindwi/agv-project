"""Humble Node persepsi terpadu: 1x decode /camera/image_raw -> /perception/line & /perception/markers."""

import time

import cv2
from cv_bridge import CvBridge
import numpy as np
import rclpy
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node
from rclpy.qos import (
    DurabilityPolicy,
    HistoryPolicy,
    QoSProfile,
    ReliabilityPolicy,
)
from sensor_msgs.msg import Image
from std_msgs.msg import Bool

from agv_interfaces.msg import LineObservation, MarkerObservation
from agv_perception.core.aruco_estimator import ArucoEstimator
from agv_perception.core.line_extractor import LineExtractor

IMAGE_QOS = QoSProfile(
    history=HistoryPolicy.KEEP_LAST,
    depth=1,
    reliability=ReliabilityPolicy.BEST_EFFORT,
    durability=DurabilityPolicy.VOLATILE,
)


class VisionNode(Node):
    def __init__(self):
        super().__init__("vision_node")

        self.declare_parameter("image_topic", "/camera/image_raw")
        self.declare_parameter("line_topic", "/perception/line")
        self.declare_parameter("marker_topic", "/perception/markers")
        self.declare_parameter("wide_roi_topic", "/perception/wide_roi")
        self.declare_parameter("line_debug_topic", "/line_tracker/debug_image")
        self.declare_parameter("aruco_debug_topic", "/aruco/debug_image")
        self.declare_parameter("processing_fps", 20.0)
        self.declare_parameter("debug_publish_rate_hz", 10.0)

        self.declare_parameter("roi_top_ratio", 0.70)
        self.declare_parameter("roi_bottom_ratio", 0.90)
        self.declare_parameter("roi_left_ratio", 0.20)
        self.declare_parameter("roi_right_ratio", 0.80)

        self.declare_parameter("dictionary_id", 0)
        self.declare_parameter("marker_length_m", 0.10)
        self.declare_parameter("camera_matrix", [0.0] * 9)
        self.declare_parameter("distortion_coefficients", [0.0] * 5)

        cv2.setNumThreads(1)
        self.processing_fps = max(
            1.0, float(self.get_parameter("processing_fps").value)
        )
        self.debug_rate = max(
            0.0, float(self.get_parameter("debug_publish_rate_hz").value)
        )
        self.last_process_time = 0.0
        self.last_debug_time = 0.0
        self.wide_roi = False

        self.line_extractor = LineExtractor(
            roi_top_ratio=float(self.get_parameter("roi_top_ratio").value),
            roi_bottom_ratio=float(self.get_parameter("roi_bottom_ratio").value),
            roi_left_ratio=float(self.get_parameter("roi_left_ratio").value),
            roi_right_ratio=float(self.get_parameter("roi_right_ratio").value),
        )
        self.aruco_estimator = ArucoEstimator(
            dictionary_id=int(self.get_parameter("dictionary_id").value),
            marker_length_m=float(self.get_parameter("marker_length_m").value),
            camera_matrix=self._parse_matrix("camera_matrix", (3, 3)),
            distortion_coeffs=self._parse_matrix("distortion_coefficients", (1, 5)),
        )

        self.bridge = CvBridge()
        image_topic = str(self.get_parameter("image_topic").value)
        line_topic = str(self.get_parameter("line_topic").value)
        marker_topic = str(self.get_parameter("marker_topic").value)
        wide_roi_topic = str(self.get_parameter("wide_roi_topic").value)
        line_debug_topic = str(self.get_parameter("line_debug_topic").value)
        aruco_debug_topic = str(self.get_parameter("aruco_debug_topic").value)

        self.line_pub = self.create_publisher(LineObservation, line_topic, 10)
        self.marker_pub = self.create_publisher(MarkerObservation, marker_topic, 10)
        self.line_debug_pub = self.create_publisher(Image, line_debug_topic, 1)
        self.aruco_debug_pub = self.create_publisher(Image, aruco_debug_topic, 1)

        self.create_subscription(Image, image_topic, self._on_image, IMAGE_QOS)
        self.create_subscription(Bool, wide_roi_topic, self._on_wide_roi, 10)
        self.get_logger().info(
            f"VisionNode terpadu aktif: {image_topic} -> ({line_topic}, {marker_topic})"
        )

    def _parse_matrix(self, name: str, shape: tuple):
        val = self.get_parameter(name).value
        if not val or len(val) != shape[0] * shape[1]:
            return None
        arr = np.array(val, dtype=np.float64).reshape(shape)
        return arr if np.any(arr) else None

    def _on_wide_roi(self, msg: Bool):
        self.wide_roi = bool(msg.data)

    def _on_image(self, msg: Image):
        now = time.monotonic()
        if now - self.last_process_time < 1.0 / self.processing_fps:
            return
        self.last_process_time = now

        try:
            frame = self.bridge.imgmsg_to_cv2(msg, desired_encoding="bgr8")
        except Exception as exc:
            self.get_logger().warn(f"Gagal decode frame: {exc}")
            return

        gray = cv2.cvtColor(frame, cv2.COLOR_BGR2GRAY)

        debug_allowed = (
            self.debug_rate > 0.0
            and (now - self.last_debug_time) >= 1.0 / self.debug_rate
        )
        want_line_debug = (
            debug_allowed and self.line_debug_pub.get_subscription_count() > 0
        )
        want_aruco_debug = (
            debug_allowed and self.aruco_debug_pub.get_subscription_count() > 0
        )

        # 1. Ekstraksi garis
        line_res = self.line_extractor.detect(
            frame, gray_frame=gray, wide_roi=self.wide_roi, create_debug=want_line_debug
        )
        line_msg = LineObservation()
        line_msg.header = msg.header
        line_msg.detected = line_res.detected
        line_msg.normalized_error = line_res.normalized_error
        self.line_pub.publish(line_msg)

        # 2. Deteksi ArUco
        markers, aruco_debug = self.aruco_estimator.detect(
            frame, gray_frame=gray, create_debug=want_aruco_debug
        )
        for det in markers:
            m_msg = MarkerObservation()
            m_msg.header = msg.header
            m_msg.id = det.marker_id
            m_msg.distance_m = det.distance_m
            m_msg.lateral_offset_m = det.lateral_offset_m
            m_msg.pose_valid = det.pose_valid
            self.marker_pub.publish(m_msg)

        # 3. Debug images (lazy render hanya bila ada subscriber)
        published_any_debug = False
        if want_line_debug and line_res.debug_image is not None:
            self.line_debug_pub.publish(
                self.bridge.cv2_to_imgmsg(line_res.debug_image, encoding="bgr8")
            )
            published_any_debug = True
        if want_aruco_debug and aruco_debug is not None:
            self.aruco_debug_pub.publish(
                self.bridge.cv2_to_imgmsg(aruco_debug, encoding="bgr8")
            )
            published_any_debug = True
        if published_any_debug:
            self.last_debug_time = now


def main(args=None):
    rclpy.init(args=args)
    node = VisionNode()
    try:
        rclpy.spin(node)
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    finally:
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == "__main__":
    main()
