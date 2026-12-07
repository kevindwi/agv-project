"""Node kamera V4L2 terdedikasi: publikasi sensor_msgs/Image dengan QoS sensor data seragam."""

import cv2
from cv_bridge import CvBridge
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

IMAGE_QOS = QoSProfile(
    history=HistoryPolicy.KEEP_LAST,
    depth=1,
    reliability=ReliabilityPolicy.BEST_EFFORT,
    durability=DurabilityPolicy.VOLATILE,
)


class CameraNode(Node):
    def __init__(self):
        super().__init__("camera_node")

        self.declare_parameter("camera_index", 0)
        self.declare_parameter("frame_width", 320)
        self.declare_parameter("frame_height", 240)
        self.declare_parameter("fps", 30.0)
        self.declare_parameter("pixel_format", "YUYV")
        self.declare_parameter("image_topic", "/camera/image_raw")

        self.camera_index = int(self.get_parameter("camera_index").value)
        self.frame_width = int(self.get_parameter("frame_width").value)
        self.frame_height = int(self.get_parameter("frame_height").value)
        self.fps = max(1.0, float(self.get_parameter("fps").value))
        self.pixel_format = (
            str(self.get_parameter("pixel_format").value).strip().upper()
        )
        image_topic = str(self.get_parameter("image_topic").value)

        self.bridge = CvBridge()
        self.image_pub = self.create_publisher(Image, image_topic, IMAGE_QOS)
        self.capture = None
        self._init_camera()

        self.timer = self.create_timer(1.0 / self.fps, self._capture_frame)
        self.get_logger().info(
            f"CameraNode aktif: index={self.camera_index}, "
            f"{self.frame_width}x{self.frame_height} @ {self.fps:.1f} FPS"
        )

    def _init_camera(self):
        if self.capture is not None and self.capture.isOpened():
            self.capture.release()

        self.capture = cv2.VideoCapture(self.camera_index, cv2.CAP_V4L2)
        if not self.capture.isOpened():
            self.get_logger().warn(
                f"Belum dapat membuka kamera pada index {self.camera_index}."
            )
            return

        if len(self.pixel_format) == 4:
            fourcc = cv2.VideoWriter_fourcc(*self.pixel_format)
            self.capture.set(cv2.CAP_PROP_FOURCC, fourcc)
        self.capture.set(cv2.CAP_PROP_FRAME_WIDTH, self.frame_width)
        self.capture.set(cv2.CAP_PROP_FRAME_HEIGHT, self.frame_height)
        self.capture.set(cv2.CAP_PROP_FPS, self.fps)
        self.capture.set(cv2.CAP_PROP_BUFFERSIZE, 1)

    def _capture_frame(self):
        if self.capture is None or not self.capture.isOpened():
            self._init_camera()
            return

        ret, frame = self.capture.read()
        if not ret or frame is None:
            return

        msg = self.bridge.cv2_to_imgmsg(frame, encoding="bgr8")
        msg.header.stamp = self.get_clock().now().to_msg()
        msg.header.frame_id = "camera_optical_frame"
        self.image_pub.publish(msg)

    def destroy_node(self):
        if self.capture is not None and self.capture.isOpened():
            self.capture.release()
        super().destroy_node()


def main(args=None):
    rclpy.init(args=args)
    node = CameraNode()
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
