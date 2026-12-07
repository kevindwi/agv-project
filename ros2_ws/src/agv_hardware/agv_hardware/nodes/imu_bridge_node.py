"""Node serial bridge IMU: membaca BNO055 dari ESP32-S3 -> /imu/data."""

import os
import time

import rclpy
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node
from sensor_msgs.msg import Imu
import serial

from agv_hardware.core.serial_codec import parse_imu_line


class ImuBridgeNode(Node):
    def __init__(self):
        super().__init__("imu_bridge_node")

        self.declare_parameter("serial_port", "/dev/ttyACM0")
        self.declare_parameter("baud_rate", 115200)
        self.declare_parameter("imu_topic", "/imu/data")
        self.declare_parameter("frame_id", "base_link")
        self.declare_parameter("reconnect_interval_sec", 2.0)

        self.port = str(self.get_parameter("serial_port").value)
        self.baud_rate = int(self.get_parameter("baud_rate").value)
        imu_topic = str(self.get_parameter("imu_topic").value)
        self.frame_id = str(self.get_parameter("frame_id").value)
        self.reconnect_interval = max(
            0.5, float(self.get_parameter("reconnect_interval_sec").value)
        )

        self._serial = None
        self._rx_buffer = b""
        self._last_connect_attempt = 0.0
        self._first_sample_logged = False

        self.imu_pub = self.create_publisher(Imu, imu_topic, 20)
        self.timer = self.create_timer(0.01, self._poll_serial)
        self._connect_serial()

    def _connect_serial(self):
        self._last_connect_attempt = time.monotonic()
        candidates = [self.port]
        for fallback in ("/dev/ttyACM0", "/dev/ttyACM1", "/dev/ttyUSB1"):
            if fallback not in candidates:
                candidates.append(fallback)

        chosen = next((p for p in candidates if os.path.exists(p)), self.port)
        try:
            self._serial = serial.Serial(chosen, self.baud_rate, timeout=0)
            self._rx_buffer = b""
            self.get_logger().info(
                f"Terhubung ke ESP32-S3 IMU pada {chosen} @ {self.baud_rate}"
            )
        except OSError as exc:
            self.get_logger().warn(f"Belum dapat membuka port IMU {chosen}: {exc}")
            self._serial = None

    def _poll_serial(self):
        now = time.monotonic()
        if self._serial is None or not self._serial.is_open:
            if now - self._last_connect_attempt >= self.reconnect_interval:
                self._connect_serial()
            return

        try:
            waiting = self._serial.in_waiting
            if waiting <= 0:
                return
            self._rx_buffer += self._serial.read(waiting)
            while b"\n" in self._rx_buffer:
                raw_line, self._rx_buffer = self._rx_buffer.split(b"\n", 1)
                line = raw_line.decode("ascii", errors="ignore").strip()
                if not line:
                    continue
                if line.startswith("S,"):
                    self.get_logger().info(f"[ESP32-IMU] {line[2:]}")
                    continue
                sample = parse_imu_line(line)
                if sample is not None:
                    self._publish_sample(sample)
        except OSError:
            self.get_logger().warn(f"Koneksi serial IMU ({self.port}) terputus.")
            try:
                self._serial.close()
            except Exception:
                pass
            self._serial = None
            self._rx_buffer = b""

    def _publish_sample(self, sample):
        msg = Imu()
        msg.header.stamp = self.get_clock().now().to_msg()
        msg.header.frame_id = self.frame_id
        msg.orientation.x = sample.qx
        msg.orientation.y = sample.qy
        msg.orientation.z = sample.qz
        msg.orientation.w = sample.qw
        msg.orientation_covariance = [0.001, 0.0, 0.0, 0.0, 0.001, 0.0, 0.0, 0.0, 0.001]
        msg.angular_velocity.x = sample.gx
        msg.angular_velocity.y = sample.gy
        msg.angular_velocity.z = sample.gz
        msg.angular_velocity_covariance = [
            0.002, 0.0, 0.0, 0.0, 0.002, 0.0, 0.0, 0.0, 0.002
        ]
        msg.linear_acceleration.x = sample.ax
        msg.linear_acceleration.y = sample.ay
        msg.linear_acceleration.z = sample.az
        msg.linear_acceleration_covariance = [
            0.04, 0.0, 0.0, 0.0, 0.04, 0.0, 0.0, 0.0, 0.04
        ]
        self.imu_pub.publish(msg)

        if not self._first_sample_logged:
            self._first_sample_logged = True
            cal = (
                f" (cal sys={sample.cal_sys} gyro={sample.cal_gyro} acc={sample.cal_accel})"
                if sample.cal_sys is not None
                else ""
            )
            self.get_logger().info(f"Aliran data BNO055 aktif!{cal}")

    def destroy_node(self):
        if self._serial and self._serial.is_open:
            try:
                self._serial.close()
            except Exception:
                pass
        super().destroy_node()


def main(args=None):
    rclpy.init(args=args)
    node = ImuBridgeNode()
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
