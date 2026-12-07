"""Node serial bridge IMU: membaca frame BNO055 dari ESP32 via USB Serial dan menerbitkan sensor_msgs/Imu."""

import math
import os
import time

import rclpy
import serial
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node
from sensor_msgs.msg import Imu


class ImuBridgeNode(Node):
    """Jembatan non-blocking ESP32 BNO055 -> topik ROS 2 /imu/data."""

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
        self.timer = self.create_timer(0.01, self.timer_callback)  # 100 Hz poll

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
        except OSError as e:
            self.get_logger().warn(f"Belum dapat membuka port IMU {chosen}: {e}")
            self._serial = None

    def timer_callback(self):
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
                self._process_line(line)
        except OSError:
            self.get_logger().warn(f"Koneksi serial IMU ({self.port}) terputus.")
            try:
                self._serial.close()
            except Exception:
                pass
            self._serial = None

    def _process_line(self, line: str):
        """Memvalidasi frame serial BNO055 (`I,...`) dan menerbitkan `sensor_msgs/Imu`.

        Frame dengan norma quaternion `< 1e-4` dibuang demi mencegah orientasi NaN/invalid
        masuk ke fusi odometri; quaternion yang lolos dinormalisasi ke panjang satuan.
        Satuan keluaran: `angular_velocity` [rad/s], `linear_acceleration` [m/s^2].
        """
        if line.startswith("S,"):
            self.get_logger().info(f"[ESP32-IMU] {line[2:]}")
            return

        if not line.startswith("I,"):
            return

        fields = line.split(",")
        if len(fields) < 11:
            return

        try:
            qx = float(fields[1])
            qy = float(fields[2])
            qz = float(fields[3])
            qw = float(fields[4])
            gx = float(fields[5])
            gy = float(fields[6])
            gz = float(fields[7])
            ax = float(fields[8])
            ay = float(fields[9])
            az = float(fields[10])
        except ValueError:
            return

        norm = math.sqrt(qx * qx + qy * qy + qz * qz + qw * qw)
        if norm < 1e-4:
            return
        qx, qy, qz, qw = qx / norm, qy / norm, qz / norm, qw / norm

        msg = Imu()
        msg.header.stamp = self.get_clock().now().to_msg()
        msg.header.frame_id = self.frame_id

        msg.orientation.x = qx
        msg.orientation.y = qy
        msg.orientation.z = qz
        msg.orientation.w = qw
        msg.orientation_covariance = [
            0.001,
            0.0,
            0.0,
            0.0,
            0.001,
            0.0,
            0.0,
            0.0,
            0.001,
        ]

        msg.angular_velocity.x = gx
        msg.angular_velocity.y = gy
        msg.angular_velocity.z = gz
        msg.angular_velocity_covariance = [
            0.002,
            0.0,
            0.0,
            0.0,
            0.002,
            0.0,
            0.0,
            0.0,
            0.002,
        ]

        msg.linear_acceleration.x = ax
        msg.linear_acceleration.y = ay
        msg.linear_acceleration.z = az
        msg.linear_acceleration_covariance = [
            0.04,
            0.0,
            0.0,
            0.0,
            0.04,
            0.0,
            0.0,
            0.0,
            0.04,
        ]

        self.imu_pub.publish(msg)

        if not self._first_sample_logged:
            self._first_sample_logged = True
            cal_info = ""
            if len(fields) >= 14:
                cal_info = f" (cal sys={fields[11]} gyro={fields[12]} acc={fields[13]})"
            self.get_logger().info(f"Aliran data BNO055 aktif!{cal_info}")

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
