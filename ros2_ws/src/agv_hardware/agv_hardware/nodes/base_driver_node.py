"""Node driver base UART: jembatan non-blocking /cmd_vel <-> Arduino Mega 2560 dengan auto-reconnect."""

import time

from geometry_msgs.msg import Twist
import rclpy
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node
import serial
from std_msgs.msg import Int64MultiArray

from agv_hardware.core.serial_codec import encode_cmd_vel, parse_encoder_line


class BaseDriverNode(Node):
    def __init__(self):
        super().__init__("base_driver_node")

        self.declare_parameter("serial_port", "/dev/ttyUSB0")
        self.declare_parameter("baud_rate", 115200)
        self.declare_parameter("cmd_vel_topic", "/cmd_vel")
        self.declare_parameter("encoder_topic", "/agv/encoder_delta")
        self.declare_parameter("idle_heartbeat_timeout_sec", 0.25)
        self.declare_parameter("idle_heartbeat_period_sec", 0.15)
        self.declare_parameter("reconnect_interval_sec", 2.0)

        self.port = str(self.get_parameter("serial_port").value)
        self.baud_rate = int(self.get_parameter("baud_rate").value)
        cmd_vel_topic = str(self.get_parameter("cmd_vel_topic").value)
        encoder_topic = str(self.get_parameter("encoder_topic").value)
        self.idle_timeout = float(
            self.get_parameter("idle_heartbeat_timeout_sec").value
        )
        self.idle_period = float(
            self.get_parameter("idle_heartbeat_period_sec").value
        )
        self.reconnect_interval = max(
            0.5, float(self.get_parameter("reconnect_interval_sec").value)
        )

        self._serial = None
        self._rx_buffer = b""
        self._last_cmd_time = 0.0
        self._last_idle_heartbeat = 0.0
        self._last_connect_attempt = 0.0

        self.encoder_pub = self.create_publisher(Int64MultiArray, encoder_topic, 10)
        self.create_subscription(Twist, cmd_vel_topic, self._on_cmd_vel, 10)
        self.timer = self.create_timer(0.02, self._poll_serial)

        self._connect_serial()

    def _connect_serial(self):
        self._last_connect_attempt = time.monotonic()
        try:
            self._serial = serial.Serial(self.port, self.baud_rate, timeout=0)
            self._rx_buffer = b""
            self.get_logger().info(
                f"Terhubung ke Arduino Mega pada {self.port} @ {self.baud_rate}"
            )
        except OSError as exc:
            self.get_logger().warn(f"Belum dapat membuka port Mega {self.port}: {exc}")
            self._serial = None

    def _close_serial(self):
        if self._serial is not None:
            try:
                self._serial.close()
            except Exception:
                pass
            self._serial = None
        self._rx_buffer = b""

    def _send_command(self, linear_x: float, angular_z: float):
        if self._serial is None or not self._serial.is_open:
            return
        try:
            self._serial.write(encode_cmd_vel(linear_x, angular_z))
        except OSError as exc:
            self.get_logger().warn(f"Gagal menulis serial Mega: {exc}")
            self._close_serial()

    def _on_cmd_vel(self, msg: Twist):
        self._last_cmd_time = time.monotonic()
        self._send_command(msg.linear.x, msg.angular.z)

    def _poll_serial(self):
        now = time.monotonic()

        if self._serial is None or not self._serial.is_open:
            if now - self._last_connect_attempt >= self.reconnect_interval:
                self._connect_serial()
            return

        if now - self._last_cmd_time > self.idle_timeout:
            if now - self._last_idle_heartbeat >= self.idle_period:
                self._last_idle_heartbeat = now
                self._send_command(0.0, 0.0)

        try:
            waiting = self._serial.in_waiting
            if waiting <= 0:
                return
            self._rx_buffer += self._serial.read(waiting)
            while b"\n" in self._rx_buffer:
                raw_line, self._rx_buffer = self._rx_buffer.split(b"\n", 1)
                parsed = parse_encoder_line(raw_line.decode("ascii", errors="ignore"))
                if parsed is not None:
                    msg = Int64MultiArray()
                    msg.data = [parsed[0], parsed[1]]
                    self.encoder_pub.publish(msg)
        except OSError:
            self.get_logger().warn("Koneksi serial Arduino Mega terputus; mencoba reconnect...")
            self._close_serial()

    def destroy_node(self):
        self._send_command(0.0, 0.0)
        self._close_serial()
        super().destroy_node()


def main(args=None):
    rclpy.init(args=args)
    node = BaseDriverNode()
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
