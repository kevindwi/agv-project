"""Node multiplexer /cmd_vel: gerbang tunggal pengatur izin gerak, batas kecepatan, dan watchdog."""

import time

import rclpy
from geometry_msgs.msg import Twist
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node
from std_msgs.msg import Float32, Int32, String

VALID_MODES = ("IDLE", "AUTO", "MANUAL_JOY", "MANUAL_WEB", "ESTOP")


class CmdVelMuxNode(Node):
    """Meneruskan hanya sumber /cmd_vel sesuai /agv/control_mode dengan batas kecepatan & watchdog."""

    def __init__(self):
        super().__init__("cmd_vel_mux_node")

        self.declare_parameter("output_topic", "/cmd_vel")
        self.declare_parameter("auto_topic", "/cmd_vel_auto")
        self.declare_parameter("joy_topic", "/cmd_vel_joy")
        self.declare_parameter("web_topic", "/cmd_vel_web")
        self.declare_parameter("mode_topic", "/agv/control_mode")
        self.declare_parameter("max_speed_topic", "/agv/max_speed")
        self.declare_parameter("failsafe_topic", "/agv/failsafe_timeout_ms")
        self.declare_parameter("initial_mode", "IDLE")
        self.declare_parameter("max_linear_speed", 0.30)
        self.declare_parameter("failsafe_timeout_ms", 800)

        output_topic = str(self.get_parameter("output_topic").value)
        auto_topic = str(self.get_parameter("auto_topic").value)
        joy_topic = str(self.get_parameter("joy_topic").value)
        web_topic = str(self.get_parameter("web_topic").value)
        mode_topic = str(self.get_parameter("mode_topic").value)
        max_speed_topic = str(self.get_parameter("max_speed_topic").value)
        failsafe_topic = str(self.get_parameter("failsafe_topic").value)
        initial_mode = str(self.get_parameter("initial_mode").value).strip().upper()

        self.mode = initial_mode if initial_mode in VALID_MODES else "IDLE"
        self.max_linear_speed = max(
            0.05, float(self.get_parameter("max_linear_speed").value)
        )
        self.failsafe_timeout_sec = (
            max(100, int(self.get_parameter("failsafe_timeout_ms").value)) / 1000.0
        )
        self._last_manual_cmd_ts = 0.0
        self._manual_moving = False

        self.cmd_vel_pub = self.create_publisher(Twist, output_topic, 10)

        self.create_subscription(String, mode_topic, self.mode_callback, 10)
        self.create_subscription(Float32, max_speed_topic, self.max_speed_callback, 10)
        self.create_subscription(Int32, failsafe_topic, self.failsafe_callback, 10)
        self.create_subscription(Twist, auto_topic, self.auto_callback, 10)
        self.create_subscription(Twist, joy_topic, self.joy_callback, 10)
        self.create_subscription(Twist, web_topic, self.web_callback, 10)

        self.watchdog_timer = self.create_timer(0.05, self._watchdog_tick)

        self.get_logger().info(
            f"CmdVelMuxNode aktif (mode: {self.mode}, max_speed: {self.max_linear_speed:.2f} m/s) | "
            f"[{auto_topic}, {joy_topic}, {web_topic}] -> {output_topic}"
        )

    def _publish_clamped(self, msg: Twist, is_manual: bool = False):
        """Menerbitkan Twist ke /cmd_vel dengan batas kecepatan linier & pembaruan watchdog.

        Kecepatan `linear.x` [m/s] dibatasi pada `[-max_linear_speed, +max_linear_speed]`
        (`+` maju, `-` mundur), sementara `angular.z` [rad/s] (`+` CCW/kiri, `-` CW/kanan)
        diteruskan langsung. Jika `is_manual=True`, timer watchdog diperbarui dan status
        `_manual_moving` diaktifkan bila `|linear.x| > 1e-4` atau `|angular.z| > 1e-4`.
        """
        out = Twist()
        out.linear.x = max(
            -self.max_linear_speed, min(self.max_linear_speed, float(msg.linear.x))
        )
        out.linear.y = float(msg.linear.y)
        out.linear.z = float(msg.linear.z)
        out.angular.x = float(msg.angular.x)
        out.angular.y = float(msg.angular.y)
        out.angular.z = float(msg.angular.z)
        self.cmd_vel_pub.publish(out)
        if is_manual:
            self._last_manual_cmd_ts = time.monotonic()
            self._manual_moving = (
                abs(out.linear.x) > 1e-4 or abs(out.angular.z) > 1e-4
            )

    def _watchdog_tick(self):
        """Watchdog failsafe mode manual (20 Hz): hentikan robot jika sinyal kontrol putus.

        Saat mode `MANUAL_JOY` atau `MANUAL_WEB` sedang bergerak (`_manual_moving=True`)
        dan tidak ada perintah baru melebihi `failsafe_timeout_sec` (default 0.8 s),
        segera menerbitkan `Twist()` nol untuk menghentikan aktuator.
        """
        if self.mode not in ("MANUAL_JOY", "MANUAL_WEB") or not self._manual_moving:
            return
        if (time.monotonic() - self._last_manual_cmd_ts) > self.failsafe_timeout_sec:
            self._manual_moving = False
            self.cmd_vel_pub.publish(Twist())

    def max_speed_callback(self, msg: Float32):
        """Memperbarui batas kecepatan linier maksimum [m/s] (ter-clamp 0.05..3.0 m/s)."""
        val = max(0.05, min(3.0, float(msg.data)))
        if abs(val - self.max_linear_speed) > 1e-3:
            self.max_linear_speed = val
            self.get_logger().info(f"Mux max_linear_speed diperbarui -> {val:.2f} m/s")

    def failsafe_callback(self, msg: Int32):
        """Memperbarui durasi timeout watchdog manual [ms] (ter-clamp 100..5000 ms)."""
        ms = max(100, min(5000, int(msg.data)))
        self.failsafe_timeout_sec = ms / 1000.0

    def mode_callback(self, msg: String):
        """Mengatur gerbang mode kontrol (`IDLE`, `AUTO`, `MANUAL_JOY`, `MANUAL_WEB`, `ESTOP`).

        Setiap perpindahan mode atau penerimaan `ESTOP` segera menerbitkan `Twist()` nol
        dan mereset `_manual_moving` agar tidak ada sisa kecepatan dari sumber sebelumnya.
        """
        next_mode = msg.data.strip().upper()
        if next_mode not in VALID_MODES:
            self.get_logger().warning(f"Mode kontrol tidak dikenal: {msg.data}")
            return

        if next_mode != self.mode:
            prev = self.mode
            self.mode = next_mode
            self._manual_moving = False
            # Selalu kirim stop singkat saat perpindahan mode agar tidak ada kecepatan sisa
            self.cmd_vel_pub.publish(Twist())
            self.get_logger().info(f"Mux mode berubah: {prev} -> {self.mode}")
        elif self.mode == "ESTOP":
            self._manual_moving = False
            self.cmd_vel_pub.publish(Twist())

    def auto_callback(self, msg: Twist):
        if self.mode == "AUTO":
            self._publish_clamped(msg, is_manual=False)

    def joy_callback(self, msg: Twist):
        if self.mode == "MANUAL_JOY":
            self._publish_clamped(msg, is_manual=True)

    def web_callback(self, msg: Twist):
        if self.mode == "MANUAL_WEB":
            self._publish_clamped(msg, is_manual=True)

    def destroy_node(self):
        try:
            self.cmd_vel_pub.publish(Twist())
        except Exception:
            pass
        super().destroy_node()


def main(args=None):
    rclpy.init(args=args)
    node = CmdVelMuxNode()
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
