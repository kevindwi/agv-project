"""Node teleop joystick Rexus Asta GX150 V2 (aktif otomatis bila backend IoT Dashboard tidak berjalan)."""

import math
import time

from geometry_msgs.msg import Twist
import rclpy
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node
from sensor_msgs.msg import Joy
from std_msgs.msg import String


def _ramp(current: float, target: float, max_step: float) -> float:
    """Membatasi laju perubahan kecepatan per siklus (slew-rate limiter) agar gerak halus."""
    diff = target - current
    if abs(diff) <= max_step:
        return target
    return current + math.copysign(max_step, diff)


class JoyTeleopNode(Node):
    """Fallback kontrol manual /joy -> /cmd_vel jika agv_dashboard_bridge tidak aktif."""

    # Mapping standar XInput Linux (Rexus Asta GX150 V2 dongle 2.4 GHz)
    BTN_B_ESTOP = 1
    BTN_X_RELEASE = 2
    BTN_LB_NORMAL = 4
    BTN_RB_TURBO = 5
    BTN_BACK_IDLE = 6
    BTN_START_MANUAL = 7

    AXIS_ANGULAR = 0  # Left Stick Horizontal (+kiri, -kanan)
    AXIS_LINEAR = 1   # Left Stick Vertical (+maju, -mundur)
    AXIS_DPAD_X = 6
    AXIS_DPAD_Y = 7

    def __init__(self):
        super().__init__("joy_teleop_node")

        self.declare_parameter("joy_topic", "/joy")
        self.declare_parameter("cmd_vel_topic", "/cmd_vel")
        self.declare_parameter("mission_control_topic", "/mission/control")
        self.declare_parameter("max_linear_speed", 0.30)
        self.declare_parameter("normal_speed_ratio", 0.65)
        self.declare_parameter("max_angular_speed", 1.20)

        joy_topic = str(self.get_parameter("joy_topic").value)
        cmd_vel_topic = str(self.get_parameter("cmd_vel_topic").value)
        mission_ctrl_topic = str(self.get_parameter("mission_control_topic").value)

        self.max_linear = float(self.get_parameter("max_linear_speed").value)
        self.normal_ratio = float(self.get_parameter("normal_speed_ratio").value)
        self.max_angular = float(self.get_parameter("max_angular_speed").value)

        self.manual_enabled = False
        self.estop = False
        self.deadman_active = False
        self.prev_buttons: list[int] = []

        self.target_lin = 0.0
        self.target_ang = 0.0
        self.current_lin = 0.0
        self.current_ang = 0.0
        self.last_joy_time = 0.0
        self.last_tick = time.monotonic()
        self._dashboard_active = False
        self._last_graph_check = 0.0

        self.cmd_pub = self.create_publisher(Twist, cmd_vel_topic, 10)
        self.ctrl_pub = self.create_publisher(String, mission_ctrl_topic, 10)
        self.create_subscription(Joy, joy_topic, self.joy_callback, 10)
        self.timer = self.create_timer(0.05, self.control_loop)

        self.get_logger().info(
            "JoyTeleopNode siap (LB=Normal, RB=Turbo, Start=Manual, Back=Idle, B=E-Stop, X=Reset)."
        )

    def _is_dashboard_running(self) -> bool:
        now = time.monotonic()
        if now - self._last_graph_check >= 1.0:
            self._last_graph_check = now
            try:
                self._dashboard_active = "agv_dashboard_bridge" in self.get_node_names()
            except Exception:
                self._dashboard_active = False
        return self._dashboard_active

    def _btn_pressed(self, buttons: list[int], idx: int) -> bool:
        cur = buttons[idx] if idx < len(buttons) else 0
        prv = self.prev_buttons[idx] if idx < len(self.prev_buttons) else 0
        return cur == 1 and prv == 0

    def joy_callback(self, msg: Joy):
        """Memproses input gamepad `/joy` untuk keselamatan (E-Stop, Deadman) dan target kecepatan.

        - Otomatis pasif jika `agv_dashboard_bridge` berjalan agar tidak terjadi konflik publisher.
        - Mendeteksi otomatis layout 15-tombol (HID) vs 11-tombol (XInput).
        - Interlock keselamatan: tombol `B` mengunci Software E-Stop dan mengirim `ABORT` + stop
          seketika; `X` melepas E-Stop; gerak hanya diizinkan saat deadman `LB` (skala normal)
          atau `RB` (skala 100% turbo) ditekan dan tidak dalam E-Stop.
        - Konvensi arah: `target_lin` [m/s] (`+` maju), `target_ang` [rad/s] (`+` CCW/kiri).
        """
        # Jika backend IoT Dashboard aktif, biarkan Dashboard yang mengelola /joy secara terpusat
        if self._is_dashboard_running():
            self.prev_buttons = list(msg.buttons)
            return

        buttons = list(msg.buttons)
        axes = list(msg.axes)
        self.last_joy_time = time.monotonic()

        # Auto-detect mapping tombol: HID/Android (15 tombol: LB=6, RB=7) vs XInput (11 tombol: LB=4, RB=5)
        if len(buttons) >= 14:
            btn_b, btn_x = 1, 3
            btn_lb, btn_rb = 6, 7
            btn_back, btn_start = 10, 11
        else:
            btn_b, btn_x = self.BTN_B_ESTOP, self.BTN_X_RELEASE
            btn_lb, btn_rb = self.BTN_LB_NORMAL, self.BTN_RB_TURBO
            btn_back, btn_start = self.BTN_BACK_IDLE, self.BTN_START_MANUAL

        if self._btn_pressed(buttons, btn_b):
            self.estop = True
            self.manual_enabled = False
            self._stop_immediately("ABORT")
            self.get_logger().error("[Gamepad] EMERGENCY STOP DIAKTIFKAN!")
        elif self._btn_pressed(buttons, btn_x):
            self.estop = False
            self.get_logger().info("[Gamepad] Emergency Stop dilepas.")
        elif self._btn_pressed(buttons, btn_start) and not self.estop:
            self.manual_enabled = True
            self._stop_immediately("ABORT")
            self.get_logger().info("[Gamepad] Mode MANUAL aktif.")
        elif self._btn_pressed(buttons, btn_back):
            self.manual_enabled = False
            self._stop_immediately("ABORT")
            self.get_logger().info("[Gamepad] Kembali ke mode IDLE.")

        lb = (buttons[btn_lb] == 1) if len(buttons) > btn_lb else False
        rb = (buttons[btn_rb] == 1) if len(buttons) > btn_rb else False
        deadman = lb or rb

        if deadman and not self.estop:
            if not self.manual_enabled:
                self.manual_enabled = True
                self.ctrl_pub.publish(String(data="ABORT"))
                self.get_logger().info("[Gamepad] Deadman ditekan -> Mode MANUAL aktif.")

            speed_scale = 1.0 if rb else self.normal_ratio
            lin_axis = axes[self.AXIS_LINEAR] if len(axes) > self.AXIS_LINEAR else 0.0
            ang_axis = axes[self.AXIS_ANGULAR] if len(axes) > self.AXIS_ANGULAR else 0.0
            if abs(lin_axis) < 0.05 and len(axes) > self.AXIS_DPAD_Y:
                lin_axis = axes[self.AXIS_DPAD_Y]
            if abs(ang_axis) < 0.05 and len(axes) > self.AXIS_DPAD_X:
                ang_axis = axes[self.AXIS_DPAD_X]

            self.target_lin = lin_axis * self.max_linear * speed_scale
            self.target_ang = ang_axis * self.max_angular * speed_scale
            self.deadman_active = True
        elif self.deadman_active:
            self.target_lin = 0.0
            self.target_ang = 0.0
            self.deadman_active = False

        self.prev_buttons = buttons

    def _stop_immediately(self, mission_cmd: str | None = None):
        """Memutus seluruh kecepatan target & aktual seketika lalu mengirim `Twist()` nol."""
        self.target_lin = 0.0
        self.target_ang = 0.0
        self.current_lin = 0.0
        self.current_ang = 0.0
        self.deadman_active = False
        if mission_cmd:
            self.ctrl_pub.publish(String(data=mission_cmd))
        self.cmd_pub.publish(Twist())

    def control_loop(self):
        """Loop kontrol manual 20 Hz dengan watchdog dropout `/joy` dan ramping kecepatan.

        Jika aliran `/joy` terhenti `> 0.8 s`, memicu `_stop_immediately()`.
        Menggunakan batas percepatan/pengereman asimetris (pengereman lebih cepat:
        `0.60 m/s^2` / `2.50 rad/s^2` dibanding akselerasi `0.25 m/s^2` / `1.20 rad/s^2`).
        """
        now = time.monotonic()
        dt = min(0.2, max(0.01, now - self.last_tick))
        self.last_tick = now

        if self._is_dashboard_running() or not self.manual_enabled or self.estop:
            return

        # Fail-safe jika aliran /joy putus > 0.8 detik
        if (now - self.last_joy_time) > 0.8:
            if self.current_lin != 0.0 or self.current_ang != 0.0:
                self._stop_immediately()
            return

        lin_rate = 0.60 if self.target_lin == 0.0 else 0.25
        ang_rate = 2.50 if self.target_ang == 0.0 else 1.20
        self.current_lin = _ramp(self.current_lin, self.target_lin, lin_rate * dt)
        self.current_ang = _ramp(self.current_ang, self.target_ang, ang_rate * dt)

        msg = Twist()
        msg.linear.x = float(self.current_lin)
        msg.angular.z = float(self.current_ang)
        self.cmd_pub.publish(msg)


def main(args=None):
    rclpy.init(args=args)
    node = JoyTeleopNode()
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
