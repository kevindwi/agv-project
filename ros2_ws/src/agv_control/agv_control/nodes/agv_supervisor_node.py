"""Supervisor terpusat: pemilik tunggal ControlMode, Software E-Stop, batas kecepatan, & Gamepad Rexus."""

import time

from geometry_msgs.msg import Twist
import rclpy
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, HistoryPolicy, QoSProfile, ReliabilityPolicy
from sensor_msgs.msg import Joy
from std_msgs.msg import Bool, Empty

from agv_control.core.gamepad_mapper import GamepadMapper
from agv_interfaces.msg import ControlMode, ModeRequest, SpeedLimits

LATCHED_QOS = QoSProfile(
    history=HistoryPolicy.KEEP_LAST,
    depth=1,
    reliability=ReliabilityPolicy.RELIABLE,
    durability=DurabilityPolicy.TRANSIENT_LOCAL,
)

MODE_NAME_TO_CODE = {
    "IDLE": ModeRequest.MODE_IDLE,
    "AUTO": ModeRequest.MODE_AUTO,
    "MANUAL": ModeRequest.MODE_MANUAL,
}


class AgvSupervisorNode(Node):
    """Otoritas tunggal mode operasi & gamepad; seluruh komunikasi menggunakan Typed Topics."""

    def __init__(self):
        super().__init__("agv_supervisor_node")

        self.declare_parameter("initial_mode", "IDLE")
        self.declare_parameter("initial_manual_source", "JOYSTICK")
        self.declare_parameter("max_linear_speed", 0.30)
        self.declare_parameter("max_angular_speed", 1.20)
        self.declare_parameter("normal_speed_ratio", 0.65)
        self.declare_parameter("failsafe_timeout_ms", 800)
        self.declare_parameter("joy_timeout_sec", 3.0)

        init_mode_str = str(self.get_parameter("initial_mode").value).strip().upper()
        init_src_str = (
            str(self.get_parameter("initial_manual_source").value).strip().upper()
        )
        self.logical_mode = MODE_NAME_TO_CODE.get(init_mode_str, ModeRequest.MODE_IDLE)
        self.manual_source = (
            ControlMode.SOURCE_WEB
            if init_src_str == "WEB"
            else ControlMode.SOURCE_JOYSTICK
        )
        self.estop = False
        self.max_linear_speed = max(
            0.05, min(3.0, float(self.get_parameter("max_linear_speed").value))
        )
        self.max_angular_speed = max(
            0.1, float(self.get_parameter("max_angular_speed").value)
        )
        self.normal_ratio = max(
            0.1, min(1.0, float(self.get_parameter("normal_speed_ratio").value))
        )
        self.failsafe_timeout_ms = max(
            100, min(5000, int(self.get_parameter("failsafe_timeout_ms").value))
        )
        self.joy_timeout_sec = max(
            0.5, float(self.get_parameter("joy_timeout_sec").value)
        )

        self.mapper = GamepadMapper()
        self._last_joy_ts = 0.0
        self._joy_deadman_active = False

        # Publishers
        self.mode_pub = self.create_publisher(
            ControlMode, "/agv/control_mode", LATCHED_QOS
        )
        self.joy_cmd_pub = self.create_publisher(Twist, "/cmd_vel_joy", 10)
        self.abort_pub = self.create_publisher(Empty, "/mission/abort", 10)

        # Subscribers (100% Typed Topics)
        self.create_subscription(Joy, "/joy", self._on_joy, 10)
        self.create_subscription(ModeRequest, "/agv/set_mode", self._on_set_mode, 10)
        self.create_subscription(Bool, "/agv/set_estop", self._on_set_estop, 10)
        self.create_subscription(
            SpeedLimits, "/agv/update_limits", self._on_update_limits, 10
        )

        self.create_timer(0.5, self._publish_mode)
        self._publish_mode()

        self.get_logger().info(
            "AgvSupervisorNode aktif (pemilik tunggal mode, E-Stop, & gamepad via Typed Topics)."
        )

    def _effective_mode(self) -> int:
        if self.estop:
            return ControlMode.MODE_ESTOP
        if self.logical_mode == ModeRequest.MODE_AUTO:
            return ControlMode.MODE_AUTO
        if self.logical_mode == ModeRequest.MODE_MANUAL:
            return (
                ControlMode.MODE_MANUAL_WEB
                if self.manual_source == ControlMode.SOURCE_WEB
                else ControlMode.MODE_MANUAL_JOY
            )
        return ControlMode.MODE_IDLE

    def _publish_mode(self):
        msg = ControlMode()
        msg.mode = self._effective_mode()
        msg.manual_source = self.manual_source
        msg.max_linear_speed = float(self.max_linear_speed)
        msg.failsafe_timeout_ms = int(self.failsafe_timeout_ms)
        msg.estop_active = bool(self.estop)
        msg.joy_connected = (
            self._last_joy_ts > 0.0
            and (time.monotonic() - self._last_joy_ts) <= self.joy_timeout_sec
        )
        self.mode_pub.publish(msg)

    def _abort_mission(self):
        self.abort_pub.publish(Empty())

    def _activate_estop(self, source: str):
        self.estop = True
        self._joy_deadman_active = False
        self._abort_mission()
        self.joy_cmd_pub.publish(Twist())
        self._publish_mode()
        self.get_logger().error(f"[{source}] EMERGENCY STOP DIAKTIFKAN!")

    def _release_estop(self, source: str):
        self.estop = False
        self._publish_mode()
        self.get_logger().info(f"[{source}] Emergency Stop dilepas.")

    def _apply_mode(self, next_mode: int, next_source: int, source: str) -> None:
        changed_desc = []
        if next_source in (ControlMode.SOURCE_JOYSTICK, ControlMode.SOURCE_WEB):
            if next_source != self.manual_source:
                self.manual_source = next_source
                self.joy_cmd_pub.publish(Twist())
                changed_desc.append(
                    f"source={'WEB' if next_source == ControlMode.SOURCE_WEB else 'JOYSTICK'}"
                )

        if next_mode in (
            ModeRequest.MODE_IDLE,
            ModeRequest.MODE_AUTO,
            ModeRequest.MODE_MANUAL,
        ):
            if next_mode != self.logical_mode:
                self.logical_mode = next_mode
                if next_mode != ModeRequest.MODE_AUTO:
                    self._abort_mission()
                    self.joy_cmd_pub.publish(Twist())
                mode_lbl = {0: "IDLE", 1: "AUTO", 2: "MANUAL"}[next_mode]
                changed_desc.append(f"mode={mode_lbl}")

        self._publish_mode()
        if changed_desc:
            self.get_logger().info(f"[{source}] Update kontrol: {', '.join(changed_desc)}")

    def _on_set_mode(self, msg: ModeRequest):
        if self.estop and msg.mode == ModeRequest.MODE_AUTO:
            self.get_logger().warn("[Topic] Permintaan mode AUTO ditolak: E-Stop aktif.")
            return
        self._apply_mode(int(msg.mode), int(msg.manual_source), "Topic")

    def _on_set_estop(self, msg: Bool):
        if msg.data:
            self._activate_estop("Topic")
        else:
            self._release_estop("Topic")

    def _on_update_limits(self, msg: SpeedLimits):
        self.max_linear_speed = max(0.05, min(3.0, float(msg.max_linear_speed)))
        self.failsafe_timeout_ms = max(100, min(5000, int(msg.failsafe_timeout_ms)))
        self._publish_mode()
        self.get_logger().info(
            f"[Topic] Limits diperbarui: max={self.max_linear_speed:.2f} m/s, "
            f"failsafe={self.failsafe_timeout_ms} ms"
        )

    def _on_joy(self, msg: Joy):
        self._last_joy_ts = time.monotonic()
        ev = self.mapper.process(msg.buttons, msg.axes)

        if ev.action == "estop_on":
            self._activate_estop("Gamepad")
            return
        if ev.action == "estop_off":
            self._release_estop("Gamepad")
        elif ev.action == "mode_auto" and not self.estop:
            self._apply_mode(
                ModeRequest.MODE_AUTO, ModeRequest.SOURCE_UNCHANGED, "Gamepad"
            )
        elif ev.action == "mode_idle":
            self._apply_mode(
                ModeRequest.MODE_IDLE, ModeRequest.SOURCE_UNCHANGED, "Gamepad"
            )
        elif ev.action == "mode_manual" and not self.estop:
            self._apply_mode(
                ModeRequest.MODE_MANUAL, ControlMode.SOURCE_JOYSTICK, "Gamepad"
            )

        if self.estop:
            return

        if ev.deadman_active:
            if (
                self.logical_mode != ModeRequest.MODE_MANUAL
                or self.manual_source != ControlMode.SOURCE_JOYSTICK
            ):
                self._apply_mode(
                    ModeRequest.MODE_MANUAL,
                    ControlMode.SOURCE_JOYSTICK,
                    "Gamepad-Deadman",
                )
            scale = 1.0 if ev.turbo else self.normal_ratio
            twist = Twist()
            twist.linear.x = float(ev.linear_norm * self.max_linear_speed * scale)
            twist.angular.z = float(ev.angular_norm * self.max_angular_speed * scale)
            self.joy_cmd_pub.publish(twist)
            self._joy_deadman_active = True
        elif self._joy_deadman_active:
            self._joy_deadman_active = False
            self.joy_cmd_pub.publish(Twist())


def main(args=None):
    rclpy.init(args=args)
    node = AgvSupervisorNode()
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
