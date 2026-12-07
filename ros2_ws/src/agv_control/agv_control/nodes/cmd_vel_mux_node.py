"""Multiplexer /cmd_vel tunggal: gerbang mode, asymmetric slew-rate manual, clamping, & watchdog."""

import time

from geometry_msgs.msg import Twist
import rclpy
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, HistoryPolicy, QoSProfile, ReliabilityPolicy

from agv_control.core.slew_limiter import AsymmetricSlewLimiter
from agv_interfaces.msg import ControlMode

LATCHED_QOS = QoSProfile(
    history=HistoryPolicy.KEEP_LAST,
    depth=1,
    reliability=ReliabilityPolicy.RELIABLE,
    durability=DurabilityPolicy.TRANSIENT_LOCAL,
)


class CmdVelMuxNode(Node):
    """Satu-satunya penerbit `/cmd_vel` di seluruh sistem ROS 2."""

    def __init__(self):
        super().__init__("cmd_vel_mux_node")

        self.declare_parameter("output_topic", "/cmd_vel")
        self.declare_parameter("auto_topic", "/cmd_vel_auto")
        self.declare_parameter("joy_topic", "/cmd_vel_joy")
        self.declare_parameter("web_topic", "/cmd_vel_web")
        self.declare_parameter("mode_topic", "/agv/control_mode")
        self.declare_parameter("max_linear_speed", 0.30)
        self.declare_parameter("failsafe_timeout_ms", 800)
        self.declare_parameter("manual_linear_accel", 0.25)
        self.declare_parameter("manual_linear_decel", 0.60)
        self.declare_parameter("manual_angular_accel", 1.20)
        self.declare_parameter("manual_angular_decel", 2.50)
        self.declare_parameter("control_rate_hz", 20.0)

        output_topic = str(self.get_parameter("output_topic").value)
        auto_topic = str(self.get_parameter("auto_topic").value)
        joy_topic = str(self.get_parameter("joy_topic").value)
        web_topic = str(self.get_parameter("web_topic").value)
        mode_topic = str(self.get_parameter("mode_topic").value)
        control_rate = max(5.0, float(self.get_parameter("control_rate_hz").value))

        self.mode = ControlMode.MODE_IDLE
        self.max_linear_speed = max(
            0.05, float(self.get_parameter("max_linear_speed").value)
        )
        self.failsafe_timeout_sec = (
            max(100, int(self.get_parameter("failsafe_timeout_ms").value)) / 1000.0
        )

        self.manual_slew = AsymmetricSlewLimiter(
            linear_accel=float(self.get_parameter("manual_linear_accel").value),
            linear_decel=float(self.get_parameter("manual_linear_decel").value),
            angular_accel=float(self.get_parameter("manual_angular_accel").value),
            angular_decel=float(self.get_parameter("manual_angular_decel").value),
        )
        self._target_manual_lin = 0.0
        self._target_manual_ang = 0.0
        self._last_manual_cmd_ts = 0.0
        self._last_tick = time.monotonic()

        self.cmd_vel_pub = self.create_publisher(Twist, output_topic, 10)
        self.create_subscription(ControlMode, mode_topic, self._on_mode, LATCHED_QOS)
        self.create_subscription(Twist, auto_topic, self._on_auto, 10)
        self.create_subscription(Twist, joy_topic, self._on_joy, 10)
        self.create_subscription(Twist, web_topic, self._on_web, 10)

        self.create_timer(1.0 / control_rate, self._tick)
        self.get_logger().info(
            f"CmdVelMuxNode aktif: [{auto_topic}, {joy_topic}, {web_topic}] -> {output_topic}"
        )

    def _clamp_linear(self, val: float) -> float:
        return max(-self.max_linear_speed, min(self.max_linear_speed, float(val)))

    def _publish_zero(self):
        self._target_manual_lin = 0.0
        self._target_manual_ang = 0.0
        self.manual_slew.reset()
        self.cmd_vel_pub.publish(Twist())

    def _on_mode(self, msg: ControlMode):
        self.max_linear_speed = max(0.05, min(3.0, float(msg.max_linear_speed)))
        self.failsafe_timeout_sec = max(100, min(5000, int(msg.failsafe_timeout_ms))) / 1000.0

        next_mode = ControlMode.MODE_ESTOP if msg.estop_active else int(msg.mode)
        if next_mode != self.mode:
            self.mode = next_mode
            self._publish_zero()
            self.get_logger().info(f"CmdVelMuxNode mode -> {self.mode}")
        elif next_mode == ControlMode.MODE_ESTOP:
            self._publish_zero()

    def _on_auto(self, msg: Twist):
        if self.mode != ControlMode.MODE_AUTO:
            return
        out = Twist()
        out.linear.x = self._clamp_linear(msg.linear.x)
        out.angular.z = float(msg.angular.z)
        self.cmd_vel_pub.publish(out)

    def _accept_manual(self, msg: Twist):
        self._target_manual_lin = self._clamp_linear(msg.linear.x)
        self._target_manual_ang = max(-1.5, min(1.5, float(msg.angular.z)))
        self._last_manual_cmd_ts = time.monotonic()

    def _on_joy(self, msg: Twist):
        if self.mode == ControlMode.MODE_MANUAL_JOY:
            self._accept_manual(msg)

    def _on_web(self, msg: Twist):
        if self.mode == ControlMode.MODE_MANUAL_WEB:
            self._accept_manual(msg)

    def _tick(self):
        now = time.monotonic()
        dt = min(0.2, max(0.005, now - self._last_tick))
        self._last_tick = now

        if self.mode not in (ControlMode.MODE_MANUAL_JOY, ControlMode.MODE_MANUAL_WEB):
            return

        if (now - self._last_manual_cmd_ts) > self.failsafe_timeout_sec:
            if (
                self._target_manual_lin != 0.0
                or self._target_manual_ang != 0.0
                or self.manual_slew.linear != 0.0
                or self.manual_slew.angular != 0.0
            ):
                self._publish_zero()
            return

        lin, ang = self.manual_slew.step(
            self._target_manual_lin, self._target_manual_ang, dt
        )
        out = Twist()
        out.linear.x = lin
        out.angular.z = ang
        self.cmd_vel_pub.publish(out)

    def destroy_node(self):
        try:
            self._publish_zero()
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
