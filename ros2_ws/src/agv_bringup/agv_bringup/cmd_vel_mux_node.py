"""Node multiplexer /cmd_vel: gerbang tunggal pengatur izin gerak antara AUTO, JOYSTICK, dan WEB."""

import rclpy
from geometry_msgs.msg import Twist
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node
from std_msgs.msg import String

VALID_MODES = ("IDLE", "AUTO", "MANUAL_JOY", "MANUAL_WEB", "ESTOP")


class CmdVelMuxNode(Node):
    """Meneruskan hanya sumber /cmd_vel yang sesuai dengan /agv/control_mode aktif."""

    def __init__(self):
        super().__init__("cmd_vel_mux_node")

        self.declare_parameter("output_topic", "/cmd_vel")
        self.declare_parameter("auto_topic", "/cmd_vel_auto")
        self.declare_parameter("joy_topic", "/cmd_vel_joy")
        self.declare_parameter("web_topic", "/cmd_vel_web")
        self.declare_parameter("mode_topic", "/agv/control_mode")
        self.declare_parameter("initial_mode", "IDLE")

        output_topic = str(self.get_parameter("output_topic").value)
        auto_topic = str(self.get_parameter("auto_topic").value)
        joy_topic = str(self.get_parameter("joy_topic").value)
        web_topic = str(self.get_parameter("web_topic").value)
        mode_topic = str(self.get_parameter("mode_topic").value)
        initial_mode = str(self.get_parameter("initial_mode").value).strip().upper()

        self.mode = initial_mode if initial_mode in VALID_MODES else "IDLE"

        self.cmd_vel_pub = self.create_publisher(Twist, output_topic, 10)

        self.create_subscription(String, mode_topic, self.mode_callback, 10)
        self.create_subscription(Twist, auto_topic, self.auto_callback, 10)
        self.create_subscription(Twist, joy_topic, self.joy_callback, 10)
        self.create_subscription(Twist, web_topic, self.web_callback, 10)

        self.get_logger().info(
            f"CmdVelMuxNode aktif (mode awal: {self.mode}) | "
            f"[{auto_topic}, {joy_topic}, {web_topic}] -> {output_topic}"
        )

    def mode_callback(self, msg: String):
        next_mode = msg.data.strip().upper()
        if next_mode not in VALID_MODES:
            self.get_logger().warning(f"Mode kontrol tidak dikenal: {msg.data}")
            return

        if next_mode != self.mode:
            prev = self.mode
            self.mode = next_mode
            # Selalu kirim stop singkat saat perpindahan mode agar tidak ada kecepatan sisa
            self.cmd_vel_pub.publish(Twist())
            self.get_logger().info(f"Mux mode berubah: {prev} -> {self.mode}")
        elif self.mode == "ESTOP":
            self.cmd_vel_pub.publish(Twist())

    def auto_callback(self, msg: Twist):
        if self.mode == "AUTO":
            self.cmd_vel_pub.publish(msg)

    def joy_callback(self, msg: Twist):
        if self.mode == "MANUAL_JOY":
            self.cmd_vel_pub.publish(msg)

    def web_callback(self, msg: Twist):
        if self.mode == "MANUAL_WEB":
            self.cmd_vel_pub.publish(msg)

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
