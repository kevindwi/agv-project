"""Humble Node eksekutor gerak: menerima MotionCommand -> behavior aktif -> /cmd_vel_auto & MotionStatus."""

import math
import time

from geometry_msgs.msg import Twist
from nav_msgs.msg import Odometry
from rcl_interfaces.msg import SetParametersResult
import rclpy
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node
from std_msgs.msg import Bool, Float32

from agv_control.core.behaviors.creep_line import CreepLineBehavior
from agv_control.core.behaviors.follow_line import FollowLineBehavior, FollowLineConfig
from agv_control.core.behaviors.turn_maneuver import TurnManeuverController
from agv_interfaces.msg import LineObservation, MotionCommand, MotionStatus


class MotionControllerNode(Node):
    """Mengeksekusi satu behavior aktif pada satu waktu berdasarkan MotionCommand bertipe tegas."""

    def __init__(self):
        super().__init__("motion_controller_node")

        self.declare_parameter("line_topic", "/perception/line")
        self.declare_parameter("odom_topic", "/odom")
        self.declare_parameter("command_topic", "/motion/command")
        self.declare_parameter("status_topic", "/motion/status")
        self.declare_parameter("cmd_vel_topic", "/cmd_vel_auto")
        self.declare_parameter("error_topic", "/line_follower/error")
        self.declare_parameter("wide_roi_topic", "/perception/wide_roi")
        self.declare_parameter("control_rate_hz", 20.0)

        self.declare_parameter("kp", 0.4)
        self.declare_parameter("ki", 0.0)
        self.declare_parameter("kd", 0.06)
        self.declare_parameter("linear_speed", 0.5)
        self.declare_parameter("slow_speed", 0.05)
        self.declare_parameter("max_acceleration", 0.10)
        self.declare_parameter("max_angular_speed", 1.0)
        self.declare_parameter("max_lost_frames", 8)

        self.declare_parameter("turn_angle_rad", 1.55)
        self.declare_parameter("u_turn_angle_rad", 3.10)
        self.declare_parameter("turn_speed_radps", 0.45)
        self.declare_parameter("min_turn_speed_radps", 0.22)
        self.declare_parameter("yaw_kp", 1.2)
        self.declare_parameter("seek_kp", 0.45)
        self.declare_parameter("seek_kd", 0.06)
        self.declare_parameter("turn_timeout_sec", 20.0)
        self.declare_parameter("reacquire_frames", 2)
        self.declare_parameter("reacquire_error_threshold", 0.25)
        self.declare_parameter("reacquire_search_angle_rad", 0.60)

        self.max_angular_speed = float(self.get_parameter("max_angular_speed").value)
        self.u_turn_angle_rad = float(self.get_parameter("u_turn_angle_rad").value)
        control_rate = max(5.0, float(self.get_parameter("control_rate_hz").value))

        self.follow_cfg = FollowLineConfig(
            kp=float(self.get_parameter("kp").value),
            ki=float(self.get_parameter("ki").value),
            kd=float(self.get_parameter("kd").value),
            linear_speed=float(self.get_parameter("linear_speed").value),
            slow_speed=float(self.get_parameter("slow_speed").value),
            max_acceleration=float(self.get_parameter("max_acceleration").value),
            max_angular_speed=self.max_angular_speed,
            max_lost_frames=int(self.get_parameter("max_lost_frames").value),
        )
        self.follower = FollowLineBehavior(self.follow_cfg)
        self.creeper = CreepLineBehavior(self.follower)
        self.turn_ctrl = TurnManeuverController(
            turn_angle_rad=float(self.get_parameter("turn_angle_rad").value),
            turn_speed_radps=float(self.get_parameter("turn_speed_radps").value),
            min_turn_speed_radps=float(self.get_parameter("min_turn_speed_radps").value),
            yaw_kp=float(self.get_parameter("yaw_kp").value),
            seek_kp=float(self.get_parameter("seek_kp").value),
            seek_kd=float(self.get_parameter("seek_kd").value),
            turn_timeout_sec=float(self.get_parameter("turn_timeout_sec").value),
            reacquire_frames=int(self.get_parameter("reacquire_frames").value),
            reacquire_error_threshold=float(
                self.get_parameter("reacquire_error_threshold").value
            ),
            reacquire_search_angle_rad=float(
                self.get_parameter("reacquire_search_angle_rad").value
            ),
        )

        # State aktif
        self.active_cmd_id = 0
        self.active_cmd = MotionCommand.CMD_STOP
        self.turn_subphase = "IDLE"  # IDLE | TURN | SEEK
        self.wide_roi_active = False

        # Observasi terbaru
        self.line_detected = False
        self.line_error = 0.0
        self.current_x = 0.0
        self.current_y = 0.0
        self.current_yaw = 0.0
        self.odom_received = False

        self._last_tick = time.monotonic()
        self._last_status_code = -1
        self._last_status_ts = 0.0

        # Pub / Sub
        self.cmd_vel_pub = self.create_publisher(
            Twist, str(self.get_parameter("cmd_vel_topic").value), 10
        )
        self.status_pub = self.create_publisher(
            MotionStatus, str(self.get_parameter("status_topic").value), 10
        )
        self.error_pub = self.create_publisher(
            Float32, str(self.get_parameter("error_topic").value), 10
        )
        self.wide_roi_pub = self.create_publisher(
            Bool, str(self.get_parameter("wide_roi_topic").value), 10
        )

        self.create_subscription(
            LineObservation,
            str(self.get_parameter("line_topic").value),
            self._on_line,
            10,
        )
        self.create_subscription(
            Odometry,
            str(self.get_parameter("odom_topic").value),
            self._on_odom,
            10,
        )
        self.create_subscription(
            MotionCommand,
            str(self.get_parameter("command_topic").value),
            self._on_command,
            10,
        )
        self.add_on_set_parameters_callback(self._on_set_params)
        self.create_timer(1.0 / control_rate, self._control_tick)

        self.get_logger().info("MotionControllerNode aktif (startup aman: CMD_STOP).")

    def _on_set_params(self, params):
        for param in params:
            if param.name == "kp":
                self.follower.pid.kp = float(param.value)
            elif param.name == "ki":
                self.follower.pid.ki = float(param.value)
            elif param.name == "kd":
                self.follower.pid.kd = float(param.value)
            elif param.name == "linear_speed":
                self.follower.cfg = FollowLineConfig(
                    **{**self.follower.cfg.__dict__, "linear_speed": float(param.value)}
                )
        return SetParametersResult(successful=True)

    def _set_wide_roi(self, enabled: bool):
        if enabled != self.wide_roi_active:
            self.wide_roi_active = enabled
            self.wide_roi_pub.publish(Bool(data=enabled))

    def _on_line(self, msg: LineObservation):
        self.line_detected = bool(msg.detected)
        self.line_error = float(msg.normalized_error)
        if self.line_detected:
            self.error_pub.publish(Float32(data=self.line_error))

    def _on_odom(self, msg: Odometry):
        self.current_x = float(msg.pose.pose.position.x)
        self.current_y = float(msg.pose.pose.position.y)
        q = msg.pose.pose.orientation
        self.current_yaw = math.atan2(
            2.0 * (q.w * q.z + q.x * q.y), 1.0 - 2.0 * (q.y * q.y + q.z * q.z)
        )
        self.odom_received = True

    def _on_command(self, msg: MotionCommand):
        self.active_cmd_id = int(msg.command_id)
        self.active_cmd = int(msg.command)
        self.turn_subphase = "IDLE"
        self._set_wide_roi(False)

        if self.active_cmd == MotionCommand.CMD_STOP:
            self.follower.reset()
            self.creeper.reset()
            self.turn_ctrl.reset()
            self.cmd_vel_pub.publish(Twist())
            self._publish_status(MotionStatus.STATE_STOPPED, 0.0, force=True)
            return

        if self.active_cmd in (
            MotionCommand.CMD_FOLLOW_LINE,
            MotionCommand.CMD_FOLLOW_SLOW,
        ):
            self.creeper.reset()
            self.turn_ctrl.reset()
            return

        if self.active_cmd == MotionCommand.CMD_CREEP_LINE:
            self.turn_ctrl.reset()
            self.creeper.start(
                self.current_x,
                self.current_y,
                float(msg.target_distance_m),
                slow=bool(msg.use_slow_speed),
            )
            self._publish_status(MotionStatus.STATE_CREEPING, 0.0, force=True)
            return

        if self.active_cmd in (
            MotionCommand.CMD_TURN_LEFT,
            MotionCommand.CMD_TURN_RIGHT,
            MotionCommand.CMD_U_TURN,
        ):
            self.follower.reset()
            self.creeper.reset()
            direction = -1 if self.active_cmd == MotionCommand.CMD_TURN_RIGHT else 1
            angle = (
                self.u_turn_angle_rad
                if self.active_cmd == MotionCommand.CMD_U_TURN
                else None
            )
            self.turn_ctrl.start_turn(direction, self.current_yaw, turn_angle=angle)
            self.turn_subphase = "TURN"
            self._publish_status(MotionStatus.STATE_TURNING, 0.0, force=True)

    def _control_tick(self):
        now = time.monotonic()
        dt = max(0.005, min(0.15, now - self._last_tick))
        self._last_tick = now

        if self.active_cmd == MotionCommand.CMD_STOP:
            self.cmd_vel_pub.publish(Twist())
            self._publish_status(MotionStatus.STATE_STOPPED, 0.0)
            return

        if self.active_cmd in (
            MotionCommand.CMD_FOLLOW_LINE,
            MotionCommand.CMD_FOLLOW_SLOW,
        ):
            phase, lin, ang = self.follower.step(
                self.line_detected,
                self.line_error,
                dt,
                slow=(self.active_cmd == MotionCommand.CMD_FOLLOW_SLOW),
            )
            self._publish_twist(lin, ang)
            code_map = {
                "FOLLOWING": MotionStatus.STATE_FOLLOWING,
                "SLOWING": MotionStatus.STATE_SLOWING,
                "COASTING": MotionStatus.STATE_COASTING,
                "LINE_LOST": MotionStatus.STATE_LINE_LOST,
            }
            self._publish_status(code_map[phase], 0.0)
            return

        if self.active_cmd == MotionCommand.CMD_CREEP_LINE:
            event, lin, ang, progress = self.creeper.step(
                self.current_x,
                self.current_y,
                self.line_detected,
                self.line_error,
                dt,
            )
            if event == "COMPLETED":
                self.active_cmd = MotionCommand.CMD_STOP
                self._publish_twist(0.0, 0.0)
                self._publish_status(MotionStatus.STATE_COMPLETED, 1.0, force=True)
            elif event == "LINE_LOST":
                self._publish_twist(0.0, 0.0)
                self._publish_status(MotionStatus.STATE_LINE_LOST, progress, force=True)
            else:
                self._publish_twist(lin, ang)
                self._publish_status(MotionStatus.STATE_CREEPING, progress)
            return

        if self.turn_subphase == "TURN":
            event, ang = self.turn_ctrl.update_turn(
                self.current_yaw, self.odom_received, line_found=self.line_detected
            )
            if event == "TIMEOUT":
                self._fail("Waktu putar habis sebelum sudut target tercapai")
            elif event == "REACHED_TARGET":
                self.turn_subphase = "SEEK"
                self._set_wide_roi(True)
                self._publish_twist(0.0, 0.0)
                self._publish_status(MotionStatus.STATE_SEEKING_LINE, 0.7, force=True)
            else:
                self._publish_twist(0.0, ang)
                self._publish_status(
                    MotionStatus.STATE_TURNING, 0.7 * self.turn_ctrl.turn_progress
                )
            return

        if self.turn_subphase == "SEEK":
            event, ang = self.turn_ctrl.update_seek(
                self.current_yaw,
                self.odom_received,
                self.line_detected,
                self.line_error,
                max_angular_speed=self.max_angular_speed,
            )
            if event == "FAILED":
                self._fail("Garis cabang tidak ditemukan setelah belok")
            elif event == "COMPLETE":
                self.active_cmd = MotionCommand.CMD_STOP
                self.turn_subphase = "IDLE"
                self._set_wide_roi(False)
                self.follower.reset()
                self._publish_twist(0.0, 0.0)
                self._publish_status(MotionStatus.STATE_COMPLETED, 1.0, force=True)
            else:
                self._publish_twist(0.0, ang)
                self._publish_status(MotionStatus.STATE_SEEKING_LINE, 0.85)

    def _fail(self, detail: str):
        self.get_logger().error(detail)
        self.active_cmd = MotionCommand.CMD_STOP
        self.turn_subphase = "IDLE"
        self._set_wide_roi(False)
        self.turn_ctrl.reset()
        self._publish_twist(0.0, 0.0)
        self._publish_status(MotionStatus.STATE_FAILED, 0.0, detail=detail, force=True)

    def _publish_twist(self, linear_x: float, angular_z: float):
        msg = Twist()
        msg.linear.x = float(linear_x)
        msg.angular.z = float(angular_z)
        self.cmd_vel_pub.publish(msg)

    def _publish_status(
        self, state_code: int, progress: float, detail: str = "", force: bool = False
    ):
        now = time.monotonic()
        if (
            force
            or state_code != self._last_status_code
            or (now - self._last_status_ts) >= 0.25
        ):
            msg = MotionStatus()
            msg.command_id = self.active_cmd_id
            msg.state = int(state_code)
            msg.progress = float(progress)
            msg.detail = detail
            self.status_pub.publish(msg)
            self._last_status_code = state_code
            self._last_status_ts = now

    def destroy_node(self):
        self._publish_twist(0.0, 0.0)
        super().destroy_node()


def main(args=None):
    rclpy.init(args=args)
    node = MotionControllerNode()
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
