"""Node opsional navigasi titik-ke-titik (P2P) berbasis /goal_pose RViz."""

import math
import time

from geometry_msgs.msg import PoseStamped, Twist
from nav_msgs.msg import Odometry
import rclpy
from rclpy.duration import Duration
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node
from std_msgs.msg import String
import tf2_geometry_msgs  # noqa: F401
from tf2_ros import Buffer, TransformListener
from visualization_msgs.msg import Marker

from agv_control.optional.goal_controller import (
    PointToPointController,
    quaternion_to_yaw,
)


class GoalFollowerNode(Node):
    def __init__(self):
        super().__init__("goal_follower_node")

        self.declare_parameter("odom_frame_id", "odom")
        self.declare_parameter("base_frame_id", "base_link")
        self.declare_parameter("goal_topic", "/goal_pose")
        self.declare_parameter("odom_topic", "/odom")
        self.declare_parameter("cmd_vel_topic", "/cmd_vel_auto")
        self.declare_parameter("status_topic", "/goal_follower/state")
        self.declare_parameter("marker_topic", "/goal_follower/active_goal_marker")

        self.declare_parameter("kp_linear", 0.5)
        self.declare_parameter("kp_angular", 1.2)
        self.declare_parameter("max_linear_speed", 0.15)
        self.declare_parameter("min_linear_speed", 0.04)
        self.declare_parameter("max_angular_speed", 0.60)
        self.declare_parameter("min_angular_speed", 0.12)
        self.declare_parameter("max_linear_accel", 0.15)
        self.declare_parameter("max_angular_accel", 0.80)
        self.declare_parameter("xy_goal_tolerance", 0.05)
        self.declare_parameter("yaw_goal_tolerance", 0.10)
        self.declare_parameter("heading_tolerance_to_drive", 0.30)
        self.declare_parameter("align_final_yaw", True)
        self.declare_parameter("goal_timeout_sec", 60.0)
        self.declare_parameter("control_rate_hz", 20.0)

        self.odom_frame = str(self.get_parameter("odom_frame_id").value)
        self.goal_timeout = float(self.get_parameter("goal_timeout_sec").value)
        control_rate = max(1.0, float(self.get_parameter("control_rate_hz").value))

        self.controller = PointToPointController(
            kp_linear=float(self.get_parameter("kp_linear").value),
            kp_angular=float(self.get_parameter("kp_angular").value),
            max_linear_speed=float(self.get_parameter("max_linear_speed").value),
            min_linear_speed=float(self.get_parameter("min_linear_speed").value),
            max_angular_speed=float(self.get_parameter("max_angular_speed").value),
            min_angular_speed=float(self.get_parameter("min_angular_speed").value),
            max_linear_accel=float(self.get_parameter("max_linear_accel").value),
            max_angular_accel=float(self.get_parameter("max_angular_accel").value),
            xy_tolerance=float(self.get_parameter("xy_goal_tolerance").value),
            yaw_tolerance=float(self.get_parameter("yaw_goal_tolerance").value),
            heading_tolerance=float(
                self.get_parameter("heading_tolerance_to_drive").value
            ),
            align_final_yaw=bool(self.get_parameter("align_final_yaw").value),
        )

        self.tf_buffer = Buffer()
        self.tf_listener = TransformListener(self.tf_buffer, self)

        self.current_x = 0.0
        self.current_y = 0.0
        self.current_yaw = 0.0
        self.odom_received = False
        self.active_goal = False
        self.target_x = 0.0
        self.target_y = 0.0
        self.target_yaw = 0.0
        self.goal_start_time = 0.0
        self.state = "IDLE"
        self.last_control_time = time.monotonic()

        self.cmd_vel_pub = self.create_publisher(
            Twist, str(self.get_parameter("cmd_vel_topic").value), 10
        )
        self.status_pub = self.create_publisher(
            String, str(self.get_parameter("status_topic").value), 10
        )
        self.marker_pub = self.create_publisher(
            Marker, str(self.get_parameter("marker_topic").value), 10
        )

        self.create_subscription(
            PoseStamped, str(self.get_parameter("goal_topic").value), self._on_goal, 10
        )
        self.create_subscription(
            Odometry, str(self.get_parameter("odom_topic").value), self._on_odom, 10
        )
        self.create_timer(1.0 / control_rate, self._tick)

    def _on_odom(self, msg: Odometry):
        self.current_x = float(msg.pose.pose.position.x)
        self.current_y = float(msg.pose.pose.position.y)
        self.current_yaw = quaternion_to_yaw(
            msg.pose.pose.orientation.z, msg.pose.pose.orientation.w
        )
        self.odom_received = True

    def _on_goal(self, msg: PoseStamped):
        target_pose = msg
        frame_id = msg.header.frame_id or self.odom_frame
        if frame_id != self.odom_frame:
            try:
                target_pose = self.tf_buffer.transform(
                    msg, self.odom_frame, timeout=Duration(seconds=0.5)
                )
            except Exception as exc:
                self.get_logger().warn(f"Gagal transformasi goal: {exc}")

        self.target_x = float(target_pose.pose.position.x)
        self.target_y = float(target_pose.pose.position.y)
        self.target_yaw = quaternion_to_yaw(
            target_pose.pose.orientation.z, target_pose.pose.orientation.w
        )
        self.active_goal = True
        self.goal_start_time = time.monotonic()
        self.state = "ROTATING_TO_HEADING"
        self.controller.reset()
        self.status_pub.publish(String(data="NEW_GOAL_RECEIVED"))
        self.get_logger().info(
            f"Target P2P: X={self.target_x:.2f}, Y={self.target_y:.2f}, Yaw={math.degrees(self.target_yaw):.1f}°"
        )

    def _tick(self):
        now = time.monotonic()
        dt = max(1e-4, min(0.2, now - self.last_control_time))
        self.last_control_time = now

        if not self.active_goal or not self.odom_received:
            return

        if self.goal_timeout > 0.0 and (now - self.goal_start_time) > self.goal_timeout:
            self.active_goal = False
            self.controller.reset()
            self.cmd_vel_pub.publish(Twist())
            self.status_pub.publish(String(data="GOAL_ABORTED_TIMEOUT"))
            return

        new_state, v, w, _ = self.controller.step(
            self.current_x,
            self.current_y,
            self.current_yaw,
            self.target_x,
            self.target_y,
            self.target_yaw,
            self.state,
            dt,
        )
        if new_state == "ARRIVED":
            self.active_goal = False
            self.state = "ARRIVED"
            self.cmd_vel_pub.publish(Twist())
            self.status_pub.publish(String(data="GOAL_REACHED"))
            return

        self.state = new_state
        twist = Twist()
        twist.linear.x = v
        twist.angular.z = w
        self.cmd_vel_pub.publish(twist)

    def destroy_node(self):
        self.cmd_vel_pub.publish(Twist())
        super().destroy_node()


def main(args=None):
    rclpy.init(args=args)
    node = GoalFollowerNode()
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
