"""Humble Node odometri: mendelegasikan fusi encoder+IMU ke DiffDriveOdometry dan menyiarkan /odom, TF, /path."""

import math
import time

from geometry_msgs.msg import PoseStamped, TransformStamped
from nav_msgs.msg import Odometry, Path
import rclpy
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node
from sensor_msgs.msg import Imu
from std_msgs.msg import Int64MultiArray
from tf2_ros import TransformBroadcaster
from visualization_msgs.msg import MarkerArray

from agv_hardware.core.diff_drive_odom import DiffDriveOdometry, OdomConfig
from agv_hardware.core.robot_visualizer import create_robot_markers


class OdometryNode(Node):
    def __init__(self):
        super().__init__("odometry_node")

        self.declare_parameter("wheel_diameter_m", 0.15)
        self.declare_parameter("wheel_separation_m", 0.48)
        self.declare_parameter("encoder_pulses_per_wheel_rev", 900)
        self.declare_parameter("encoder_delta_topic", "/agv/encoder_delta")
        self.declare_parameter("odom_topic", "/odom")
        self.declare_parameter("path_topic", "/path")
        self.declare_parameter("marker_topic", "/robot_marker")
        self.declare_parameter("max_path_poses", 10000)
        self.declare_parameter("path_publish_rate_hz", 2.0)
        self.declare_parameter("odom_publish_rate_hz", 20.0)
        self.declare_parameter("odom_frame_id", "odom")
        self.declare_parameter("base_frame_id", "base_link")
        self.declare_parameter("use_imu", True)
        self.declare_parameter("imu_topic", "/imu/data")
        self.declare_parameter("invert_imu_yaw", False)
        self.declare_parameter("imu_timeout_sec", 0.5)

        cfg = OdomConfig(
            wheel_diameter_m=float(self.get_parameter("wheel_diameter_m").value),
            wheel_separation_m=float(self.get_parameter("wheel_separation_m").value),
            encoder_pulses_per_wheel_rev=int(
                self.get_parameter("encoder_pulses_per_wheel_rev").value
            ),
            use_imu=bool(self.get_parameter("use_imu").value),
            invert_imu_yaw=bool(self.get_parameter("invert_imu_yaw").value),
            imu_timeout_sec=max(
                0.1, float(self.get_parameter("imu_timeout_sec").value)
            ),
        )
        self.odom = DiffDriveOdometry(cfg)
        self.odom_frame_id = str(self.get_parameter("odom_frame_id").value)
        self.base_frame_id = str(self.get_parameter("base_frame_id").value)
        self.max_path_poses = int(self.get_parameter("max_path_poses").value)

        encoder_topic = str(self.get_parameter("encoder_delta_topic").value)
        odom_topic = str(self.get_parameter("odom_topic").value)
        path_topic = str(self.get_parameter("path_topic").value)
        marker_topic = str(self.get_parameter("marker_topic").value)
        imu_topic = str(self.get_parameter("imu_topic").value)
        odom_rate = max(1.0, float(self.get_parameter("odom_publish_rate_hz").value))
        path_rate = max(0.5, float(self.get_parameter("path_publish_rate_hz").value))

        self.odom_pub = self.create_publisher(Odometry, odom_topic, 10)
        self.path_pub = self.create_publisher(Path, path_topic, 10)
        self.marker_pub = self.create_publisher(MarkerArray, marker_topic, 10)
        self.tf_broadcaster = TransformBroadcaster(self)

        self.path = Path()
        self.path.header.frame_id = self.odom_frame_id

        self.create_subscription(Int64MultiArray, encoder_topic, self._on_encoder, 10)
        if cfg.use_imu:
            self.create_subscription(Imu, imu_topic, self._on_imu, 20)

        self.create_timer(1.0 / odom_rate, self._publish_odom_and_tf)
        self.create_timer(1.0 / path_rate, self._publish_path)

        self.get_logger().info(
            f"OdometryNode aktif: {encoder_topic} + IMU({imu_topic if cfg.use_imu else 'off'}) -> {odom_topic}"
        )

    def _on_imu(self, msg: Imu):
        q = msg.orientation
        if self.odom.update_imu(
            q.x, q.y, q.z, q.w, float(msg.angular_velocity.z), time.monotonic()
        ):
            self.get_logger().info("Fusi orientasi IMU BNO055 aktif pada OdometryNode!")
        self._publish_odom_and_tf()

    def _on_encoder(self, msg: Int64MultiArray):
        if len(msg.data) != 2:
            return
        pose = self.odom.update_encoders(
            int(msg.data[0]), int(msg.data[1]), time.monotonic()
        )
        stamp = self.get_clock().now().to_msg()
        pose_stamped = PoseStamped()
        pose_stamped.header.stamp = stamp
        pose_stamped.header.frame_id = self.odom_frame_id
        pose_stamped.pose.position.x = pose.x
        pose_stamped.pose.position.y = pose.y
        half = pose.theta * 0.5
        pose_stamped.pose.orientation.z = math.sin(half)
        pose_stamped.pose.orientation.w = math.cos(half)
        self.path.poses.append(pose_stamped)
        if len(self.path.poses) > self.max_path_poses:
            self.path.poses = self.path.poses[-self.max_path_poses :]
        self._publish_odom_and_tf()

    def _publish_odom_and_tf(self):
        pose = self.odom.pose
        stamp = self.get_clock().now().to_msg()
        half = pose.theta * 0.5
        qz, qw = math.sin(half), math.cos(half)

        odom = Odometry()
        odom.header.stamp = stamp
        odom.header.frame_id = self.odom_frame_id
        odom.child_frame_id = self.base_frame_id
        odom.pose.pose.position.x = pose.x
        odom.pose.pose.position.y = pose.y
        odom.pose.pose.orientation.z = qz
        odom.pose.pose.orientation.w = qw
        odom.twist.twist.linear.x = pose.linear_velocity
        odom.twist.twist.angular.z = pose.angular_velocity
        self.odom_pub.publish(odom)

        tf = TransformStamped()
        tf.header.stamp = stamp
        tf.header.frame_id = self.odom_frame_id
        tf.child_frame_id = self.base_frame_id
        tf.transform.translation.x = pose.x
        tf.transform.translation.y = pose.y
        tf.transform.rotation.z = qz
        tf.transform.rotation.w = qw
        self.tf_broadcaster.sendTransform(tf)

        if self.marker_pub.get_subscription_count() > 0:
            self.marker_pub.publish(
                create_robot_markers(
                    stamp,
                    self.base_frame_id,
                    self.odom.cfg.wheel_separation_m,
                    self.odom.cfg.wheel_diameter_m,
                )
            )

    def _publish_path(self):
        if not self.path.poses:
            return
        self.path.header.stamp = self.get_clock().now().to_msg()
        self.path_pub.publish(self.path)


def main(args=None):
    rclpy.init(args=args)
    node = OdometryNode()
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
