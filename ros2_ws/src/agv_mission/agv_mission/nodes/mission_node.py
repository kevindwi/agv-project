"""Humble Node misi: menghubungkan topik ROS 2 ke MissionFSM murni Python."""

import os
import time

from ament_index_python.packages import get_package_share_directory
import rclpy
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node
from std_msgs.msg import Empty, Int32

from agv_interfaces.msg import (
    MarkerObservation,
    MissionState,
    MotionCommand,
    MotionStatus,
)
from agv_mission.core.graph_planner import TrackGraphPlanner
from agv_mission.core.mission_fsm import MissionConfig, MissionFSM, MotionOrder
from agv_mission.core.route_manager import RouteManager


class MissionNode(Node):
    def __init__(self):
        super().__init__("mission_node")

        self.declare_parameter("confirm_frames", 3)
        self.declare_parameter("trigger_distance_m", 0.70)
        self.declare_parameter("creep_distance_m", 0.66)
        self.declare_parameter("use_dynamic_creep", True)
        self.declare_parameter("camera_offset_m", 0.45)
        self.declare_parameter("camera_pitch_deg", 65.0)
        self.declare_parameter("center_tolerance_m", 0.05)
        self.declare_parameter("slow_distance_m", 2.00)
        self.declare_parameter("detection_timeout_sec", 1.5)
        self.declare_parameter("route_ids", [1, 2, 3])
        self.declare_parameter("route_actions", ["straight", "left", "stop"])
        self.declare_parameter("topological_mode", True)
        self.declare_parameter("initial_checkpoint", 1)
        self.declare_parameter("initial_heading", "S")
        self.declare_parameter("transit_hold_sec", 0.8)
        self.declare_parameter("fail_on_line_lost", False)
        self.declare_parameter("slow_down_on_approach", False)
        self.declare_parameter("creep_with_slow_speed", False)
        self.declare_parameter("graph_config_path", "")

        self.declare_parameter("goal_topic", "/mission/goal")
        self.declare_parameter("abort_topic", "/mission/abort")
        self.declare_parameter("marker_topic", "/perception/markers")
        self.declare_parameter("motion_command_topic", "/motion/command")
        self.declare_parameter("motion_status_topic", "/motion/status")
        self.declare_parameter("state_topic", "/mission/state")

        cfg = MissionConfig(
            topological_mode=bool(self.get_parameter("topological_mode").value),
            initial_checkpoint=int(self.get_parameter("initial_checkpoint").value),
            initial_heading=str(self.get_parameter("initial_heading").value),
            creep_distance_m=max(
                0.0, float(self.get_parameter("creep_distance_m").value)
            ),
            use_dynamic_creep=bool(self.get_parameter("use_dynamic_creep").value),
            camera_offset_m=max(
                0.0, float(self.get_parameter("camera_offset_m").value)
            ),
            camera_pitch_deg=float(self.get_parameter("camera_pitch_deg").value),
            transit_hold_sec=max(
                0.0, float(self.get_parameter("transit_hold_sec").value)
            ),
            fail_on_line_lost=bool(self.get_parameter("fail_on_line_lost").value),
            slow_down_on_approach=bool(
                self.get_parameter("slow_down_on_approach").value
            ),
            creep_with_slow_speed=bool(
                self.get_parameter("creep_with_slow_speed").value
            ),
        )

        route_mgr = RouteManager(
            route_ids=[int(x) for x in self.get_parameter("route_ids").value],
            route_actions=[str(x) for x in self.get_parameter("route_actions").value],
            confirm_frames=int(self.get_parameter("confirm_frames").value),
            detection_timeout_sec=float(
                self.get_parameter("detection_timeout_sec").value
            ),
            trigger_distance_m=float(self.get_parameter("trigger_distance_m").value),
            slow_distance_m=float(self.get_parameter("slow_distance_m").value),
            center_tolerance_m=float(self.get_parameter("center_tolerance_m").value),
        )

        planner = None
        if cfg.topological_mode:
            graph_path = str(self.get_parameter("graph_config_path").value).strip()
            if not graph_path:
                graph_path = os.path.join(
                    get_package_share_directory("agv_bringup"),
                    "config",
                    "track_graph.yaml",
                )
            planner = TrackGraphPlanner.from_yaml(graph_path)

        self.fsm = MissionFSM(cfg, route_mgr, planner)
        self._last_state_pub = 0.0

        self.motion_pub = self.create_publisher(
            MotionCommand, str(self.get_parameter("motion_command_topic").value), 10
        )
        self.state_pub = self.create_publisher(
            MissionState, str(self.get_parameter("state_topic").value), 10
        )

        self.create_subscription(
            Int32, str(self.get_parameter("goal_topic").value), self._on_goal, 10
        )
        self.create_subscription(
            Empty, str(self.get_parameter("abort_topic").value), self._on_abort, 10
        )
        self.create_subscription(
            MarkerObservation,
            str(self.get_parameter("marker_topic").value),
            self._on_marker,
            10,
        )
        self.create_subscription(
            MotionStatus,
            str(self.get_parameter("motion_status_topic").value),
            self._on_motion_status,
            10,
        )
        self.create_timer(0.1, self._tick)

        self._dispatch(self.fsm.startup_order(), "MissionNode v2 siap.")

    def _dispatch(self, order: MotionOrder | None, log_msg: str | None = None):
        if log_msg:
            if log_msg.startswith("ERROR:"):
                self.get_logger().error(log_msg)
            else:
                self.get_logger().info(log_msg)
        if order is not None:
            msg = MotionCommand()
            msg.command_id = order.command_id
            msg.command = order.command
            msg.target_distance_m = float(order.target_distance_m)
            msg.use_slow_speed = bool(order.use_slow_speed)
            self.motion_pub.publish(msg)
            self._publish_state()

    def _publish_state(self):
        msg = MissionState()
        msg.state = self.fsm.state
        msg.current_waypoint = int(self.fsm.active_waypoint)
        self.state_pub.publish(msg)
        self._last_state_pub = time.monotonic()

    def _on_goal(self, msg: Int32):
        order, log_msg = self.fsm.request_goal(int(msg.data))
        self._dispatch(order, log_msg)

    def _on_abort(self, _msg: Empty):
        order, log_msg = self.fsm.abort()
        self._dispatch(order, log_msg)

    def _on_marker(self, msg: MarkerObservation):
        order, log_msg = self.fsm.on_marker(
            int(msg.id),
            float(msg.distance_m),
            float(msg.lateral_offset_m),
            bool(msg.pose_valid),
            time.monotonic(),
        )
        self._dispatch(order, log_msg)

    def _on_motion_status(self, msg: MotionStatus):
        order, log_msg = self.fsm.on_motion_status(
            int(msg.command_id), int(msg.state), str(msg.detail), time.monotonic()
        )
        self._dispatch(order, log_msg)

    def _tick(self):
        now = time.monotonic()
        order, log_msg = self.fsm.tick(now)
        self._dispatch(order, log_msg)
        if (now - self._last_state_pub) >= 0.5:
            self._publish_state()

    def destroy_node(self):
        try:
            order, _ = self.fsm.abort()
            self._dispatch(order)
        except Exception:
            pass
        super().destroy_node()


def main(args=None):
    rclpy.init(args=args)
    node = MissionNode()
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
