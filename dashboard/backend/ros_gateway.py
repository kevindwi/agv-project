"""Thin ROS 2 Gateway untuk FastAPI Dashboard (100% Typed Topics; zero /joy, zero ramping)."""

from __future__ import annotations

import math
import queue
import threading
import time
from typing import Any

try:
    import rclpy
    from geometry_msgs.msg import Twist
    from nav_msgs.msg import Odometry
    from rclpy.executors import MultiThreadedExecutor
    from rclpy.node import Node
    from rclpy.qos import DurabilityPolicy, HistoryPolicy, QoSProfile, ReliabilityPolicy
    from std_msgs.msg import Bool, Int32, Int64MultiArray

    from agv_interfaces.msg import (
        ControlMode,
        MarkerObservation,
        MissionState,
        ModeRequest,
        MotionStatus,
        SpeedLimits,
    )

    ROS_AVAILABLE = True
except ImportError:
    Node = object  # type: ignore[assignment,misc]
    ROS_AVAILABLE = False

WAYPOINT_TO_ID: dict[str, int] = {
    "CP1": 1,
    "CP2": 2,
    "CP3": 3,
    "CP4": 4,
    "CP5": 5,
    "CP6": 6,
}
ID_TO_WAYPOINT: dict[int, str] = {v: k for k, v in WAYPOINT_TO_ID.items()}

ENCODER_CPR = 900.0
CONTROL_PERIOD_SEC = 0.1

MOTION_STATUS_LABELS: dict[int, str] = {
    0: "STOPPED",
    1: "FOLLOWING",
    2: "SLOWING",
    3: "COASTING",
    4: "CREEPING",
    5: "TURNING",
    6: "SEEKING_LINE",
    7: "COMPLETED",
    8: "FAILED",
    9: "LINE_LOST",
}


class _GatewayNode(Node):  # type: ignore[misc]
    def __init__(self, event_queue: queue.SimpleQueue[dict[str, Any]]) -> None:
        super().__init__("agv_dashboard_gateway")
        self._lock = threading.Lock()
        self._events = event_queue

        self.mode_str = "IDLE"
        self.manual_source_str = "JOYSTICK"
        self.estop = False
        self.joy_connected = False
        self.max_speed = 0.30
        self.failsafe_timeout_ms = 800

        self.linear_vel = 0.0
        self.angular_vel = 0.0
        self.rpm_left = 0.0
        self.rpm_right = 0.0
        self.last_encoder_ts = 0.0

        self.odom_x = 0.0
        self.odom_y = 0.0
        self.odom_yaw_rad = 0.0
        self.odom_received = False

        self.mission_state = "IDLE"
        self.mission_waypoint_id = 1
        self._last_motion_state = -1
        self._last_aruco_id: int | None = None
        self._last_aruco_ts = 0.0

        latched_qos = QoSProfile(
            history=HistoryPolicy.KEEP_LAST,
            depth=1,
            reliability=ReliabilityPolicy.RELIABLE,
            durability=DurabilityPolicy.TRANSIENT_LOCAL,
        )

        # Publishers (100% Typed Topics menuju agv_supervisor_node, cmd_vel_mux_node, & mission_node)
        self.web_cmd_pub = self.create_publisher(Twist, "/cmd_vel_web", 10)
        self.goal_pub = self.create_publisher(Int32, "/mission/goal", 10)
        self.set_mode_pub = self.create_publisher(ModeRequest, "/agv/set_mode", 10)
        self.set_estop_pub = self.create_publisher(Bool, "/agv/set_estop", 10)
        self.update_limits_pub = self.create_publisher(SpeedLimits, "/agv/update_limits", 10)

        # Subscribers
        self.create_subscription(ControlMode, "/agv/control_mode", self._on_control_mode, latched_qos)
        self.create_subscription(Odometry, "/odom", self._on_odom, 10)
        self.create_subscription(Int64MultiArray, "/agv/encoder_delta", self._on_encoder, 10)
        self.create_subscription(MissionState, "/mission/state", self._on_mission_state, 10)
        self.create_subscription(MotionStatus, "/motion/status", self._on_motion_status, 10)
        self.create_subscription(MarkerObservation, "/perception/markers", self._on_marker, 10)

    def _emit_log(self, level: str, message: str) -> None:
        self._events.put({"type": "log", "ts": time.time(), "level": level, "message": message})

    def _on_control_mode(self, msg: ControlMode) -> None:
        if msg.mode == ControlMode.MODE_AUTO:
            mode_str = "AUTO"
        elif msg.mode in (ControlMode.MODE_MANUAL_JOY, ControlMode.MODE_MANUAL_WEB):
            mode_str = "MANUAL"
        else:
            mode_str = "IDLE"
        src_str = "WEB" if msg.manual_source == ControlMode.SOURCE_WEB else "JOYSTICK"

        with self._lock:
            self.mode_str = mode_str
            self.manual_source_str = src_str
            self.estop = bool(msg.estop_active)
            self.joy_connected = bool(msg.joy_connected)
            self.max_speed = round(float(msg.max_linear_speed), 2)
            self.failsafe_timeout_ms = int(msg.failsafe_timeout_ms)

    def _on_odom(self, msg: Odometry) -> None:
        q = msg.pose.pose.orientation
        yaw = math.atan2(
            2.0 * (q.w * q.z + q.x * q.y), 1.0 - 2.0 * (q.y * q.y + q.z * q.z)
        )
        with self._lock:
            self.odom_x = float(msg.pose.pose.position.x)
            self.odom_y = float(msg.pose.pose.position.y)
            self.odom_yaw_rad = yaw
            self.linear_vel = float(msg.twist.twist.linear.x)
            self.angular_vel = float(msg.twist.twist.angular.z)
            self.odom_received = True

    def _on_encoder(self, msg: Int64MultiArray) -> None:
        if len(msg.data) != 2:
            return
        rpm_factor = 60.0 / (ENCODER_CPR * CONTROL_PERIOD_SEC)
        with self._lock:
            self.rpm_left = round(int(msg.data[0]) * rpm_factor, 1)
            self.rpm_right = round(int(msg.data[1]) * rpm_factor, 1)
            self.last_encoder_ts = time.monotonic()

    def _on_mission_state(self, msg: MissionState) -> None:
        m_state = str(msg.state).strip().upper()
        wp_id = int(msg.current_waypoint)
        with self._lock:
            changed = m_state != self.mission_state or wp_id != self.mission_waypoint_id
            self.mission_state = m_state
            self.mission_waypoint_id = wp_id
        if changed:
            level = "ERROR" if m_state == "ERROR" else "INFO"
            wp_label = ID_TO_WAYPOINT.get(wp_id, f"CP{wp_id}") if wp_id > 0 else "-"
            self._emit_log(level, f"[Mission] State={m_state}, Target={wp_label}")

    def _on_motion_status(self, msg: MotionStatus) -> None:
        code = int(msg.state)
        with self._lock:
            changed = code != self._last_motion_state
            self._last_motion_state = code
        if changed:
            label = MOTION_STATUS_LABELS.get(code, str(code))
            level = "WARN" if code in (8, 9) else "INFO"
            extra = f" ({msg.detail})" if msg.detail else ""
            self._emit_log(level, f"[Motion] {label}{extra}")

    def _on_marker(self, msg: MarkerObservation) -> None:
        marker_id = int(msg.id)
        now = time.monotonic()
        with self._lock:
            should_log = marker_id != self._last_aruco_id or (now - self._last_aruco_ts) > 2.5
            if should_log:
                self._last_aruco_id = marker_id
                self._last_aruco_ts = now
        if should_log:
            self._emit_log(
                "INFO",
                f"[ArUco] ID {marker_id} terdeteksi (Z={msg.distance_m:.2f}m, X={msg.lateral_offset_m:+.2f}m)",
            )

    def snapshot(self) -> dict[str, Any]:
        now = time.monotonic()
        with self._lock:
            rpm_l, rpm_r = (
                (0.0, 0.0)
                if (now - self.last_encoder_ts) > 0.35
                else (self.rpm_left, self.rpm_right)
            )
            map_x = max(0.3, min(9.7, 2.2 + self.odom_y * (5.6 / 2.0)))
            map_y = max(0.3, min(5.7, 5.0 - self.odom_x * (2.0 / 1.5)))
            heading_deg = (270.0 + math.degrees(self.odom_yaw_rad)) % 360.0
            wp_label = ID_TO_WAYPOINT.get(
                self.mission_waypoint_id, f"CP{self.mission_waypoint_id}"
            )
            return {
                "mode": self.mode_str,
                "manual_source": self.manual_source_str,
                "joy_connected": self.joy_connected,
                "estop": self.estop,
                "ros_active": True,
                "mission_state": self.mission_state,
                "failsafe_triggered": False,
                "linear": round(self.linear_vel, 2),
                "angular": round(self.angular_vel, 2),
                "rpm_left": rpm_l,
                "rpm_right": rpm_r,
                "x": round(map_x, 2) if self.odom_received else 2.2,
                "y": round(map_y, 2) if self.odom_received else 5.0,
                "heading": round(heading_deg, 1) if self.odom_received else 270.0,
                "active_waypoint": wp_label,
                "max_speed": self.max_speed,
                "failsafe_timeout_ms": self.failsafe_timeout_ms,
            }

    def publish_set_mode(
        self, mode_str: str | None = None, source_str: str | None = None
    ) -> None:
        msg = ModeRequest()
        mode_map = {
            "IDLE": ModeRequest.MODE_IDLE,
            "AUTO": ModeRequest.MODE_AUTO,
            "MANUAL": ModeRequest.MODE_MANUAL,
        }
        src_map = {
            "JOYSTICK": ModeRequest.SOURCE_JOYSTICK,
            "WEB": ModeRequest.SOURCE_WEB,
        }
        msg.mode = mode_map.get(mode_str or "", ModeRequest.MODE_UNCHANGED)
        msg.manual_source = src_map.get(source_str or "", ModeRequest.SOURCE_UNCHANGED)
        self.set_mode_pub.publish(msg)

    def publish_set_estop(self, active: bool) -> None:
        if active:
            self.web_cmd_pub.publish(Twist())
        self.set_estop_pub.publish(Bool(data=bool(active)))

    def publish_update_limits(self, max_speed: float, failsafe_timeout_ms: int) -> None:
        msg = SpeedLimits()
        msg.max_linear_speed = float(max_speed)
        msg.failsafe_timeout_ms = int(failsafe_timeout_ms)
        self.update_limits_pub.publish(msg)

    def publish_web_cmd_vel(self, linear_x: float, angular_z: float) -> None:
        msg = Twist()
        msg.linear.x = float(linear_x)
        msg.angular.z = float(angular_z)
        self.web_cmd_pub.publish(msg)

    def publish_mission_goal(self, waypoint_label: str) -> int | None:
        key = waypoint_label.strip().upper()
        wp_id = WAYPOINT_TO_ID.get(key)
        if wp_id is None and key.startswith("CP"):
            try:
                wp_id = int(key[2:])
            except ValueError:
                wp_id = None
        if wp_id is not None:
            self.goal_pub.publish(Int32(data=wp_id))
        return wp_id


class RosGatewayManager:
    """Mengelola node ROS 2 tipis di background thread agar FastAPI tetap non-blocking."""

    def __init__(self) -> None:
        self.running = False
        self.events: queue.SimpleQueue[dict[str, Any]] = queue.SimpleQueue()
        self._node: _GatewayNode | None = None
        self._executor: Any = None
        self._thread: threading.Thread | None = None

    def start(self) -> bool:
        if not ROS_AVAILABLE or self.running:
            return False
        try:
            if not rclpy.ok():
                rclpy.init()
            self._node = _GatewayNode(self.events)
            self._executor = MultiThreadedExecutor(num_threads=2)
            self._executor.add_node(self._node)
            self.running = True
            self._thread = threading.Thread(target=self._spin_loop, daemon=True)
            self._thread.start()
            return True
        except Exception as exc:
            self.events.put(
                {
                    "type": "log",
                    "ts": time.time(),
                    "level": "WARN",
                    "message": f"ROS 2 gateway gagal start ({exc}); memakai mode simulasi.",
                }
            )
            self.running = False
            return False

    def _spin_loop(self) -> None:
        try:
            while self.running and rclpy.ok():
                self._executor.spin_once(timeout_sec=0.05)
        except Exception:
            pass

    def stop(self) -> None:
        self.running = False
        if self._node is not None:
            try:
                self._node.publish_web_cmd_vel(0.0, 0.0)
            except Exception:
                pass
        if self._thread is not None and self._thread.is_alive():
            self._thread.join(timeout=1.0)
        if self._executor is not None:
            try:
                self._executor.shutdown()
            except Exception:
                pass
        if self._node is not None:
            try:
                self._node.destroy_node()
            except Exception:
                pass
        if ROS_AVAILABLE and rclpy.ok():
            try:
                rclpy.shutdown()
            except Exception:
                pass

    def drain_events(self) -> list[dict[str, Any]]:
        items: list[dict[str, Any]] = []
        while True:
            try:
                items.append(self.events.get_nowait())
            except queue.Empty:
                break
        return items

    def get_snapshot(self) -> dict[str, Any] | None:
        if not self.running or self._node is None:
            return None
        return self._node.snapshot()

    def set_mode(self, mode_str: str) -> None:
        if self.running and self._node is not None:
            self._node.publish_set_mode(mode_str=mode_str.upper())

    def set_manual_source(self, source_str: str) -> None:
        if self.running and self._node is not None:
            self._node.publish_set_mode(source_str=source_str.upper())

    def set_estop(self, active: bool) -> None:
        if self.running and self._node is not None:
            self._node.publish_set_estop(active)

    def update_limits(self, max_speed: float, failsafe_timeout_ms: int) -> None:
        if self.running and self._node is not None:
            self._node.publish_update_limits(max_speed, failsafe_timeout_ms)

    def send_web_cmd_vel(self, linear_x: float, angular_z: float) -> None:
        if self.running and self._node is not None:
            self._node.publish_web_cmd_vel(linear_x, angular_z)

    def send_mission_goal(self, waypoint_label: str) -> int | None:
        if self.running and self._node is not None:
            return self._node.publish_mission_goal(waypoint_label)
        return None
