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
    from sensor_msgs.msg import Joy
    from std_msgs.msg import Float32, Int32, Int64MultiArray, String

    try:
        from agv_interfaces.msg import ArucoDetection, MissionState
        AGV_INTERFACES_AVAILABLE = True
    except ImportError:
        ArucoDetection = None
        MissionState = None
        AGV_INTERFACES_AVAILABLE = False

    ROS_AVAILABLE = True
except ImportError:
    Node = object  # type: ignore[assignment,misc]
    ROS_AVAILABLE = False
    AGV_INTERFACES_AVAILABLE = False


# Mapping label UI -> integer ID pada /mission/goal (sesuai track_graph.yaml).
WAYPOINT_TO_ID: dict[str, int] = {
    "CP1": 1,
    "CP2": 2,
    "CP3": 3,
    "CP4": 4,
    "CP5": 5,
    "CP6": 6,
}
ID_TO_WAYPOINT: dict[int, str] = {v: k for k, v in WAYPOINT_TO_ID.items()}

# Parameter fisik dari docs/hardware.md (tidak mengubah ros2_ws)
ENCODER_CPR = 900.0
CONTROL_PERIOD_SEC = 0.1  # 100 ms


class _AgvBridgeNode(Node):  # type: ignore[misc]
    def __init__(self, event_queue: queue.SimpleQueue[dict[str, Any]]) -> None:
        super().__init__("agv_dashboard_bridge")
        self._lock = threading.Lock()
        self._events = event_queue

        # State terbaru dari topik ROS 2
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
        self.line_state = ""
        self.last_joy_ts = 0.0
        self._last_aruco_id: int | None = None
        self._last_aruco_ts = 0.0
        self._prev_joy_buttons: list[int] = []
        self._joy_deadman_active = False
        self._mux_active = False
        self._teleop_joy_active = False
        self._last_mux_check = 0.0

        # Publishers (terpisah per sumber agar tidak bentrok dengan joystick & auto via cmd_vel_mux_node)
        self.cmd_vel_pub = self.create_publisher(Twist, "/cmd_vel_web", 10)
        self.joy_cmd_vel_pub = self.create_publisher(Twist, "/cmd_vel_joy", 10)
        self.estop_cmd_vel_pub = self.create_publisher(Twist, "/cmd_vel", 10)
        self.control_mode_pub = self.create_publisher(String, "/agv/control_mode", 10)
        self.max_speed_pub = self.create_publisher(Float32, "/agv/max_speed", 10)
        self.failsafe_pub = self.create_publisher(Int32, "/agv/failsafe_timeout_ms", 10)
        self.mission_ctrl_pub = self.create_publisher(String, "/mission/control", 10)
        self.mission_goal_pub = self.create_publisher(Int32, "/mission/goal", 10)

        # Subscribers
        self.create_subscription(Odometry, "/odom", self._on_odom, 10)
        self.create_subscription(Int64MultiArray, "/agv/encoder_delta", self._on_encoder, 10)
        self.create_subscription(String, "/line_follower/state", self._on_line_state, 10)
        self.create_subscription(Joy, "/joy", self._on_joy, 10)

        if AGV_INTERFACES_AVAILABLE and MissionState is not None:
            self.create_subscription(MissionState, "/mission/state", self._on_mission_state, 10)
        if AGV_INTERFACES_AVAILABLE and ArucoDetection is not None:
            self.create_subscription(ArucoDetection, "/aruco/detection", self._on_aruco, 10)

    def _emit_log(self, level: str, message: str) -> None:
        self._events.put({"type": "log", "ts": time.time(), "level": level, "message": message})

    def _on_odom(self, msg: Odometry) -> None:
        q = msg.pose.pose.orientation
        yaw = math.atan2(
            2.0 * (q.w * q.z + q.x * q.y),
            1.0 - 2.0 * (q.y * q.y + q.z * q.z),
        )
        with self._lock:
            self.odom_x = float(msg.pose.pose.position.x)
            self.odom_y = float(msg.pose.pose.position.y)
            self.odom_yaw_rad = yaw
            self.linear_vel = float(msg.twist.twist.linear.x)
            self.angular_vel = float(msg.twist.twist.angular.z)
            self.odom_received = True

    def _on_encoder(self, msg: Int64MultiArray) -> None:
        """Mengonversi delta encoder bertanda `[left_ticks, right_ticks]` menjadi RPM roda.

        Menggunakan `ENCODER_CPR = 900` ticks/rev pada periode kontrol `0.1 s`
        (`+` putaran maju, `-` putaran mundur, satuan [rpm]).
        """
        if len(msg.data) != 2:
            return
        left_ticks, right_ticks = int(msg.data[0]), int(msg.data[1])
        # RPM = (ticks / 900) / (0.1 s / 60) = ticks * (60 / 90)
        rpm_factor = 60.0 / (ENCODER_CPR * CONTROL_PERIOD_SEC)
        with self._lock:
            self.rpm_left = round(left_ticks * rpm_factor, 1)
            self.rpm_right = round(right_ticks * rpm_factor, 1)
            self.last_encoder_ts = time.monotonic()

    def _on_line_state(self, msg: String) -> None:
        val = msg.data.strip().upper()
        with self._lock:
            changed = val != self.line_state
            self.line_state = val
        if changed and val:
            level = "WARN" if val in {"LINE_LOST", "TURN_FAILED"} else "INFO"
            self._emit_log(level, f"[LineFollower] Status: {val}")

    def _on_mission_state(self, msg: Any) -> None:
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

    def _on_aruco(self, msg: Any) -> None:
        marker_id = int(msg.id)
        dist = float(msg.distance_m)
        now = time.monotonic()
        with self._lock:
            should_log = marker_id != self._last_aruco_id or (now - self._last_aruco_ts) > 2.5
            if should_log:
                self._last_aruco_id = marker_id
                self._last_aruco_ts = now
        if should_log:
            self._emit_log("INFO", f"[ArUco] Marker ID {marker_id} terdeteksi ({dist:.2f} m)")

    def _on_joy(self, msg: Any) -> None:
        """Menerjemahkan `/joy` gamepad Rexus Asta GX150 V2 menjadi aksi keselamatan & kecepatan.

        - Mendeteksi otomatis layout 15-tombol (HID: `LB=6, RB=7, B=1, X=3, Y=4, Back=10, Start=11`)
          vs 11-tombol (XInput: `LB=4, RB=5, B=1, X=2, Y=3, Back=6, Start=7`).
        - Memancarkan edge-triggered event mode & E-Stop (`B` = E-Stop, `X` = lepas E-Stop).
        - Mewajibkan tombol deadman (`LB` normal / `RB` turbo) ditekan untuk mengeluarkan
          perintah `gamepad_vel` ternormalisasi (`+` maju, `+` CCW/kiri); saat dilepas,
          langsung mengirim event `active=False` (kecepatan 0).
        """
        with self._lock:
            self.last_joy_ts = time.monotonic()
        buttons = [int(b) for b in msg.buttons]
        axes = [float(a) for a in msg.axes]

        # Auto-detect mapping tombol: HID/Android (15 tombol: LB=6, RB=7) vs XInput (11 tombol: LB=4, RB=5)
        if len(buttons) >= 14:
            btn_b, btn_x, btn_y = 1, 3, 4
            btn_lb, btn_rb = 6, 7
            btn_back, btn_start = 10, 11
        else:
            btn_b, btn_x, btn_y = 1, 2, 3
            btn_lb, btn_rb = 4, 5
            btn_back, btn_start = 6, 7

        def pressed(idx: int) -> bool:
            cur = buttons[idx] if idx < len(buttons) else 0
            prv = self._prev_joy_buttons[idx] if idx < len(self._prev_joy_buttons) else 0
            return cur == 1 and prv == 0

        if pressed(btn_b):  # Tombol B -> E-STOP
            self._events.put({"type": "gamepad_action", "action": "estop_on"})
        elif pressed(btn_x):  # Tombol X -> Lepas E-STOP
            self._events.put({"type": "gamepad_action", "action": "estop_off"})
        elif pressed(btn_y):  # Tombol Y -> Mode AUTO
            self._events.put({"type": "gamepad_action", "action": "mode_auto"})
        elif pressed(btn_back):  # Tombol Back -> Mode IDLE
            self._events.put({"type": "gamepad_action", "action": "mode_idle"})
        elif pressed(btn_start):  # Tombol Start -> Mode MANUAL
            self._events.put({"type": "gamepad_action", "action": "mode_manual"})

        lb = (buttons[btn_lb] == 1) if len(buttons) > btn_lb else False
        rb = (buttons[btn_rb] == 1) if len(buttons) > btn_rb else False
        deadman = lb or rb

        if deadman:
            lin_axis = axes[1] if len(axes) > 1 else 0.0
            ang_axis = axes[0] if len(axes) > 0 else 0.0
            if abs(lin_axis) < 0.05 and len(axes) > 7:
                lin_axis = axes[7]
            if abs(ang_axis) < 0.05 and len(axes) > 6:
                ang_axis = axes[6]
            self._joy_deadman_active = True
            self._events.put(
                {
                    "type": "gamepad_vel",
                    "active": True,
                    "turbo": rb,
                    "lin_norm": lin_axis,
                    "ang_norm": ang_axis,
                }
            )
        elif self._joy_deadman_active:
            self._joy_deadman_active = False
            self._events.put(
                {
                    "type": "gamepad_vel",
                    "active": False,
                    "turbo": False,
                    "lin_norm": 0.0,
                    "ang_norm": 0.0,
                }
            )

        self._prev_joy_buttons = buttons

    def snapshot(self) -> dict[str, Any]:
        now = time.monotonic()
        with self._lock:
            # Jika tidak ada encoder delta > 0.35s, anggap RPM 0
            if now - self.last_encoder_ts > 0.35:
                rpm_l = 0.0
                rpm_r = 0.0
            else:
                rpm_l = self.rpm_left
                rpm_r = self.rpm_right

            # Peta kanvas MiniMap: start CP1 (2.2, 5.0) menghadap Selatan (270 deg).
            # /odom: +x = maju (Selatan -> -map_y), +y = kiri robot (Timur -> +map_x).
            map_x = max(0.3, min(9.7, 2.2 + self.odom_y * (5.6 / 2.0)))
            map_y = max(0.3, min(5.7, 5.0 - self.odom_x * (2.0 / 1.5)))
            heading_deg = (270.0 + math.degrees(self.odom_yaw_rad)) % 360.0

            return {
                "odom_received": self.odom_received,
                "linear": round(self.linear_vel, 2),
                "angular": round(self.angular_vel, 2),
                "rpm_left": rpm_l,
                "rpm_right": rpm_r,
                "x": round(map_x, 2),
                "y": round(map_y, 2),
                "heading": round(heading_deg, 1),
                "mission_state": self.mission_state,
                "mission_waypoint_id": self.mission_waypoint_id,
                "line_state": self.line_state,
                "joy_connected": (now - self.last_joy_ts) <= 3.0,
                "mux_active": self.is_mux_active(),
                "teleop_joy_active": self._teleop_joy_active,
            }

    def is_mux_active(self) -> bool:
        """Mendeteksi keberadaan `cmd_vel_mux_node` & `teleop_twist_joy_node` tiap 1 s untuk routing aman."""
        now = time.monotonic()
        if now - self._last_mux_check >= 1.0:
            self._last_mux_check = now
            try:
                names = set(self.get_node_names())
                self._mux_active = "cmd_vel_mux_node" in names
                self._teleop_joy_active = "teleop_twist_joy_node" in names
            except Exception:
                self._mux_active = False
                self._teleop_joy_active = False
        return self._mux_active

    def publish_cmd_vel(self, linear_x: float, angular_z: float) -> None:
        """Menerbitkan perintah manual Web (`linear_x` [m/s], `angular_z` [rad/s]) ke `/cmd_vel_web` atau fallback `/cmd_vel`."""
        msg = Twist()
        msg.linear.x = float(linear_x)
        msg.angular.z = float(angular_z)
        # Jika cmd_vel_mux_node aktif, kirim ke /cmd_vel_web; jika tidak, fallback ke /cmd_vel.
        if self.is_mux_active():
            self.cmd_vel_pub.publish(msg)
        else:
            self.estop_cmd_vel_pub.publish(msg)

    def publish_joy_cmd_vel(self, linear_x: float, angular_z: float) -> None:
        """Menerbitkan perintah manual Joystick (`linear_x` [m/s], `angular_z` [rad/s]) ke `/cmd_vel_joy` atau fallback `/cmd_vel`."""
        msg = Twist()
        msg.linear.x = float(linear_x)
        msg.angular.z = float(angular_z)
        # Jika cmd_vel_mux_node aktif (tanpa teleop_twist_joy_node), kirim ke /cmd_vel_joy;
        # jika tanpa mux, fallback langsung ke /cmd_vel.
        if self.is_mux_active():
            self.joy_cmd_vel_pub.publish(msg)
        else:
            self.estop_cmd_vel_pub.publish(msg)

    def publish_control_mode(self, mode_str: str) -> None:
        self.control_mode_pub.publish(String(data=mode_str.strip().upper()))

    def publish_limits(self, max_speed: float, failsafe_timeout_ms: int) -> None:
        self.max_speed_pub.publish(Float32(data=float(max_speed)))
        self.failsafe_pub.publish(Int32(data=int(failsafe_timeout_ms)))

    def publish_estop_stop(self) -> None:
        """Mengirim `Twist()` nol serentak ke `/cmd_vel_web` dan `/cmd_vel` sebagai henti darurat redundan."""
        stop_msg = Twist()
        self.cmd_vel_pub.publish(stop_msg)
        self.estop_cmd_vel_pub.publish(stop_msg)

    def publish_mission_control(self, command: str) -> None:
        self.mission_ctrl_pub.publish(String(data=command.upper()))

    def publish_mission_goal(self, waypoint_label: str) -> int | None:
        wp_id = WAYPOINT_TO_ID.get(waypoint_label.upper())
        if wp_id is None and waypoint_label.upper().startswith("CP"):
            try:
                wp_id = int(waypoint_label[2:])
            except ValueError:
                wp_id = None
        if wp_id is not None:
            self.mission_goal_pub.publish(Int32(data=wp_id))
        return wp_id


class RosBridgeManager:
    """Mengelola node rclpy di background thread agar FastAPI tetap non-blocking."""

    def __init__(self) -> None:
        self.available = ROS_AVAILABLE
        self.running = False
        self.events: queue.SimpleQueue[dict[str, Any]] = queue.SimpleQueue()
        self._node: _AgvBridgeNode | None = None
        self._executor: Any = None
        self._thread: threading.Thread | None = None

    def start(self) -> bool:
        if not ROS_AVAILABLE or self.running:
            return False
        try:
            if not rclpy.ok():
                rclpy.init()
            self._node = _AgvBridgeNode(self.events)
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
                    "message": f"ROS 2 bridge gagal start ({exc}); memakai mode simulasi.",
                }
            )
            self.available = False
            self.running = False
            return False

    def _spin_loop(self) -> None:
        try:
            while self.running and rclpy.ok():
                self._executor.spin_once(timeout_sec=0.05)
        except Exception:
            pass

    def stop(self) -> None:
        """Shutdown fail-safe: setel mode ke `IDLE` dan kirim stop darurat sebelum menutup node ROS 2."""
        self.running = False
        if self._node is not None:
            try:
                self._node.publish_control_mode("IDLE")
                self._node.publish_estop_stop()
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

    def send_cmd_vel(self, linear_x: float, angular_z: float) -> None:
        if self.running and self._node is not None:
            self._node.publish_cmd_vel(linear_x, angular_z)

    def send_joy_cmd_vel(self, linear_x: float, angular_z: float) -> None:
        if self.running and self._node is not None:
            self._node.publish_joy_cmd_vel(linear_x, angular_z)

    def send_control_mode(self, mode_str: str) -> None:
        if self.running and self._node is not None:
            self._node.publish_control_mode(mode_str)

    def send_limits(self, max_speed: float, failsafe_timeout_ms: int) -> None:
        if self.running and self._node is not None:
            self._node.publish_limits(max_speed, failsafe_timeout_ms)

    def send_estop_stop(self) -> None:
        if self.running and self._node is not None:
            self._node.publish_estop_stop()

    def send_mission_control(self, command: str) -> None:
        if self.running and self._node is not None:
            self._node.publish_mission_control(command)

    def send_mission_goal(self, waypoint_label: str) -> int | None:
        if self.running and self._node is not None:
            return self._node.publish_mission_goal(waypoint_label)
        return None
