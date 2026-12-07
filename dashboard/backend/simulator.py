"""Mode simulasi offline terisolasi (digunakan hanya saat rclpy tidak tersedia di laptop dev)."""

from __future__ import annotations

from dataclasses import dataclass, field
import math
import time
from typing import Any


@dataclass
class OfflineSimulator:
    mode: str = "IDLE"
    manual_source: str = "JOYSTICK"
    estop: bool = False
    linear_vel: float = 0.0
    angular_vel: float = 0.0
    target_linear: float = 0.0
    target_angular: float = 0.0
    pos_x: float = 2.2
    pos_y: float = 5.0
    heading_deg: float = 270.0
    active_waypoint: str = "CP1"
    mission_state: str = "IDLE"
    max_speed: float = 0.30
    failsafe_timeout_ms: int = 800
    failsafe_triggered: bool = False
    last_cmd_ts: float = field(default_factory=time.monotonic)
    _t0: float = field(default_factory=time.monotonic)

    def set_mode(self, mode: str) -> None:
        if mode in {"IDLE", "MANUAL", "AUTO"}:
            self.mode = mode
            self.target_linear = 0.0
            self.target_angular = 0.0
            self.linear_vel = 0.0
            self.angular_vel = 0.0
            self.failsafe_triggered = False
            self.last_cmd_ts = time.monotonic()

    def set_manual_source(self, source: str) -> None:
        if source in {"JOYSTICK", "WEB"}:
            self.manual_source = source
            self.target_linear = 0.0
            self.target_angular = 0.0

    def set_estop(self, active: bool) -> None:
        self.estop = bool(active)
        if self.estop:
            self.target_linear = 0.0
            self.target_angular = 0.0
            self.linear_vel = 0.0
            self.angular_vel = 0.0

    def set_cmd_vel(self, linear: float, angular: float) -> None:
        self.last_cmd_ts = time.monotonic()
        self.failsafe_triggered = False
        if self.mode == "MANUAL" and self.manual_source == "WEB" and not self.estop:
            self.target_linear = max(-self.max_speed, min(self.max_speed, linear))
            self.target_angular = max(-1.5, min(1.5, angular))

    def heartbeat(self) -> None:
        self.last_cmd_ts = time.monotonic()

    def set_waypoint(self, wp_id: str) -> None:
        if wp_id and self.mode == "AUTO" and not self.estop:
            self.active_waypoint = wp_id

    def update_limits(self, max_speed: float, failsafe_timeout_ms: int) -> None:
        self.max_speed = max(0.05, min(3.0, max_speed))
        self.failsafe_timeout_ms = max(100, min(5000, failsafe_timeout_ms))

    def step(self, dt: float) -> dict[str, Any]:
        now = time.monotonic()
        elapsed = now - self._t0

        if self.estop:
            self.linear_vel = 0.0
            self.angular_vel = 0.0
            self.mission_state = "ESTOP"
        elif self.mode == "AUTO":
            self.mission_state = "NAVIGATING"
            self.linear_vel = round(0.22 + 0.05 * math.sin(elapsed * 0.8), 2)
            self.angular_vel = round(0.15 * math.cos(elapsed * 0.5), 2)
            self.heading_deg = (self.heading_deg + self.angular_vel * 8.0) % 360.0
            rad = math.radians(self.heading_deg)
            self.pos_x = max(0.5, min(9.5, self.pos_x + math.cos(rad) * self.linear_vel * dt))
            self.pos_y = max(0.5, min(5.5, self.pos_y + math.sin(rad) * self.linear_vel * dt))
        elif self.mode == "MANUAL":
            self.mission_state = "MANUAL"
            if (now - self.last_cmd_ts) * 1000.0 > self.failsafe_timeout_ms:
                self.target_linear = 0.0
                self.target_angular = 0.0
                if self.linear_vel != 0.0 or self.angular_vel != 0.0:
                    self.failsafe_triggered = True
            self.linear_vel = self.target_linear
            self.angular_vel = self.target_angular
            rad = math.radians(self.heading_deg)
            self.heading_deg = (self.heading_deg + self.angular_vel * 25.0 * dt) % 360.0
            self.pos_x = max(0.5, min(9.5, self.pos_x + math.cos(rad) * self.linear_vel * dt))
            self.pos_y = max(0.5, min(5.5, self.pos_y + math.sin(rad) * self.linear_vel * dt))
        else:
            self.mission_state = "IDLE"
            self.linear_vel = 0.0
            self.angular_vel = 0.0

        base_rpm = self.linear_vel * 120.0
        diff_rpm = self.angular_vel * 35.0
        return {
            "mode": self.mode,
            "manual_source": self.manual_source,
            "joy_connected": False,
            "estop": self.estop,
            "ros_active": False,
            "mission_state": self.mission_state,
            "failsafe_triggered": self.failsafe_triggered,
            "linear": round(self.linear_vel, 2),
            "angular": round(self.angular_vel, 2),
            "rpm_left": round(base_rpm - diff_rpm, 1),
            "rpm_right": round(base_rpm + diff_rpm, 1),
            "x": round(self.pos_x, 2),
            "y": round(self.pos_y, 2),
            "heading": round(self.heading_deg, 1),
            "active_waypoint": self.active_waypoint,
            "max_speed": self.max_speed,
            "failsafe_timeout_ms": self.failsafe_timeout_ms,
        }
