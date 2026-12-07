"""Pengendali manuver belok berbasis yaw IMU/odometri + penguncian garis cabang (LCTT)."""

import math
import time
from typing import Optional, Tuple


def angle_distance(angle: float, reference: float) -> float:
    """Hitung selisih sudut terpendek dalam rentang [-pi, pi]."""
    return math.atan2(math.sin(angle - reference), math.cos(angle - reference))


class TurnManeuverController:
    """Mengelola state manuver rotasi di tempat dan pencarian garis cabang (LCTT + sweep 2 arah)."""

    def __init__(
        self,
        turn_angle_rad: float = 1.55,
        turn_speed_radps: float = 0.45,
        min_turn_speed_radps: float = 0.22,
        yaw_kp: float = 1.2,
        seek_kp: float = 0.45,
        seek_kd: float = 0.06,
        turn_timeout_sec: float = 20.0,
        reacquire_frames: int = 2,
        reacquire_error_threshold: float = 0.25,
        reacquire_search_angle_rad: float = 0.60,
    ):
        self.turn_angle = abs(turn_angle_rad)
        self.turn_speed = max(0.05, abs(turn_speed_radps))
        self.min_turn_speed = min(self.turn_speed, max(0.05, abs(min_turn_speed_radps)))
        self.yaw_kp = max(0.1, float(yaw_kp))
        self.seek_kp = max(0.05, float(seek_kp))
        self.seek_kd = max(0.0, float(seek_kd))
        self.turn_timeout = max(1.0, turn_timeout_sec)
        self.reacquire_frames = max(1, reacquire_frames)
        self.reacquire_error_threshold = reacquire_error_threshold
        self.reacquire_search_angle = abs(reacquire_search_angle_rad)

        self.turn_direction = 0
        self.active_turn_angle = self.turn_angle
        self.turn_start_yaw: Optional[float] = None
        self.prev_yaw: Optional[float] = None
        self.accumulated_yaw = 0.0
        self.turn_started_at: Optional[float] = None
        self.seek_phase = 0
        self.seek_phase_yaw: Optional[float] = None
        self.seek_phase_started_at: Optional[float] = None
        self.seek_started_at: Optional[float] = None
        self.was_line_found = False
        self.prev_seek_error: Optional[float] = None
        self.prev_seek_time: Optional[float] = None
        self.reacquire_count = 0

    def start_turn(
        self,
        direction: int,
        current_yaw: float,
        turn_angle: Optional[float] = None,
        now: Optional[float] = None,
    ):
        """Mulai manuver belok baru (+1: kiri, -1: kanan)."""
        ts = time.monotonic() if now is None else now
        self.turn_direction = direction
        self.active_turn_angle = (
            abs(turn_angle) if turn_angle is not None else self.turn_angle
        )
        self.turn_start_yaw = current_yaw
        self.prev_yaw = current_yaw
        self.accumulated_yaw = 0.0
        self.turn_started_at = ts
        self.seek_phase = 0
        self.seek_phase_yaw = None
        self.seek_phase_started_at = None
        self.seek_started_at = None
        self.was_line_found = False
        self.prev_seek_error = None
        self.prev_seek_time = None
        self.reacquire_count = 0

    def reset(self):
        self.active_turn_angle = self.turn_angle
        self.turn_start_yaw = None
        self.prev_yaw = None
        self.accumulated_yaw = 0.0
        self.turn_started_at = None
        self.seek_phase = 0
        self.seek_phase_yaw = None
        self.seek_phase_started_at = None
        self.seek_started_at = None
        self.was_line_found = False
        self.prev_seek_error = None
        self.prev_seek_time = None
        self.reacquire_count = 0

    @property
    def turn_progress(self) -> float:
        if self.active_turn_angle <= 1e-4:
            return 1.0
        return min(1.0, max(0.0, self.accumulated_yaw) / self.active_turn_angle)

    def update_turn(
        self,
        current_yaw: float,
        odom_received: bool,
        line_found: bool = False,
        now: Optional[float] = None,
    ) -> Tuple[str, float]:
        ts = time.monotonic() if now is None else now
        if self.turn_started_at is None:
            self.turn_started_at = ts
        if self.turn_start_yaw is None:
            self.turn_start_yaw = current_yaw
        if self.prev_yaw is None:
            self.prev_yaw = current_yaw

        if ts - self.turn_started_at > max(
            self.turn_timeout, (self.active_turn_angle / self.turn_speed) * 2.5
        ):
            return ("TIMEOUT", 0.0)

        if odom_received:
            delta = angle_distance(current_yaw, self.prev_yaw)
            self.accumulated_yaw += self.turn_direction * delta
            self.prev_yaw = current_yaw
            turned = max(0.0, self.accumulated_yaw)
        else:
            turned = (ts - self.turn_started_at) * self.turn_speed

        if turned >= self.active_turn_angle:
            self.seek_phase = 0
            self.seek_phase_yaw = current_yaw
            self.seek_phase_started_at = ts
            self.seek_started_at = ts
            self.was_line_found = line_found
            self.reacquire_count = 0
            return ("REACHED_TARGET", 0.0)

        if odom_received:
            remaining = max(0.0, self.active_turn_angle - turned)
            speed = max(
                self.min_turn_speed, min(self.turn_speed, self.yaw_kp * remaining)
            )
        else:
            speed = self.turn_speed

        return ("TURNING", self.turn_direction * speed)

    def update_seek(
        self,
        current_yaw: float,
        odom_received: bool,
        line_found: bool,
        normalized_error: float,
        max_angular_speed: float = 1.0,
        now: Optional[float] = None,
    ) -> Tuple[str, float]:
        ts = time.monotonic() if now is None else now
        if self.seek_started_at is None:
            self.seek_started_at = ts
        if self.seek_phase_yaw is None:
            self.seek_phase_yaw = current_yaw
        if self.seek_phase_started_at is None:
            self.seek_phase_started_at = ts

        if ts - self.seek_started_at > self.turn_timeout:
            return ("FAILED", 0.0)

        if not line_found:
            self.reacquire_count = 0
            self.prev_seek_error = None
            self.prev_seek_time = None
            if self.was_line_found:
                self.seek_phase = 0
                self.seek_phase_yaw = current_yaw
                self.seek_phase_started_at = ts
                self.was_line_found = False

            seek_speed = max(self.min_turn_speed, self.turn_speed * 0.40)
            forward_limit = max(0.45, self.reacquire_search_angle * 0.75)

            if odom_received:
                searched = abs(angle_distance(current_yaw, self.seek_phase_yaw))
            else:
                searched = (ts - self.seek_phase_started_at) * seek_speed

            if self.seek_phase == 0:
                if searched >= forward_limit:
                    self.seek_phase = 1
                    self.seek_phase_yaw = current_yaw
                    self.seek_phase_started_at = ts
                    return ("SEEKING", -self.turn_direction * seek_speed)
                return ("SEEKING", self.turn_direction * seek_speed)

            reverse_limit = forward_limit + self.reacquire_search_angle
            if searched >= reverse_limit:
                return ("FAILED", 0.0)
            return ("SEEKING", -self.turn_direction * seek_speed)

        self.was_line_found = True

        if abs(normalized_error) <= self.reacquire_error_threshold:
            self.reacquire_count += 1
            self.prev_seek_error = normalized_error
            self.prev_seek_time = ts
            if self.reacquire_count >= self.reacquire_frames:
                self.reset()
                return ("COMPLETE", 0.0)
            return ("SEEKING", 0.0)

        self.reacquire_count = 0
        d_error = 0.0
        if (
            self.prev_seek_error is not None
            and self.prev_seek_time is not None
            and (ts - self.prev_seek_time) > 1e-3
        ):
            dt_seek = min(0.2, ts - self.prev_seek_time)
            d_error = (normalized_error - self.prev_seek_error) / dt_seek
        self.prev_seek_error = normalized_error
        self.prev_seek_time = ts

        max_seek_speed = min(abs(max_angular_speed) * 0.35, self.turn_speed * 0.70)
        min_seek_speed = self.min_turn_speed * 0.85
        p_cmd = -self.seek_kp * normalized_error
        if abs(p_cmd) < min_seek_speed:
            p_cmd = -math.copysign(min_seek_speed, normalized_error)

        raw_cmd = p_cmd - self.seek_kd * d_error
        angular_z = max(-max_seek_speed, min(max_seek_speed, raw_cmd))
        return ("SEEKING", angular_z)
