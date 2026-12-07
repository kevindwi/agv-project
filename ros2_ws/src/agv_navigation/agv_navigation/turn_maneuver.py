"""Pengendali manuver belok dan penguncian ulang garis berbasis odometri."""

import math
import time
from typing import Optional, Tuple


def angle_distance(angle: float, reference: float) -> float:
    """Hitung selisih sudut terpendek dalam rentang [-pi, pi]."""
    return math.atan2(math.sin(angle - reference), math.cos(angle - reference))


class TurnManeuverController:
    """Mengelola state manuver belok rotasi di tempat dan pencarian garis cabang."""

    def __init__(
        self,
        turn_angle_rad: float = 1.55,
        turn_speed_radps: float = 0.35,
        min_turn_speed_radps: float = 0.12,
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
        self.seek_phase = 0  # 0: searah belok, 1: sweep balik berlawanan arah
        self.seek_phase_yaw: Optional[float] = None
        self.seek_phase_started_at: Optional[float] = None
        self.seek_started_at: Optional[float] = None
        self.was_line_found = False
        self.prev_seek_error: Optional[float] = None
        self.prev_seek_time: Optional[float] = None
        self.reacquire_count = 0

    def start_turn(
        self, direction: int, current_yaw: float, turn_angle: Optional[float] = None
    ):
        """Mulai manuver belok baru (+1: kiri, -1: kanan)."""
        self.turn_direction = direction
        self.active_turn_angle = (
            abs(turn_angle) if turn_angle is not None else self.turn_angle
        )
        self.turn_start_yaw = current_yaw
        self.prev_yaw = current_yaw
        self.accumulated_yaw = 0.0
        self.turn_started_at = time.monotonic()
        self.seek_phase = 0
        self.seek_phase_yaw = None
        self.seek_phase_started_at = None
        self.seek_started_at = None
        self.was_line_found = False
        self.prev_seek_error = None
        self.prev_seek_time = None
        self.reacquire_count = 0

    def reset(self):
        """Reset state manuver."""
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

    def update_turn(
        self, current_yaw: float, odom_received: bool, line_found: bool = False
    ) -> Tuple[str, float]:
        """Jalankan fase rotasi di tempat hingga `active_turn_angle` [rad] tercapai.

        Mengakumulasi perubahan yaw secara inkremental (`angle_distance`) sehingga aman
        terhadap wrap-around `±pi` dan mendukung putar balik 180° (`u_turn`).
        - Jika `/odom` aktif: kecepatan sudut melambat proporsional (`yaw_kp * remaining`)
          ter-clamp pada `[min_turn_speed, turn_speed]` [rad/s].
        - Fallback open-loop: jika `/odom` belum diterima, memakai estimasi waktu * `turn_speed`.
        - Failsafe timeout: jika durasi melebihi `max(turn_timeout, (angle/speed)*2.5)`,
          mengembalikan `("TIMEOUT", 0.0)` untuk menghentikan rotasi.

        Returns: (event, angular_z [rad/s], `+` CCW/kiri, `-` CW/kanan)
          event: "TURNING", "REACHED_TARGET", atau "TIMEOUT"
        """
        now = time.monotonic()
        if self.turn_started_at is None:
            self.turn_started_at = now
        if self.turn_start_yaw is None:
            self.turn_start_yaw = current_yaw
        if self.prev_yaw is None:
            self.prev_yaw = current_yaw

        if now - self.turn_started_at > max(
            self.turn_timeout, (self.active_turn_angle / self.turn_speed) * 2.5
        ):
            return ("TIMEOUT", 0.0)

        if odom_received:
            delta = angle_distance(current_yaw, self.prev_yaw)
            self.accumulated_yaw += self.turn_direction * delta
            self.prev_yaw = current_yaw
            turned = max(0.0, self.accumulated_yaw)
        else:
            turned = (now - self.turn_started_at) * self.turn_speed

        if turned >= self.active_turn_angle:
            self.seek_phase = 0
            self.seek_phase_yaw = current_yaw
            self.seek_phase_started_at = now
            self.seek_started_at = now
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

        angular_z = self.turn_direction * speed
        return ("TURNING", angular_z)

    def update_seek(
        self,
        current_yaw: float,
        odom_received: bool,
        line_found: bool,
        normalized_error: float,
        max_angular_speed: float = 1.0,
    ) -> Tuple[str, float]:
        """Jalankan fase penguncian garis cabang (LCTT) setelah sudut coarse tercapai.

        - Jika garis belum terlihat: lakukan sweep 2 arah (Phase 0 searah belok hingga
          `forward_limit` [rad], lalu Phase 1 berlawanan arah hingga `reverse_limit` [rad]);
          bila melampaui batas sudut atau `turn_timeout` [s], kembalikan `("FAILED", 0.0)`.
        - Jika garis terlihat: kontrol PD (`seek_kp`, `seek_kd`) memusatkan garis dengan
          rem aktif deadband (`angular_z = 0.0`) saat `|normalized_error| <= reacquire_error_threshold`
          selama `reacquire_frames` frame berturut-turut untuk mencegah osilasi.

        Returns: (event, angular_z [rad/s], `+` CCW/kiri, `-` CW/kanan)
          event: "SEEKING", "COMPLETE", atau "FAILED"
        """
        now = time.monotonic()
        if self.seek_started_at is None:
            self.seek_started_at = now
        if self.seek_phase_yaw is None:
            self.seek_phase_yaw = current_yaw
        if self.seek_phase_started_at is None:
            self.seek_phase_started_at = now

        if now - self.seek_started_at > self.turn_timeout:
            return ("FAILED", 0.0)

        if not line_found:
            self.reacquire_count = 0
            self.prev_seek_error = None
            self.prev_seek_time = None
            if self.was_line_found:
                # Garis sempat terlihat lalu lepas -> mulai sweep ulang dari posisi sekarang
                self.seek_phase = 0
                self.seek_phase_yaw = current_yaw
                self.seek_phase_started_at = now
                self.was_line_found = False

            seek_speed = max(self.min_turn_speed, self.turn_speed * 0.40)
            forward_limit = max(0.45, self.reacquire_search_angle * 0.75)

            if odom_received:
                searched = abs(angle_distance(current_yaw, self.seek_phase_yaw))
            else:
                searched = (now - self.seek_phase_started_at) * seek_speed

            if self.seek_phase == 0:
                if searched >= forward_limit:
                    self.seek_phase = 1
                    self.seek_phase_yaw = current_yaw
                    self.seek_phase_started_at = now
                    return ("SEEKING", -self.turn_direction * seek_speed)
                return ("SEEKING", self.turn_direction * seek_speed)

            # Phase 1: sweep balik berlawanan arah untuk menangkap garis jika overshoot
            reverse_limit = forward_limit + self.reacquire_search_angle
            if searched >= reverse_limit:
                return ("FAILED", 0.0)
            return ("SEEKING", -self.turn_direction * seek_speed)

        self.was_line_found = True

        # Garis terlihat -> Closed-loop visual centering (LCTT dengan peredam PD + rem deadband)
        if abs(normalized_error) <= self.reacquire_error_threshold:
            self.reacquire_count += 1
            self.prev_seek_error = normalized_error
            self.prev_seek_time = now
            if self.reacquire_count >= self.reacquire_frames:
                self.reset()
                return ("COMPLETE", 0.0)
            # Berhenti berputar saat sudah di dalam deadband tengah agar tidak bablas/osilasi
            return ("SEEKING", 0.0)

        self.reacquire_count = 0
        d_error = 0.0
        if (
            self.prev_seek_error is not None
            and self.prev_seek_time is not None
            and (now - self.prev_seek_time) > 1e-3
        ):
            dt_seek = min(0.2, now - self.prev_seek_time)
            d_error = (normalized_error - self.prev_seek_error) / dt_seek
        self.prev_seek_error = normalized_error
        self.prev_seek_time = now

        max_seek_speed = min(abs(max_angular_speed) * 0.35, self.turn_speed * 0.70)
        min_seek_speed = self.min_turn_speed * 0.85
        p_cmd = -self.seek_kp * normalized_error
        if abs(p_cmd) < min_seek_speed:
            p_cmd = -math.copysign(min_seek_speed, normalized_error)

        raw_cmd = p_cmd - self.seek_kd * d_error
        angular_z = max(-max_seek_speed, min(max_seek_speed, raw_cmd))
        return ("SEEKING", angular_z)
