"""Behavior mengikuti garis: PID kemudi + slew-rate kecepatan linier + coasting glitch filter."""

from dataclasses import dataclass
from typing import Tuple

from agv_control.core.pid import PIDController
from agv_control.core.slew_limiter import ramp


@dataclass(frozen=True)
class FollowLineConfig:
    kp: float = 0.4
    ki: float = 0.0
    kd: float = 0.06
    linear_speed: float = 0.5
    slow_speed: float = 0.05
    max_acceleration: float = 0.10
    max_angular_speed: float = 1.0
    max_lost_frames: int = 8


class FollowLineBehavior:
    """Menghitung (status, linear_x, angular_z) untuk pelacakan garis lurus & tikungan."""

    def __init__(self, cfg: FollowLineConfig):
        self.cfg = cfg
        self.pid = PIDController(cfg.kp, cfg.ki, cfg.kd)
        self.current_linear_speed = 0.0
        self.last_angular_z = 0.0
        self.lost_frames = 0

    def reset(self):
        self.pid.reset()
        self.current_linear_speed = 0.0
        self.last_angular_z = 0.0
        self.lost_frames = 0

    def step(
        self,
        line_detected: bool,
        normalized_error: float,
        dt: float,
        slow: bool = False,
    ) -> Tuple[str, float, float]:
        """Returns `(phase, linear_x, angular_z)` dengan phase in {FOLLOWING, SLOWING, COASTING, LINE_LOST}."""
        target_speed = self.cfg.slow_speed if slow else self.cfg.linear_speed
        self.current_linear_speed = ramp(
            self.current_linear_speed, target_speed, self.cfg.max_acceleration * dt
        )

        if line_detected:
            self.lost_frames = 0
            angular_z = -self.pid.compute(normalized_error, dt)
            angular_z = max(
                -self.cfg.max_angular_speed, min(self.cfg.max_angular_speed, angular_z)
            )
            self.last_angular_z = angular_z
            phase = "SLOWING" if slow else "FOLLOWING"
            return phase, self.current_linear_speed, angular_z

        self.lost_frames += 1
        if self.lost_frames <= self.cfg.max_lost_frames:
            return "COASTING", self.current_linear_speed, self.last_angular_z

        self.current_linear_speed = 0.0
        self.last_angular_z = 0.0
        self.pid.reset()
        return "LINE_LOST", 0.0, 0.0
