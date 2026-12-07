"""Behavior merayap maju (Creep) di atas garis sejauh jarak odometri tertentu."""

import math
from typing import Tuple

from agv_control.core.behaviors.follow_line import FollowLineBehavior


class CreepLineBehavior:
    """Maju mengikuti garis hingga jarak Euclidean dari titik awal >= target_distance_m."""

    def __init__(self, follower: FollowLineBehavior):
        self._follower = follower
        self._start_x = 0.0
        self._start_y = 0.0
        self._target_distance = 0.0
        self._slow = False
        self._active = False

    def start(
        self, start_x: float, start_y: float, target_distance_m: float, slow: bool = False
    ):
        self._start_x = float(start_x)
        self._start_y = float(start_y)
        self._target_distance = max(0.0, float(target_distance_m))
        self._slow = bool(slow)
        self._active = True

    def reset(self):
        self._active = False
        self._target_distance = 0.0

    def step(
        self,
        current_x: float,
        current_y: float,
        line_detected: bool,
        normalized_error: float,
        dt: float,
    ) -> Tuple[str, float, float, float]:
        """Returns `(event, linear_x, angular_z, progress)` dengan event in {CREEPING, COMPLETED, LINE_LOST}."""
        if not self._active:
            return "COMPLETED", 0.0, 0.0, 1.0

        dist = math.hypot(current_x - self._start_x, current_y - self._start_y)
        if self._target_distance <= 1e-4 or dist >= self._target_distance:
            self._active = False
            return "COMPLETED", 0.0, 0.0, 1.0

        progress = min(1.0, dist / self._target_distance)
        phase, lin, ang = self._follower.step(
            line_detected, normalized_error, dt, slow=self._slow
        )
        if phase == "LINE_LOST":
            return "LINE_LOST", 0.0, 0.0, progress
        return "CREEPING", lin, ang, progress
