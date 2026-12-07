"""Pembatas laju perubahan kecepatan (Slew Rate Limiter) tunggal untuk seluruh stack AGV."""

import math
from typing import Tuple


def ramp(current: float, target: float, max_step: float) -> float:
    """Mendekatkan `current` menuju `target` sebesar maksimal `max_step`."""
    diff = target - current
    if abs(diff) <= max_step:
        return target
    return current + math.copysign(max_step, diff)


class AsymmetricSlewLimiter:
    """Ramping linier & angular asimetris (pengereman lebih responsif daripada akselerasi)."""

    def __init__(
        self,
        linear_accel: float = 0.25,
        linear_decel: float = 0.60,
        angular_accel: float = 1.20,
        angular_decel: float = 2.50,
    ):
        self.linear_accel = abs(float(linear_accel))
        self.linear_decel = abs(float(linear_decel))
        self.angular_accel = abs(float(angular_accel))
        self.angular_decel = abs(float(angular_decel))
        self.linear = 0.0
        self.angular = 0.0

    def reset(self):
        self.linear = 0.0
        self.angular = 0.0

    def step(self, target_linear: float, target_angular: float, dt: float) -> Tuple[float, float]:
        if dt <= 0.0:
            return self.linear, self.angular
        lin_rate = self.linear_decel if abs(target_linear) < abs(self.linear) else self.linear_accel
        ang_rate = self.angular_decel if abs(target_angular) < abs(self.angular) else self.angular_accel
        self.linear = ramp(self.linear, target_linear, lin_rate * dt)
        self.angular = ramp(self.angular, target_angular, ang_rate * dt)
        return self.linear, self.angular
