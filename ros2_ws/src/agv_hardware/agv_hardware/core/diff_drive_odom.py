"""Matematika dead-reckoning DDMR dengan fusi orientasi IMU BNO055 & fallback encoder."""

from dataclasses import dataclass
import math
from typing import Optional


def normalize_angle(angle: float) -> float:
    """Normalisasi sudut ke rentang [-pi, pi]."""
    return math.atan2(math.sin(angle), math.cos(angle))


def quaternion_to_yaw(qx: float, qy: float, qz: float, qw: float) -> float:
    """Ekstrak sudut yaw (rotasi sumbu Z) dari quaternion 3D."""
    siny_cosp = 2.0 * (qw * qz + qx * qy)
    cosy_cosp = 1.0 - 2.0 * (qy * qy + qz * qz)
    return math.atan2(siny_cosp, cosy_cosp)


@dataclass(frozen=True)
class OdomConfig:
    wheel_diameter_m: float = 0.15
    wheel_separation_m: float = 0.48
    encoder_pulses_per_wheel_rev: int = 900
    use_imu: bool = True
    invert_imu_yaw: bool = False
    imu_timeout_sec: float = 0.5


@dataclass
class OdomPose:
    x: float = 0.0
    y: float = 0.0
    theta: float = 0.0
    linear_velocity: float = 0.0
    angular_velocity: float = 0.0


class DiffDriveOdometry:
    """Integrator odometri murni Python (fusi jarak encoder + heading IMU BNO055)."""

    def __init__(self, config: OdomConfig):
        self.cfg = config
        self.pose = OdomPose()
        self._last_encoder_time: Optional[float] = None
        self._imu_active = False
        self._last_imu_time = 0.0
        self._imu_yaw_offset = 0.0

    @property
    def imu_active(self) -> bool:
        return self._imu_active

    def is_imu_fresh(self, now: float) -> bool:
        return (
            self.cfg.use_imu
            and self._imu_active
            and (now - self._last_imu_time) <= self.cfg.imu_timeout_sec
        )

    def update_imu(
        self, qx: float, qy: float, qz: float, qw: float, gyro_z: float, now: float
    ) -> bool:
        """Perbarui heading & angular velocity dari IMU. Mengembalikan True saat pertama aktif."""
        raw_yaw = quaternion_to_yaw(qx, qy, qz, qw)
        sign = -1.0 if self.cfg.invert_imu_yaw else 1.0

        first_activation = False
        if not self._imu_active or (now - self._last_imu_time) > self.cfg.imu_timeout_sec:
            self._imu_yaw_offset = normalize_angle(raw_yaw - sign * self.pose.theta)
            first_activation = not self._imu_active
            self._imu_active = True

        self._last_imu_time = now
        self.pose.theta = normalize_angle(
            sign * normalize_angle(raw_yaw - self._imu_yaw_offset)
        )
        self.pose.angular_velocity = sign * float(gyro_z)
        return first_activation

    def update_encoders(
        self, left_ticks: int, right_ticks: int, now: float
    ) -> OdomPose:
        """Integrasikan delta pulsa encoder ke pose 2D `(x, y, theta)`."""
        distance_per_tick = (
            math.pi * self.cfg.wheel_diameter_m / self.cfg.encoder_pulses_per_wheel_rev
        )
        left_dist = left_ticks * distance_per_tick
        right_dist = right_ticks * distance_per_tick
        delta_dist = 0.5 * (left_dist + right_dist)

        dt = (
            None
            if self._last_encoder_time is None
            else now - self._last_encoder_time
        )
        self._last_encoder_time = now

        if self.is_imu_fresh(now):
            step_dt = min(dt, 0.15) if (dt is not None and dt > 0.0) else 0.0
            midpoint_theta = self.pose.theta - 0.5 * self.pose.angular_velocity * step_dt
        else:
            delta_theta = (right_dist - left_dist) / self.cfg.wheel_separation_m
            midpoint_theta = self.pose.theta + 0.5 * delta_theta
            self.pose.theta = normalize_angle(self.pose.theta + delta_theta)
            self.pose.angular_velocity = (
                0.0 if dt is None or dt <= 0.0 else delta_theta / dt
            )

        self.pose.x += delta_dist * math.cos(midpoint_theta)
        self.pose.y += delta_dist * math.sin(midpoint_theta)
        self.pose.linear_velocity = 0.0 if dt is None or dt <= 0.0 else delta_dist / dt
        return self.pose
