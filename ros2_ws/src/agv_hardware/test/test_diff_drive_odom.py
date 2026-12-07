"""Unit tests untuk DiffDriveOdometry (fusi encoder + IMU BNO055 + fallback)."""

import math
from agv_hardware.core.diff_drive_odom import DiffDriveOdometry, OdomConfig


def test_straight_2m_encoder_only():
    odom = DiffDriveOdometry(OdomConfig(use_imu=False))
    # 1 putaran = pi * 0.15 m = 0.4712389 m -> 900 ticks
    ticks_2m = round(2.0 / (math.pi * 0.15 / 900.0))
    odom.update_encoders(0, 0, now=1.0)
    pose = odom.update_encoders(ticks_2m, ticks_2m, now=2.0)
    assert math.isclose(pose.x, 2.0, abs_tol=0.002)
    assert math.isclose(pose.y, 0.0, abs_tol=1e-4)
    assert math.isclose(pose.theta, 0.0, abs_tol=1e-4)


def test_imu_auto_zero_and_timeout_fallback():
    odom = DiffDriveOdometry(OdomConfig(use_imu=True, imu_timeout_sec=0.5))
    # IMU boot di sudut awal +90 deg (pi/2) -> auto-zero ke theta=0
    first = odom.update_imu(0.0, 0.0, math.sin(math.pi / 4), math.cos(math.pi / 4), 0.0, now=10.0)
    assert first is True
    assert math.isclose(odom.pose.theta, 0.0, abs_tol=1e-5)

    # Rotasi +90 deg lagi (raw pi) -> theta relatif jadi +pi/2
    odom.update_imu(0.0, 0.0, math.sin(math.pi / 2), math.cos(math.pi / 2), 0.5, now=10.1)
    assert math.isclose(odom.pose.theta, math.pi / 2, abs_tol=1e-5)

    # Setelah timeout (>0.5s), fallback ke encoder differential
    assert odom.is_imu_fresh(now=11.0) is False
    odom.update_encoders(-100, 100, now=11.0)
    assert odom.pose.theta != math.pi / 2
