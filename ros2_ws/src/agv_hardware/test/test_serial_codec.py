"""Unit tests untuk serial_codec (tanpa ROS 2 / hardware)."""

import math
from agv_hardware.core.serial_codec import (
    encode_cmd_vel,
    parse_encoder_line,
    parse_imu_line,
)


def test_encode_cmd_vel():
    assert encode_cmd_vel(0.25, -0.5) == b"C,0.2500,-0.5000\n"


def test_parse_encoder_line_valid_and_invalid():
    assert parse_encoder_line("E,12,-14\n") == (12, -14)
    assert parse_encoder_line("E,0,0") == (0, 0)
    assert parse_encoder_line("C,0.1,0.0") is None
    assert parse_encoder_line("E,abc,1") is None
    assert parse_encoder_line("") is None


def test_parse_imu_line_normalizes_quaternion_and_rejects_zero():
    sample = parse_imu_line("I,0,0,0,2.0,0.1,0.2,0.3,0.0,0.0,9.81,3,3,2")
    assert sample is not None
    assert math.isclose(sample.qw, 1.0, abs_tol=1e-6)
    assert sample.gz == 0.3
    assert (sample.cal_sys, sample.cal_gyro, sample.cal_accel) == (3, 3, 2)

    assert parse_imu_line("I,0,0,0,0,0,0,0,0,0,0") is None
    assert parse_imu_line("S,BNO055_READY,0x28") is None
