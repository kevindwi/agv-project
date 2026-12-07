"""Codec serial ASCII murni Python untuk MCU Mega (C/E) dan ESP32-S3 BNO055 (I/S)."""

from dataclasses import dataclass
import math
from typing import Optional, Tuple


@dataclass(frozen=True)
class ImuSample:
    """Satu sampel BNO055 tervalidasi dengan quaternion ternormalisasi."""

    qx: float
    qy: float
    qz: float
    qw: float
    gx: float
    gy: float
    gz: float
    ax: float
    ay: float
    az: float
    cal_sys: Optional[int] = None
    cal_gyro: Optional[int] = None
    cal_accel: Optional[int] = None


def encode_cmd_vel(linear_x: float, angular_z: float) -> bytes:
    """Format perintah kecepatan ASCII polos tanpa checksum: `C,<lin>,<ang>\\n`."""
    return f"C,{float(linear_x):.4f},{float(angular_z):.4f}\n".encode("ascii")


def parse_encoder_line(line: str) -> Optional[Tuple[int, int]]:
    """Parse baris telemetri encoder `E,<left_ticks>,<right_ticks>`."""
    cleaned = line.strip()
    if not cleaned:
        return None
    fields = cleaned.split(",")
    if len(fields) != 3 or fields[0] != "E":
        return None
    try:
        return int(fields[1]), int(fields[2])
    except ValueError:
        return None


def parse_imu_line(line: str) -> Optional[ImuSample]:
    """Parse & validasi baris serial IMU BNO055 (`I,qx,qy,qz,qw,gx,gy,gz,ax,ay,az[,cal...]`)."""
    cleaned = line.strip()
    if not cleaned.startswith("I,"):
        return None

    fields = cleaned.split(",")
    if len(fields) < 11:
        return None

    try:
        qx, qy, qz, qw = (float(fields[i]) for i in range(1, 5))
        gx, gy, gz = (float(fields[i]) for i in range(5, 8))
        ax, ay, az = (float(fields[i]) for i in range(8, 11))
    except ValueError:
        return None

    norm = math.sqrt(qx * qx + qy * qy + qz * qz + qw * qw)
    if norm < 1e-4 or not math.isfinite(norm):
        return None

    cal_sys = cal_gyro = cal_accel = None
    if len(fields) >= 14:
        try:
            cal_sys = int(fields[11])
            cal_gyro = int(fields[12])
            cal_accel = int(fields[13])
        except ValueError:
            pass

    return ImuSample(
        qx=qx / norm,
        qy=qy / norm,
        qz=qz / norm,
        qw=qw / norm,
        gx=gx,
        gy=gy,
        gz=gz,
        ax=ax,
        ay=ay,
        az=az,
        cal_sys=cal_sys,
        cal_gyro=cal_gyro,
        cal_accel=cal_accel,
    )
