"""Unit tests untuk AsymmetricSlewLimiter."""

import math
from agv_control.core.slew_limiter import AsymmetricSlewLimiter


def test_asymmetric_accel_and_decel():
    lim = AsymmetricSlewLimiter(
        linear_accel=0.25, linear_decel=0.60, angular_accel=1.0, angular_decel=2.0
    )
    # Akselerasi 1 detik: 0 -> 0.25 (terbatas linear_accel)
    v, w = lim.step(0.5, 1.5, dt=1.0)
    assert math.isclose(v, 0.25, abs_tol=1e-6)
    assert math.isclose(w, 1.0, abs_tol=1e-6)

    # Pengereman 0.5 detik: 0.25 -> 0.0 (karena decel 0.60 * 0.5 = 0.30 >= 0.25)
    v, w = lim.step(0.0, 0.0, dt=0.5)
    assert math.isclose(v, 0.0, abs_tol=1e-6)
    assert math.isclose(w, 0.0, abs_tol=1e-6)
