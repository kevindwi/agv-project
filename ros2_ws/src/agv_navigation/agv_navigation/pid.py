"""PID Controller untuk navigasi pelacak garis."""

class PIDController:
    def __init__(self, kp: float, ki: float, kd: float):
        self.kp = kp
        self.ki = ki
        self.kd = kd

        self.integral = 0.0
        self.previous_error = 0.0

    def compute(self, error: float, dt: float) -> float:
        """Menghitung koreksi PID dari error lateral garis dengan proteksi anti-windup.

        Args:
            error: Error lateral ternormalisasi pada ROI `[-1.0, +1.0]` (`-` garis di kiri,
                `+` garis di kanan). Di LineFollowerNode output dinegasikan menjadi `angular.z`
                [rad/s] (`+` belok kiri/CCW, `-` belok kanan/CW).
            dt: Interval waktu antar frame [s]; mengembalikan `0.0` bila `dt <= 0.0`.

        Akumulator integral dibatasi pada `[-1.0, +1.0]` untuk mencegah windup.
        """
        if dt <= 0.0:
            return 0.0

        self.integral += error * dt
        # Anti-windup
        self.integral = max(-1.0, min(1.0, self.integral))

        derivative = (error - self.previous_error) / dt
        self.previous_error = error

        return (self.kp * error) + (self.ki * self.integral) + (self.kd * derivative)

    def reset(self):
        """Mereset integral dan error sebelumnya saat berhenti, line-lost, atau ganti mode."""
        self.integral = 0.0
        self.previous_error = 0.0
