"""PID Controller generik dengan anti-windup (Pure Python)."""


class PIDController:
    def __init__(self, kp: float, ki: float, kd: float, max_integral: float = 1.0):
        self.kp = float(kp)
        self.ki = float(ki)
        self.kd = float(kd)
        self.max_integral = abs(float(max_integral))
        self.integral = 0.0
        self.previous_error = 0.0

    def compute(self, error: float, dt: float) -> float:
        if dt <= 0.0:
            return 0.0

        self.integral += error * dt
        self.integral = max(-self.max_integral, min(self.max_integral, self.integral))

        derivative = (error - self.previous_error) / dt
        self.previous_error = error
        return (self.kp * error) + (self.ki * self.integral) + (self.kd * derivative)

    def reset(self):
        self.integral = 0.0
        self.previous_error = 0.0
