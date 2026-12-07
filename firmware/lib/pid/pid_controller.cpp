#include "pid_controller.h"

namespace {
constexpr float kMaxPwmOutput = 255.0f;
} // namespace

PIDController::PIDController(float kp, float ki, float kd, float maxIntegral,
                             float kf)
    : _kp(kp), _ki(ki), _kd(kd), _kf(kf), _maxIntegral(maxIntegral),
      _prevError(0.0f), _integral(0.0f) {}

void PIDController::reset() {
  _prevError = 0.0f;
  _integral = 0.0f;
}

float PIDController::compute(float setpoint, float input, float dt) {
  if (dt <= 0.0f) {
    return 0.0f;
  }

  const float error = setpoint - input;
  _integral += error * dt;

  if (_integral > _maxIntegral) {
    _integral = _maxIntegral;
  } else if (_integral < -_maxIntegral) {
    _integral = -_maxIntegral;
  }

  const float derivative = (error - _prevError) / dt;
  _prevError = error;

  float output = (_kf * setpoint) + (_kp * error) + (_ki * _integral) +
                 (_kd * derivative);
  if (output > kMaxPwmOutput) {
    output = kMaxPwmOutput;
  } else if (output < -kMaxPwmOutput) {
    output = -kMaxPwmOutput;
  }
  return output;
}
