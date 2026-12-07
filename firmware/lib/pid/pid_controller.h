#pragma once

class PIDController {
public:
  PIDController(float kp, float ki, float kd, float maxIntegral, float kf = 0.0f);

  void reset();
  float compute(float setpoint, float input, float dt);

private:
  float _kp;
  float _ki;
  float _kd;
  float _kf;
  float _maxIntegral;
  float _prevError;
  float _integral;
};
