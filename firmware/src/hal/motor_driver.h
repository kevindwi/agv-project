#pragma once

#include <Arduino.h>
#include <stdint.h>

class MotorDriver {
public:
  MotorDriver(uint8_t pinStartStop, uint8_t pinRunBrake, uint8_t pinDir,
              uint8_t pinIntVr, uint8_t pinPwm, uint8_t pinSpeed,
              bool forwardDirection);

  void begin();
  void set(int pwm);
  void stop();
  long getAndResetPulses();
  void onEncoderPulse();

  static MotorDriver *instances[2];

private:
  uint8_t _pinStartStop;
  uint8_t _pinRunBrake;
  uint8_t _pinDir;
  uint8_t _pinIntVr;
  uint8_t _pinPwm;
  uint8_t _pinSpeed;
  bool _forwardDirection;
  volatile bool _enabled;
  volatile int8_t _dirSign;
  volatile long _pulseCount;
};
