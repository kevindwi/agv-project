#include "motor_driver.h"
#include "robot_constants.h"

MotorDriver *MotorDriver::instances[2] = {nullptr, nullptr};

namespace {
#if defined(INT0)
void isrInt0() {
  if (MotorDriver::instances[0] != nullptr) {
    MotorDriver::instances[0]->onEncoderPulse();
  }
}
#endif

#if defined(INT1)
void isrInt1() {
  if (MotorDriver::instances[1] != nullptr) {
    MotorDriver::instances[1]->onEncoderPulse();
  }
}
#endif
} // namespace

MotorDriver::MotorDriver(uint8_t pinStartStop, uint8_t pinRunBrake,
                         uint8_t pinDir, uint8_t pinIntVr, uint8_t pinPwm,
                         uint8_t pinSpeed, bool forwardDirection)
    : _pinStartStop(pinStartStop), _pinRunBrake(pinRunBrake), _pinDir(pinDir),
      _pinIntVr(pinIntVr), _pinPwm(pinPwm), _pinSpeed(pinSpeed),
      _forwardDirection(forwardDirection), _enabled(false), _dirSign(1),
      _pulseCount(0) {}

void MotorDriver::begin() {
  _pulseCount = 0;
  _enabled = false;
  _dirSign = 1;

  pinMode(_pinStartStop, OUTPUT);
  pinMode(_pinRunBrake, OUTPUT);
  pinMode(_pinDir, OUTPUT);
  pinMode(_pinIntVr, INPUT);
  pinMode(_pinPwm, OUTPUT);
  pinMode(_pinSpeed, INPUT_PULLUP);

  digitalWrite(_pinStartStop, LOW);
  digitalWrite(_pinRunBrake, HIGH);
  digitalWrite(_pinDir, _forwardDirection);
  digitalWrite(_pinIntVr, LOW);

  const int8_t intNum = digitalPinToInterrupt(_pinSpeed);
  if (intNum == NOT_AN_INTERRUPT || intNum < 0 || intNum >= 2) {
    return;
  }

  instances[intNum] = this;
  switch (intNum) {
#if defined(INT0)
  case 0:
    attachInterrupt(0, isrInt0, FALLING);
    break;
#endif
#if defined(INT1)
  case 1:
    attachInterrupt(1, isrInt1, FALLING);
    break;
#endif
  default:
    break;
  }
}

void MotorDriver::set(int pwm) {
  if (pwm == 0) {
    stop();
    return;
  }

  const bool forward = pwm > 0;
  int magnitude = forward ? pwm : -pwm;
  if (magnitude > PWM_MAX) {
    magnitude = PWM_MAX;
  }

  _dirSign = forward ? 1 : -1;
  _enabled = true;
  digitalWrite(_pinDir, forward ? _forwardDirection : !_forwardDirection);
  analogWrite(_pinPwm, magnitude);
  digitalWrite(_pinStartStop, HIGH);
}

void MotorDriver::stop() {
  _enabled = false;
  digitalWrite(_pinStartStop, LOW);
  analogWrite(_pinPwm, PWM_MIN);
}

void MotorDriver::onEncoderPulse() {
  if (!_enabled) {
    return;
  }
  _pulseCount += _dirSign;
}

long MotorDriver::getAndResetPulses() {
  const uint8_t sreg = SREG;
  noInterrupts();
  const long pulses = _pulseCount;
  _pulseCount = 0;
  SREG = sreg;
  return pulses;
}
