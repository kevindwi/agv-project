#pragma once

#include "hal/motor_driver.h"
#include "kinematics.h"
#include "pid_controller.h"
#include "serial_parser.h"

enum class AgvState { IDLE, MOVING, ERROR, ESTOP };

class SafetyFSM {
public:
  /** @brief Konstruktor jujur: urutan parameter (left, right) sesuai roda kiri & kanan fisik. */
  SafetyFSM(MotorDriver &left, MotorDriver &right);

  void begin();
  void setEstopActive(bool active);
  void handleSerial();
  void update();
  void changeState(AgvState newState);

  AgvState state() const;
  const char *stateName() const;
  bool isMoving() const;
  bool isEstopActive() const;

private:
  void stopMotors();
  bool commandTimedOut() const;

  MotorDriver &_left;
  MotorDriver &_right;
  PIDController _leftPid;
  PIDController _rightPid;
  SerialParser _serialParser;
  Kinematics::WheelParams _wheelParams;

  AgvState _state;
  bool _estopPinActive;
  unsigned long _stateStartTime;
  unsigned long _lastCommandTime;
  unsigned long _lastControlTime;
  float _targetLeftTicks;
  float _targetRightTicks;
  bool _commandTimedOut;
};
