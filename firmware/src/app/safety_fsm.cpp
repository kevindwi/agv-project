#include "safety_fsm.h"

#include <Arduino.h>

#include "board_pins.h"
#include "robot_constants.h"

SafetyFSM::SafetyFSM(MotorDriver &left, MotorDriver &right)
    : _left(left), _right(right),
      _leftPid(WHEEL_PID_KP, WHEEL_PID_KI, WHEEL_PID_KD, WHEEL_PID_MAX_INTEGRAL,
               WHEEL_PID_KF),
      _rightPid(WHEEL_PID_KP, WHEEL_PID_KI, WHEEL_PID_KD,
                WHEEL_PID_MAX_INTEGRAL, WHEEL_PID_KF),
      _wheelParams{WHEEL_DIAMETER_M, WHEEL_SEPARATION_M, PULSES_PER_WHEEL_REV,
                   CONTROL_PERIOD_MS / 1000.0f},
      _state(AgvState::IDLE), _estopPinActive(false), _stateStartTime(0),
      _lastCommandTime(0), _lastControlTime(0), _targetLeftTicks(0.0f),
      _targetRightTicks(0.0f), _commandTimedOut(false) {}

void SafetyFSM::begin() {
  stopMotors();
  _state = AgvState::IDLE;
  _stateStartTime = millis();
  SERIAL_DEBUG.println("STATE INIT --> IDLE");
}

void SafetyFSM::setEstopActive(bool active) {
  _estopPinActive = active;
  if (_estopPinActive && _state != AgvState::ESTOP) {
    changeState(AgvState::ESTOP);
    SERIAL_DEBUG.println("E-STOP ACTIVATED !!!");
  }
}

bool SafetyFSM::isEstopActive() const { return _estopPinActive; }

void SafetyFSM::stopMotors() {
  _left.stop();
  _right.stop();
}

bool SafetyFSM::commandTimedOut() const {
  return (millis() - _lastCommandTime) >= SERIAL_COMMAND_TIMEOUT_MS;
}

AgvState SafetyFSM::state() const { return _state; }

const char *SafetyFSM::stateName() const {
  switch (_state) {
  case AgvState::IDLE:
    return "IDLE";
  case AgvState::MOVING:
    return "MOVING";
  case AgvState::ERROR:
    return "ERROR";
  case AgvState::ESTOP:
    return "ESTOP";
  default:
    return "UNKNOWN";
  }
}

bool SafetyFSM::isMoving() const { return _state == AgvState::MOVING; }

void SafetyFSM::changeState(AgvState newState) {
  // Interlock keras: selama pin E-Stop fisik aktif, tolak semua transisi keluar dari ESTOP
  if (_estopPinActive && newState != AgvState::ESTOP) {
    return;
  }

  if (_state == newState) {
    return;
  }

  _state = newState;
  _stateStartTime = millis();

  if (newState != AgvState::MOVING) {
    _targetLeftTicks = 0.0f;
    _targetRightTicks = 0.0f;
    _leftPid.reset();
    _rightPid.reset();
    _serialParser.reset();
    stopMotors();
  } else {
    // Tunggu frame perintah valid pertama setelah masuk MOVING
    _lastCommandTime = 0;
    _lastControlTime = millis();
  }

  SERIAL_DEBUG.print("STATE CHANGE --> ");
  SERIAL_DEBUG.println(stateName());
}

void SafetyFSM::handleSerial() {
  while (SERIAL_COMM.available() > 0) {
    const char c = static_cast<char>(SERIAL_COMM.read());
    float linear = 0.0f;
    float angular = 0.0f;

    if (_serialParser.feed(c, linear, angular)) {
      const Kinematics::WheelTickTargets targets =
          Kinematics::computeWheelTicks(linear, angular, _wheelParams);
      _targetLeftTicks = targets.leftTicks;
      _targetRightTicks = targets.rightTicks;
      _lastCommandTime = millis();
    }
  }
}

void SafetyFSM::update() {
  if (_estopPinActive || _state != AgvState::MOVING) {
    stopMotors();
    _left.getAndResetPulses();
    _right.getAndResetPulses();
    return;
  }

  if (commandTimedOut()) {
    if (!_commandTimedOut) {
      _commandTimedOut = true;
      SERIAL_DEBUG.println("Timeout perintah serial, motor berhenti");
    }
    stopMotors();
    _leftPid.reset();
    _rightPid.reset();
    _left.getAndResetPulses();
    _right.getAndResetPulses();
    _lastControlTime = millis();
    return;
  }

  const unsigned long now = millis();
  const unsigned long elapsedMs = now - _lastControlTime;
  if (elapsedMs < CONTROL_PERIOD_MS) {
    return;
  }

  _lastControlTime = now;
  _commandTimedOut = false;

  const float dt = elapsedMs / 1000.0f;
  const long leftTicks = _left.getAndResetPulses();
  const long rightTicks = _right.getAndResetPulses();

  const int leftPwm =
      static_cast<int>(_leftPid.compute(_targetLeftTicks, static_cast<float>(leftTicks), dt));
  const int rightPwm =
      static_cast<int>(_rightPid.compute(_targetRightTicks, static_cast<float>(rightTicks), dt));

  _left.set(leftPwm);
  _right.set(rightPwm);

  // Format telemetri polos (tanpa checksum): E,<left_ticks>,<right_ticks>\n
  SERIAL_COMM.print("E,");
  SERIAL_COMM.print(leftTicks);
  SERIAL_COMM.print(",");
  SERIAL_COMM.println(rightTicks);
}
