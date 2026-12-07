#include <Arduino.h>

#include "app/safety_fsm.h"
#include "board_pins.h"
#include "hal/motor_driver.h"
#include "hal/panel_io.h"

namespace {
MotorDriver leftMotor(LEFT_START_STOP_PIN, LEFT_RUN_BRAKE_PIN, LEFT_DIR_PIN,
                      LEFT_INT_VR_PIN, LEFT_PWM_PIN, LEFT_SPEED_OUT_PIN,
                      LEFT_FORWARD_DIR);

MotorDriver rightMotor(RIGHT_START_STOP_PIN, RIGHT_RUN_BRAKE_PIN, RIGHT_DIR_PIN,
                       RIGHT_INT_VR_PIN, RIGHT_PWM_PIN, RIGHT_SPEED_OUT_PIN,
                       RIGHT_FORWARD_DIR);

SafetyFSM fsm(leftMotor, rightMotor);

PanelButton startStopBtn;
PanelButton resetBtn;
PanelButton eStopBtn;

void handlePanelButtons() {
  // 1. E-Stop level-triggered: aktif selama saklar fisik tertekan (HIGH)
  fsm.setEstopActive(eStopBtn.isActive());

  // 2. Reset dari ESTOP / ERROR hanya berhasil bila saklar E-Stop sudah dilepas
  if (resetBtn.pollPressedEdge()) {
    if (fsm.state() == AgvState::ESTOP || fsm.state() == AgvState::ERROR) {
      fsm.changeState(AgvState::IDLE);
    }
  }

  // 3. Toggle Start/Stop antara IDLE dan MOVING
  if (startStopBtn.pollPressedEdge()) {
    if (fsm.state() == AgvState::IDLE) {
      fsm.changeState(AgvState::MOVING);
    } else if (fsm.state() == AgvState::MOVING) {
      fsm.changeState(AgvState::IDLE);
    }
  }
}
} // namespace

void setup() {
  SERIAL_DEBUG.begin(115200);
  SERIAL_COMM.begin(115200);

  startStopBtn.setup(START_STOP_BTN_PIN, INPUT_PULLUP, true);
  resetBtn.setup(RESET_BTN_PIN, INPUT_PULLUP, true);
  eStopBtn.setup(E_STOP_BTN_PIN, INPUT_PULLUP, false); // Active HIGH

  leftMotor.begin();
  rightMotor.begin();
  fsm.begin();

  SERIAL_DEBUG.println("AGV Firmware v2 Initialized. Ready.");
}

void loop() {
  handlePanelButtons();
  fsm.handleSerial();
  fsm.update();
}
