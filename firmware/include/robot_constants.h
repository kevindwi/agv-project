#pragma once

#include <stdint.h>

// Batas PWM driver motor
constexpr int PWM_MAX = 255;
constexpr int PWM_MIN = 0;

// Parameter mekanik & encoder (tervalidasi di lantai: 30 PPR x 30:1 = 900 CPR)
constexpr int PULSES_PER_REV = 30;
constexpr int GEAR_RATIO = 30;
constexpr int PULSES_PER_WHEEL_REV = PULSES_PER_REV * GEAR_RATIO;
constexpr float WHEEL_DIAMETER_M = 0.15f;
constexpr float WHEEL_SEPARATION_M = 0.48f;

// Timing siklus kontrol & watchdog serial
constexpr uint32_t CONTROL_PERIOD_MS = 100;
constexpr uint32_t SERIAL_COMMAND_TIMEOUT_MS = 500;
constexpr uint32_t BUTTON_DEBOUNCE_MS = 50;

// Gain PID kecepatan roda (pertahankan perilaku kalibrasi saat ini; Kf default 0.0)
constexpr float WHEEL_PID_KP = 0.2f;
constexpr float WHEEL_PID_KI = 0.0f;
constexpr float WHEEL_PID_KD = 0.0f;
constexpr float WHEEL_PID_KF = 0.0f;
constexpr float WHEEL_PID_MAX_INTEGRAL = 20.0f;
