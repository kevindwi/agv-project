#pragma once

#include <Arduino.h>

// Port serial: USB onboard untuk debug, UART1 (pin 18/19) untuk ROS 2 SBC
#define SERIAL_DEBUG Serial
#define SERIAL_COMM Serial1

// Polaritas arah driver motor
constexpr bool DIR_CW = true;
constexpr bool DIR_CCW = false;

// PIN MOTOR KIRI FISIK (tervalidasi di lantai: maju = DIR_CW)
constexpr uint8_t LEFT_START_STOP_PIN = 22;
constexpr uint8_t LEFT_RUN_BRAKE_PIN = 23;
constexpr uint8_t LEFT_DIR_PIN = 24;
constexpr uint8_t LEFT_INT_VR_PIN = 25;
constexpr uint8_t LEFT_PWM_PIN = 9;
constexpr uint8_t LEFT_SPEED_OUT_PIN = 3; // Encoder interrupt
constexpr uint8_t LEFT_ALARM_RESET_PIN = 26;
constexpr bool LEFT_FORWARD_DIR = DIR_CW;

// PIN MOTOR KANAN FISIK (tervalidasi di lantai: maju = DIR_CCW)
constexpr uint8_t RIGHT_START_STOP_PIN = 28;
constexpr uint8_t RIGHT_RUN_BRAKE_PIN = 29;
constexpr uint8_t RIGHT_DIR_PIN = 30;
constexpr uint8_t RIGHT_INT_VR_PIN = 31;
constexpr uint8_t RIGHT_PWM_PIN = 10;
constexpr uint8_t RIGHT_SPEED_OUT_PIN = 2; // Encoder interrupt
constexpr uint8_t RIGHT_ALARM_RESET_PIN = 32;
constexpr bool RIGHT_FORWARD_DIR = DIR_CCW;

// PIN TOMBOL PANEL FISIK
constexpr uint8_t START_STOP_BTN_PIN = 40; // Active LOW (INPUT_PULLUP)
constexpr uint8_t RESET_BTN_PIN = 42;      // Active LOW (INPUT_PULLUP)
constexpr uint8_t E_STOP_BTN_PIN = 37;     // Active HIGH (level-triggered)
