#pragma once

#include <stdint.h>

// Komunikasi Serial ke PC ROS 2
constexpr unsigned long SERIAL_BAUD_RATE = 115200;

// Pin I2C ESP32-S3-WROOM-1 untuk BNO055
constexpr int I2C_SDA_PIN = 8;
constexpr int I2C_SCL_PIN = 9;
// 100 kHz dipilih agar stabil terhadap clock-stretching BNO055
constexpr uint32_t I2C_CLOCK_HZ = 100000;

// Alamat I2C BNO055 (auto-detect 0x28 lalu fallback 0x29)
constexpr uint8_t BNO055_ADDR_PRIMARY = 0x28;
constexpr uint8_t BNO055_ADDR_ALT = 0x29;

// Periode pengiriman data IMU ke ROS 2 (20 ms = 50 Hz)
constexpr unsigned long PUBLISH_PERIOD_MS = 20;
// Interval percobaan reconnect jika sensor sempat lepas
constexpr unsigned long RECONNECT_INTERVAL_MS = 1000;
