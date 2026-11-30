#pragma once

#include <Arduino.h>
#include <Wire.h>

struct Bno055Sample {
  // Quaternion orientasi (tanpa satuan, ternormalisasi)
  float qx;
  float qy;
  float qz;
  float qw;
  // Kecepatan sudut (rad/s)
  float gx;
  float gy;
  float gz;
  // Akselerasi linier tanpa gravitasi (m/s^2)
  float ax;
  float ay;
  float az;
  // Status kalibrasi internal (0..3)
  uint8_t calSys;
  uint8_t calGyro;
  uint8_t calAccel;
};

class Bno055Driver {
public:
  explicit Bno055Driver(TwoWire &wire = Wire);

  // Auto-detect pada addrPrimary (0x28) atau addrAlt (0x29), lalu set mode IMUPLUS (6-DOF Accel+Gyro).
  bool begin(uint8_t addrPrimary = 0x28, uint8_t addrAlt = 0x29);
  bool readSample(Bno055Sample &out);
  uint8_t address() const { return _addr; }
  bool isConnected() const { return _connected; }

private:
  TwoWire &_wire;
  uint8_t _addr;
  bool _connected;

  bool probeAddress(uint8_t addr);
  bool writeReg(uint8_t reg, uint8_t value);
  bool readLen(uint8_t startReg, uint8_t *buffer, size_t len);
};
