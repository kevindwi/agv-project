#include "bno055.h"
#include <math.h>

namespace {
constexpr uint8_t REG_CHIP_ID = 0x00;
constexpr uint8_t REG_PAGE_ID = 0x07;
constexpr uint8_t REG_GYR_DATA_X_LSB = 0x14;
constexpr uint8_t REG_QUA_DATA_W_LSB = 0x20;
constexpr uint8_t REG_LIA_DATA_X_LSB = 0x28;
constexpr uint8_t REG_CALIB_STAT = 0x35;
constexpr uint8_t REG_UNIT_SEL = 0x3B;
constexpr uint8_t REG_OPR_MODE = 0x3D;
constexpr uint8_t REG_PWR_MODE = 0x3E;
constexpr uint8_t REG_SYS_TRIGGER = 0x3F;

constexpr uint8_t BNO055_CHIP_ID = 0xA0;
constexpr uint8_t MODE_CONFIG = 0x00;
// IMUPLUS (0x08): Fusi hardware 6-DOF (Gyro + Accel) tanpa Magnetometer
// sehingga bebas gangguan medan magnet motor DC dan sasis logam AGV.
constexpr uint8_t MODE_IMUPLUS = 0x08;
constexpr uint8_t POWER_NORMAL = 0x00;

constexpr float QUAT_SCALE = 1.0f / 16384.0f;
constexpr float DPS_TO_RADS = (float)M_PI / 180.0f;
constexpr float GYRO_SCALE_RADS = (1.0f / 16.0f) * DPS_TO_RADS;
constexpr float ACCEL_SCALE_MS2 = 1.0f / 100.0f;

inline int16_t unpackInt16(const uint8_t *buf, size_t offset) {
  return (int16_t)((uint16_t)buf[offset] | ((uint16_t)buf[offset + 1] << 8));
}
} // namespace

Bno055Driver::Bno055Driver(TwoWire &wire)
    : _wire(wire), _addr(0), _connected(false) {}

bool Bno055Driver::probeAddress(uint8_t addr) {
  _addr = addr;
  uint8_t id = 0;
  if (!readLen(REG_CHIP_ID, &id, 1)) {
    return false;
  }
  return id == BNO055_CHIP_ID;
}

bool Bno055Driver::begin(uint8_t addrPrimary, uint8_t addrAlt) {
  _connected = false;

  // BNO055 membutuhkan waktu startup ~650 ms sejak power-on
  if (!probeAddress(addrPrimary) && !probeAddress(addrAlt)) {
    delay(50);
    if (!probeAddress(addrPrimary) && !probeAddress(addrAlt)) {
      return false;
    }
  }

  // Masuk ke CONFIG_MODE sebelum konfigurasi register
  if (!writeReg(REG_OPR_MODE, MODE_CONFIG))
    return false;
  delay(25);

  // Pastikan Page 0 aktif, power normal, satuan standar (m/s^2, dps, deg), osilator internal
  if (!writeReg(REG_PAGE_ID, 0x00))
    return false;
  if (!writeReg(REG_PWR_MODE, POWER_NORMAL))
    return false;
  delay(10);
  if (!writeReg(REG_UNIT_SEL, 0x00))
    return false;
  if (!writeReg(REG_SYS_TRIGGER, 0x00))
    return false;
  delay(10);

  // Aktifkan fusi 6-DOF IMUPLUS
  if (!writeReg(REG_OPR_MODE, MODE_IMUPLUS))
    return false;
  delay(20);

  _connected = true;
  return true;
}

bool Bno055Driver::readSample(Bno055Sample &out) {
  if (!_connected)
    return false;

  // Verifikasi chip masih merespons (deteksi cepat bila kabel I2C longgar)
  uint8_t gyroBuf[6];
  uint8_t quatBuf[8];
  uint8_t liaBuf[6];
  uint8_t calStat = 0;

  if (!readLen(REG_GYR_DATA_X_LSB, gyroBuf, sizeof(gyroBuf)) ||
      !readLen(REG_QUA_DATA_W_LSB, quatBuf, sizeof(quatBuf)) ||
      !readLen(REG_LIA_DATA_X_LSB, liaBuf, sizeof(liaBuf)) ||
      !readLen(REG_CALIB_STAT, &calStat, 1)) {
    _connected = false;
    return false;
  }

  const float qwRaw = unpackInt16(quatBuf, 0) * QUAT_SCALE;
  const float qxRaw = unpackInt16(quatBuf, 2) * QUAT_SCALE;
  const float qyRaw = unpackInt16(quatBuf, 4) * QUAT_SCALE;
  const float qzRaw = unpackInt16(quatBuf, 6) * QUAT_SCALE;

  const float norm =
      sqrtf(qwRaw * qwRaw + qxRaw * qxRaw + qyRaw * qyRaw + qzRaw * qzRaw);
  if (norm < 1e-4f) {
    // Data belum siap sesaat sesudah mode switch
    return false;
  }

  out.qw = qwRaw / norm;
  out.qx = qxRaw / norm;
  out.qy = qyRaw / norm;
  out.qz = qzRaw / norm;

  out.gx = unpackInt16(gyroBuf, 0) * GYRO_SCALE_RADS;
  out.gy = unpackInt16(gyroBuf, 2) * GYRO_SCALE_RADS;
  out.gz = unpackInt16(gyroBuf, 4) * GYRO_SCALE_RADS;

  out.ax = unpackInt16(liaBuf, 0) * ACCEL_SCALE_MS2;
  out.ay = unpackInt16(liaBuf, 2) * ACCEL_SCALE_MS2;
  out.az = unpackInt16(liaBuf, 4) * ACCEL_SCALE_MS2;

  out.calSys = (calStat >> 6) & 0x03;
  out.calGyro = (calStat >> 4) & 0x03;
  out.calAccel = (calStat >> 2) & 0x03;

  return true;
}

bool Bno055Driver::writeReg(uint8_t reg, uint8_t value) {
  _wire.beginTransmission(_addr);
  _wire.write(reg);
  _wire.write(value);
  return _wire.endTransmission() == 0;
}

bool Bno055Driver::readLen(uint8_t startReg, uint8_t *buffer, size_t len) {
  _wire.beginTransmission(_addr);
  _wire.write(startReg);
  if (_wire.endTransmission(false) != 0) {
    return false;
  }
  const size_t received = _wire.requestFrom(_addr, (uint8_t)len);
  if (received != len) {
    return false;
  }
  for (size_t i = 0; i < len; ++i) {
    buffer[i] = (uint8_t)_wire.read();
  }
  return true;
}
