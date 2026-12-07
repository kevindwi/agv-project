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

  /**
   * @brief Menginisialisasi sensor BNO055 pada mode fusi 6-DOF `IMUPLUS` (`0x08`).
   *
   * Melakukan auto-detect alamat `addrPrimary` (`0x28`) lalu fallback `addrAlt` (`0x29`)
   * dengan verifikasi Chip ID (`0xA0`), mengatur `REG_UNIT_SEL = 0x00` (satuan standar
   * `m/s^2` dan `dps`), lalu mengaktifkan `MODE_IMUPLUS` (Gyro + Accel tanpa Magnetometer)
   * agar heading yaw robot bebas gangguan medan magnet motor DC dan sasis logam.
   *
   * @param addrPrimary Alamat I2C utama (default `0x28`).
   * @param addrAlt     Alamat I2C cadangan (default `0x29`).
   * @return `true` jika sensor ditemukan dan berhasil masuk `MODE_IMUPLUS`, `false` jika gagal.
   */
  bool begin(uint8_t addrPrimary = 0x28, uint8_t addrAlt = 0x29);

  /**
   * @brief Membaca sampel orientasi, kecepatan sudut, akselerasi linier, dan kalibrasi BNO055.
   *
   * Konversi register raw ke satuan SI untuk fusi odometri ROS 2:
   * - Quaternion: `raw / 16384.0`, dinormalisasi ke panjang satuan; sampel dengan
   *   `norm < 1e-4` ditolak (`return false`) agar orientasi tidak valid tidak dikirim ke SBC.
   * - Gyroscope (`gx, gy, gz`): `(raw / 16.0) * (pi / 180.0)` [rad/s] (`gz > 0` = rotasi CCW/kiri).
   * - Linear acceleration (`ax, ay, az`): `raw / 100.0` [m/s^2] (tanpa gravitasi).
   *
   * **Deteksi gangguan I2C:** Jika transaksi baca gagal (mis. kabel longgar), `_connected`
   * langsung diset `false` sehingga pengiriman frame `I,...` berhenti dan `OdometryNode`
   * otomatis beralih ke fallback encoder roda sampai koneksi I2C pulih.
   *
   * @param out [out] Struktur hasil pembacaan sampel IMU valid.
   * @return `true` jika data valid siap dikirim, `false` jika sensor terputus atau belum siap.
   */
  bool readSample(Bno055Sample &out);
  uint8_t address() const { return _addr; }
  bool isConnected() const { return _connected; }

private:
  TwoWire &_wire;
  uint8_t _addr;
  bool _connected;

  bool probeAddress(uint8_t addr);
  bool writeReg(uint8_t reg, uint8_t value);

  /**
   * @brief Membaca `len` byte berurutan dari register I2C dengan kondisi STOP eksplisit.
   *
   * Menggunakan `endTransmission(true)` (bukan repeated-start) agar transaksi I2C
   * ESP32-S3 stabil menghadapi clock-stretching internal BNO055.
   */
  bool readLen(uint8_t startReg, uint8_t *buffer, size_t len);
};
