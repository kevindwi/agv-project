#pragma once
#include "motor.h"

class SpeedMonitor {
public:
  SpeedMonitor(Motor &right, Motor &left);

  /**
   * @brief Mengonversi delta pulsa encoder menjadi RPM roda dan kecepatan linier.
   *
   * Dieksekusi setiap interval `>= SPEED_READ_INTERVAL_MS` (1000 ms) menggunakan
   * `PULSES_PER_WHEEL_REV` (900 ticks/rev) dan keliling roda `PI * WHEEL_DIAMETER_M`:
   * - `wheel_rpm    = (pulses / dt_sec / 900) * 60` [rpm]
   * - `linear_speed = (PI * WHEEL_DIAMETER_M) * (wheel_rpm / 60)` [m/s]
   *
   * Tanda positif (`+`) menyatakan putaran/gerak maju dan negatif (`-`) mundur.
   * @warning Memanggil Motor::getAndResetPulses() sehingga mengosongkan counter encoder;
   *          jangan digunakan bersamaan dengan loop kontrol FSM::update().
   */
  void update();

  // Buang pulsa yang menumpuk dan mulai jendela sampling baru.
  void reset();

private:
  Motor &_right;
  Motor &_left;
  unsigned long _lastUpdateTime;
};
