#pragma once

#include "config.h"

namespace Kinematics {

/**
 * @brief Mengonversi perintah kecepatan bodi DDMR menjadi target pulsa encoder
 * per roda.
 *
 * Menggunakan kinematika diferensial dengan parameter `WHEEL_SEPARATION_M`
 * (0.48 m), `WHEEL_DIAMETER_M` (0.15 m), `PULSES_PER_WHEEL_REV` (900
 * ticks/rev), dan jendela kontrol `CONTROL_PERIOD_MS` (100 ms):
 * - `v_left  = linear - angular * (WHEEL_SEPARATION_M / 2)`
 * - `v_right = linear + angular * (WHEEL_SEPARATION_M / 2)`
 *
 * @param linear           Kecepatan linier robot [m/s] (positif = maju, negatif
 * = mundur).
 * @param angular          Kecepatan sudut yaw robot [rad/s] (positif = CCW /
 * belok kiri, negatif = CW / belok kanan).
 * @param targetLeftTicks  [out] Target delta encoder roda kiri [ticks / siklus
 * 100 ms] (positif = maju, negatif = mundur).
 * @param targetRightTicks [out] Target delta encoder roda kanan [ticks / siklus
 * 100 ms] (positif = maju, negatif = mundur).
 */
inline void computeWheelTicks(float linear, float angular,
                              float &targetLeftTicks, float &targetRightTicks) {
  const float leftMps = linear - angular * WHEEL_SEPARATION_M / 2.0f;
  const float rightMps = linear + angular * WHEEL_SEPARATION_M / 2.0f;

  const float dt = CONTROL_PERIOD_MS / 1000.0f;
  const float metersPerTick = (PI * WHEEL_DIAMETER_M) / PULSES_PER_WHEEL_REV;

  targetLeftTicks = leftMps * dt / metersPerTick;
  targetRightTicks = rightMps * dt / metersPerTick;
}

} // namespace Kinematics
