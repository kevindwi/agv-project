#pragma once

namespace Kinematics {

constexpr float kPi = 3.14159265358979323846f;

struct WheelParams {
  float wheelDiameterM;
  float wheelSeparationM;
  int pulsesPerWheelRev;
  float controlPeriodSec;
};

struct WheelTickTargets {
  float leftTicks;
  float rightTicks;
};

/**
 * @brief Konversi kecepatan linier [m/s] & angular [rad/s] DDMR ke target delta ticks per siklus.
 */
inline WheelTickTargets computeWheelTicks(float linearMps, float angularRadps,
                                          const WheelParams &params) {
  const float leftMps = linearMps - (angularRadps * params.wheelSeparationM * 0.5f);
  const float rightMps = linearMps + (angularRadps * params.wheelSeparationM * 0.5f);
  const float metersPerTick =
      (kPi * params.wheelDiameterM) / static_cast<float>(params.pulsesPerWheelRev);

  WheelTickTargets targets;
  targets.leftTicks = (leftMps * params.controlPeriodSec) / metersPerTick;
  targets.rightTicks = (rightMps * params.controlPeriodSec) / metersPerTick;
  return targets;
}

} // namespace Kinematics
