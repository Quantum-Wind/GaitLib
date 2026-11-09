// Copyright (c) 2026 Quantum Wind
// SPDX-License-Identifier: BSD-3-Clause

#include "gaitlib/drive/Kinematics.h"

#include <units/math.h>

namespace gaitlib {

units::feet_per_second_t MotorToWheelSpeed(
    units::revolutions_per_minute_t motorSpeed, double ratio,
    const GaitModuleConfig& config) {
  return motorSpeed / (config.fixedReduction * ratio) * config.wheelRadius /
         1_rad;
}

units::revolutions_per_minute_t WheelToMotorSpeed(
    units::feet_per_second_t wheelSpeed, double ratio,
    const GaitModuleConfig& config) {
  return wheelSpeed / config.wheelRadius * config.fixedReduction * ratio *
         1_rad;
}

std::optional<double> EstimateRatio(
    units::revolutions_per_minute_t motorVelocity,
    units::revolutions_per_minute_t wheelVelocity,
    const GaitModuleConfig& config) {
  if (units::math::abs(wheelVelocity) < config.minRatioEstimationSpeed) {
    return std::nullopt;
  }
  double ratio = motorVelocity / (config.fixedReduction * wheelVelocity);
  return ratio;
}

}  // namespace gaitlib
