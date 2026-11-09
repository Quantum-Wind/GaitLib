// Copyright (c) 2026 Quantum Wind
// SPDX-License-Identifier: BSD-3-Clause

#include "gaitlib/control/shifting/PowerBandPolicy.h"

#include <limits>

#include <units/math.h>

#include "gaitlib/drive/Kinematics.h"

namespace gaitlib {

PowerBandPolicy::PowerBandPolicy(
    const GaitModuleConfig& module,
    units::revolutions_per_minute_t targetMotorSpeed)
    : m_module{module}, m_targetMotorSpeed{targetMotorSpeed} {}

double PowerBandPolicy::Calculate(const ShiftContext& context) {
  // Motor speed the wheel speed would need at a 1:1 ratio.
  auto motorSpeedAtUnity =
      WheelToMotorSpeed(units::math::abs(context.wheelSpeed), 1.0, m_module);
  if (motorSpeedAtUnity <= 0_rpm) {
    return std::numeric_limits<double>::infinity();
  }
  return m_targetMotorSpeed / motorSpeedAtUnity;
}

}  // namespace gaitlib
