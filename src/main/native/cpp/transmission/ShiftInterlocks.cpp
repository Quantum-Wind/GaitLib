// Copyright (c) 2026 Quantum Wind
// SPDX-License-Identifier: BSD-3-Clause

#include "gaitlib/transmission/ShiftInterlocks.h"

#include <units/math.h>

namespace gaitlib {

bool CurrentAllowsShift(const TransmissionContext& context,
                        const ShiftInterlocks& interlocks) {
  return units::math::abs(context.driveCurrent) <= interlocks.maxShiftCurrent;
}

double MaxRatioBeforeOverRev(double currentRatio,
                             const TransmissionContext& context,
                             const ShiftInterlocks& interlocks) {
  auto motorSpeed = units::math::abs(context.driveMotorVelocity);
  if (motorSpeed <= 0_rpm) {
    return std::numeric_limits<double>::infinity();
  }
  // At a fixed wheel speed, motor speed scales with the ratio.
  double headroom = interlocks.maxMotorSpeed / motorSpeed;
  return currentRatio * headroom;
}

}  // namespace gaitlib
