// Copyright (c) 2026 Quantum Wind
// SPDX-License-Identifier: BSD-3-Clause

#pragma once

#include <limits>

#include <units/angular_velocity.h>
#include <units/current.h>

#include "gaitlib/transmission/Transmission.h"

namespace gaitlib {

/** Conditions under which every transmission refuses to shift. */
struct ShiftInterlocks {
  /** Interlocks for a drive motor with this speed limit. */
  explicit ShiftInterlocks(units::revolutions_per_minute_t maxMotorSpeed)
      : maxMotorSpeed{maxMotorSpeed} {}

  /**
   * No shift starts while the drive motor draws more than this. Shifting
   * under heavy load is hard on any shifting mechanism. Unlimited by default.
   */
  units::ampere_t maxShiftCurrent =
      units::ampere_t{std::numeric_limits<double>::infinity()};

  /**
   * No downshift may push the drive motor past this speed. Set it from the
   * motor's limit.
   */
  units::revolutions_per_minute_t maxMotorSpeed;
};

/** True unless the drive current is above interlocks.maxShiftCurrent. */
bool CurrentAllowsShift(const TransmissionContext& context,
                        const ShiftInterlocks& interlocks);

/**
 * Highest ratio reachable from `currentRatio` without the drive motor
 * exceeding interlocks.maxMotorSpeed at the current wheel speed. Infinite
 * while the motor is stopped.
 */
double MaxRatioBeforeOverRev(double currentRatio,
                             const TransmissionContext& context,
                             const ShiftInterlocks& interlocks);

}  // namespace gaitlib
