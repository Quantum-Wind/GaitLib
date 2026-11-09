// Copyright (c) 2026 Quantum Wind
// SPDX-License-Identifier: BSD-3-Clause

#pragma once

#include <units/angular_velocity.h>
#include <units/length.h>
#include <units/time.h>
#include <units/velocity.h>

namespace gaitlib {

/**
 * Geometry of one Gait module, independent of its shifting mechanism.
 *
 * Ratio conventions used throughout GaitLib (all are reductions, i.e. input
 * rotations per output rotation, so a bigger number means more torque and
 * less speed):
 *
 *   drive motor --[fixedReduction]--> transmission --[ratio]--> wheel
 *
 *   total reduction = fixedReduction * ratio
 *
 * The transmission's ratio comes from whichever Transmission the module uses
 * (CVTTransmission, DiscreteTransmission, FixedTransmission).
 *
 * The default values are placeholders. Fill them in from the module's CAD.
 */
struct GaitModuleConfig {
  /** Radius of the drive wheel. */
  units::inch_t wheelRadius = 2_in;

  /**
   * Product of every fixed reduction stage between the drive motor and the
   * wheel.
   */
  double fixedReduction = 5.0;

  /** Fastest the module will ever be commanded to drive. */
  units::feet_per_second_t maxWheelSpeed = 19.69_fps;

  /**
   * Period between Periodic() calls. Shift sequencing and energy metering
   * count time in loops of this length.
   */
  units::second_t loopPeriod = 20_ms;

  /**
   * Below this wheel speed the transmission ratio is not estimated from the
   * motor and wheel encoders (the quotient is too noisy near zero).
   */
  units::revolutions_per_minute_t minRatioEstimationSpeed = 47.7_rpm;
};

}  // namespace gaitlib
