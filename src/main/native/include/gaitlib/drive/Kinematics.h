// Copyright (c) 2026 Quantum Wind
// SPDX-License-Identifier: BSD-3-Clause

#pragma once

#include <optional>

#include <units/angular_velocity.h>
#include <units/velocity.h>

#include "gaitlib/drive/GaitModuleConfig.h"

namespace gaitlib {

/** Linear wheel speed produced by a drive motor speed at a transmission ratio.
 */
units::feet_per_second_t MotorToWheelSpeed(
    units::revolutions_per_minute_t motorSpeed, double ratio,
    const GaitModuleConfig& config);

/** Drive motor speed needed for a linear wheel speed at a transmission ratio.
 */
units::revolutions_per_minute_t WheelToMotorSpeed(
    units::feet_per_second_t wheelSpeed, double ratio,
    const GaitModuleConfig& config);

/**
 * Transmission ratio implied by the motor and wheel-side encoders:
 * motorVelocity / (fixedReduction * wheelVelocity).
 *
 * Returns nothing while the wheel is slower than
 * config.minRatioEstimationSpeed. A result that disagrees with the
 * transmission's own ratio sensor means the transmission isn't running at
 * the ratio it reports.
 */
std::optional<double> EstimateRatio(
    units::revolutions_per_minute_t motorVelocity,
    units::revolutions_per_minute_t wheelVelocity,
    const GaitModuleConfig& config);

}  // namespace gaitlib
