// Copyright (c) 2026 Quantum Wind
// SPDX-License-Identifier: BSD-3-Clause

#pragma once

#include <units/angular_velocity.h>

#include "gaitlib/control/shifting/ShiftPolicy.h"
#include "gaitlib/drive/GaitModuleConfig.h"

namespace gaitlib {

/**
 * Keeps the drive motor at a target speed (around its peak-power speed) for
 * the commanded wheel speed. Slow commands saturate at the torque end, fast
 * ones at the speed end.
 */
class PowerBandPolicy : public ShiftPolicy {
 public:
  /** Holds the drive motor at `targetMotorSpeed`. */
  PowerBandPolicy(const GaitModuleConfig& module,
                  units::revolutions_per_minute_t targetMotorSpeed);

  /** Infinite (the torque end) when the commanded speed is zero. */
  double Calculate(const ShiftContext& context) override;

 private:
  GaitModuleConfig m_module;
  units::revolutions_per_minute_t m_targetMotorSpeed;
};

}  // namespace gaitlib
