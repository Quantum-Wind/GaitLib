// Copyright (c) 2026 Quantum Wind
// SPDX-License-Identifier: BSD-3-Clause

#pragma once

#include <cstddef>
#include <vector>

#include <units/velocity.h>

#include "gaitlib/control/shifting/ShiftPolicy.h"

namespace gaitlib {

/**
 * Classic shift points: pick a ratio from a list by wheel speed, with
 * hysteresis around each shift point. The natural fit for discrete shifters.
 */
class SpeedThresholdPolicy : public ShiftPolicy {
 public:
  /**
   * @param ratios Ratios from slowest to fastest (torque end first).
   * @param shiftSpeeds Wheel speed between ratios[i] and ratios[i + 1];
   *        one fewer than ratios, ascending.
   * @param hysteresis Width of the dead band centered on each shift speed.
   * @throws std::invalid_argument if ratios is empty or the sizes don't match.
   */
  SpeedThresholdPolicy(std::vector<double> ratios,
                       std::vector<units::feet_per_second_t> shiftSpeeds,
                       units::feet_per_second_t hysteresis = 0.98_fps);

  double Calculate(const ShiftContext& context) override;

 private:
  std::vector<double> m_ratios;
  std::vector<units::feet_per_second_t> m_shiftSpeeds;
  units::feet_per_second_t m_hysteresis;
  size_t m_index = 0;
};

}  // namespace gaitlib
