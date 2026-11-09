// Copyright (c) 2026 Quantum Wind
// SPDX-License-Identifier: BSD-3-Clause

#include "gaitlib/control/shifting/SpeedThresholdPolicy.h"

#include <stdexcept>
#include <utility>

#include <units/math.h>

namespace gaitlib {

SpeedThresholdPolicy::SpeedThresholdPolicy(
    std::vector<double> ratios,
    std::vector<units::feet_per_second_t> shiftSpeeds,
    units::feet_per_second_t hysteresis)
    : m_ratios{std::move(ratios)},
      m_shiftSpeeds{std::move(shiftSpeeds)},
      m_hysteresis{hysteresis} {
  if (m_ratios.empty() || m_shiftSpeeds.size() + 1 != m_ratios.size()) {
    throw std::invalid_argument{
        "SpeedThresholdPolicy needs one fewer shift speed than ratios"};
  }
}

double SpeedThresholdPolicy::Calculate(const ShiftContext& context) {
  auto speed = units::math::abs(context.wheelSpeed);
  auto halfBand = m_hysteresis / 2.0;
  while (m_index + 1 < m_ratios.size() &&
         speed > m_shiftSpeeds[m_index] + halfBand) {
    ++m_index;
  }
  while (m_index > 0 && speed < m_shiftSpeeds[m_index - 1] - halfBand) {
    --m_index;
  }
  return m_ratios[m_index];
}

}  // namespace gaitlib
