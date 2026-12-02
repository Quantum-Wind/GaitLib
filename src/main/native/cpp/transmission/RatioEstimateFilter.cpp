// Copyright (c) 2026 Quantum Wind
// SPDX-License-Identifier: BSD-3-Clause

#include "gaitlib/transmission/RatioEstimateFilter.h"

#include <units/math.h>

namespace gaitlib {

RatioEstimateFilter::RatioEstimateFilter(units::second_t timeConstant)
    : m_timeConstant{timeConstant} {}

std::optional<double> RatioEstimateFilter::Calculate(
    std::optional<double> estimate, units::second_t dt) {
  if (!estimate) {
    m_value.reset();
    return std::nullopt;
  }
  if (!m_value || m_timeConstant <= 0_s) {
    m_value = estimate;
    return m_value;
  }
  // Exact discretization of dx/dt = (u - x) / τ over dt.
  double alpha = 1.0 - units::math::exp(-dt / m_timeConstant);
  *m_value += alpha * (*estimate - *m_value);
  return m_value;
}

}  // namespace gaitlib
