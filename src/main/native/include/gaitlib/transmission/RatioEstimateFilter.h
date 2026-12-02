// Copyright (c) 2026 Quantum Wind
// SPDX-License-Identifier: BSD-3-Clause

#pragma once

#include <optional>

#include <units/time.h>

namespace gaitlib {

/**
 * First-order low-pass filter on the encoder ratio estimate
 * (TransmissionContext::estimatedRatio).
 *
 * The estimate divides two encoder speeds, so speed ripple and quantization
 * make it noisy, and a transmission that compares it to a tolerance every
 * loop flips state on that noise. This smooths it with a time constant that
 * works at any loop period.
 *
 * While there is no estimate (the wheel is too slow), the filter has nothing
 * to smooth: it returns nothing and starts again from the next estimate, so a
 * stale value never drags the new one.
 */
class RatioEstimateFilter {
 public:
  /** A filter with `timeConstant`; zero passes the estimate through. */
  explicit RatioEstimateFilter(units::second_t timeConstant);

  /**
   * Adds this loop's `estimate`, `dt` after the previous one, and returns the
   * filtered ratio; nothing without an estimate.
   */
  std::optional<double> Calculate(std::optional<double> estimate,
                                  units::second_t dt);

  /** Forgets the filtered value: the next estimate is taken as it is. */
  void Reset() { m_value.reset(); }

 private:
  units::second_t m_timeConstant;
  std::optional<double> m_value;
};

}  // namespace gaitlib
