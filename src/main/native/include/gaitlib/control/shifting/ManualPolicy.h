// Copyright (c) 2026 Quantum Wind
// SPDX-License-Identifier: BSD-3-Clause

#pragma once

#include "gaitlib/control/shifting/ShiftPolicy.h"

namespace gaitlib {

/** A ratio chosen by the driver or an autonomous routine. */
class ManualPolicy : public ShiftPolicy {
 public:
  /** Starts at `ratio`. */
  explicit ManualPolicy(double ratio = 1.0) : m_ratio{ratio} {}

  /** Sets the ratio to return. */
  void SetRatio(double ratio) { m_ratio = ratio; }
  /** The ratio being returned. */
  double GetRatio() const { return m_ratio; }

  double Calculate(const ShiftContext& context) override;

 private:
  double m_ratio;
};

}  // namespace gaitlib
