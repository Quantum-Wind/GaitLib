// Copyright (c) 2026 Quantum Wind
// SPDX-License-Identifier: BSD-3-Clause

#pragma once

#include <optional>

namespace gaitlib::sim {

/**
 * The simulated mechanical link between drive motor and wheel.
 *
 * The transmission sim (CVTIOSim, DiscreteIOSim) writes the ratio it is in;
 * ModuleIOSim reads it to couple motor and wheel. Share one instance between
 * them with std::shared_ptr. An empty ratio means neutral: the wheel coasts
 * and the motor spins freely.
 *
 * A FixedTransmission has no IO, so when simulating one, set engagedRatio to
 * its ratio yourself.
 */
struct SimGearbox {
  /** Engaged ratio, or nothing in neutral. */
  std::optional<double> engagedRatio = 1.0;
};

}  // namespace gaitlib::sim
