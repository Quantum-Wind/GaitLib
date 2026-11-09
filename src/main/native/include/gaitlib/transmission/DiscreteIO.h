// Copyright (c) 2026 Quantum Wind
// SPDX-License-Identifier: BSD-3-Clause

#pragma once

#include <optional>

namespace gaitlib {

/** Everything a DiscreteTransmission reads from its hardware each loop. */
struct DiscreteIOInputs {
  /** False when the actuator or gear sensor is not responding. */
  bool connected = false;

  /**
   * Gear the mechanism reports as fully engaged (index into
   * DiscreteTransmissionConfig::gearRatios), or nothing while it is between
   * gears.
   */
  std::optional<int> engagedGear;

  /** Raw actuator position in the actuator's own units, for logging. */
  double actuatorPosition = 0.0;
};

/**
 * Hardware for a discrete shifter's actuator and gear sensing.
 *
 * The robot project implements this for whatever actuator selects the gear.
 * sim::DiscreteIOSim is the simulation.
 */
class DiscreteIO {
 public:
  virtual ~DiscreteIO() = default;

  /** Refreshes the inputs from hardware. Called once per loop. */
  virtual void UpdateInputs(DiscreteIOInputs& inputs) = 0;

  /** Moves the actuator to engage `gear`. */
  virtual void SetGear(int gear) = 0;

  /** Neutral the actuator. */
  virtual void Stop() = 0;
};

}  // namespace gaitlib
