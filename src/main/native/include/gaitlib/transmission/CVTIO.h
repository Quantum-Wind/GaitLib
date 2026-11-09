// Copyright (c) 2026 Quantum Wind
// SPDX-License-Identifier: BSD-3-Clause

#pragma once

#include <stdexcept>

#include <units/voltage.h>

namespace gaitlib {

/** Everything a CVTTransmission reads from its hardware each loop. */
struct CVTIOInputs {
  /** False when the actuator or ratio sensor is not responding. */
  bool connected = false;

  /** Measured CVT ratio (input rotations per output rotation). */
  double ratio = 1.0;

  /** Raw actuator position in the actuator's own units, for logging. */
  double actuatorPosition = 0.0;
};

/**
 * Hardware for a continuously variable transmission's ratio actuator.
 *
 * The robot project implements this for whatever actuator sets the CVT's
 * ratio. sim::CVTIOSim is the simulation.
 */
class CVTIO {
 public:
  virtual ~CVTIO() = default;

  /** Refreshes the inputs from hardware. Called once per loop. */
  virtual void UpdateInputs(CVTIOInputs& inputs) = 0;

  /** Ratio setpoint (input rotations per output rotation). */
  virtual void SetRatio(double ratio) = 0;

  /**
   * Whether SetActuatorVoltage() works, which a CVTActuatorController needs.
   * False by default.
   */
  virtual bool SupportsActuatorVoltage() const { return false; }

  /**
   * Open-loop actuator command from a CVTActuatorController. Throws
   * std::logic_error unless overridden along with SupportsActuatorVoltage().
   */
  virtual void SetActuatorVoltage(units::volt_t voltage) {
    static_cast<void>(voltage);
    throw std::logic_error{"this CVTIO doesn't support actuator voltage"};
  }

  /** Neutral the actuator. */
  virtual void Stop() = 0;
};

}  // namespace gaitlib
