// Copyright (c) 2026 Quantum Wind
// SPDX-License-Identifier: BSD-3-Clause

#pragma once

#include <units/voltage.h>

#include "gaitlib/transmission/Transmission.h"

namespace gaitlib {

/**
 * A CVT ratio loop that runs on the roboRIO.
 *
 * By default CVTTransmission hands the ratio setpoint to CVTIO::SetRatio(), and
 * the CVTIO implementation decides how the actuator gets there. A
 * CVTActuatorController set with CVTTransmission::SetActuatorController()
 * closes the loop here instead, and its output goes to
 * CVTIO::SetActuatorVoltage(). Use one when the actuator has no suitable loop
 * of its own.
 */
class CVTActuatorController {
 public:
  virtual ~CVTActuatorController() = default;

  /**
   * Actuator voltage that drives the measured ratio toward `setpoint`.
   *
   * @param setpoint The ratio setpoint.
   * @param measured The measured ratio.
   * @param context The module's current drive state, for controllers that
   *        account for the load on the drive.
   */
  virtual units::volt_t Calculate(double setpoint, double measured,
                                  const TransmissionContext& context) = 0;

  /** Clears internal state (integrators). Called when the actuator stops. */
  virtual void Reset() = 0;
};

}  // namespace gaitlib
