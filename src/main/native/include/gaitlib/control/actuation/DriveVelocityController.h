// Copyright (c) 2026 Quantum Wind
// SPDX-License-Identifier: BSD-3-Clause

#pragma once

#include <optional>

#include <units/angular_velocity.h>

#include "gaitlib/drive/DriveOutput.h"

namespace gaitlib {

/**
 * A drive motor velocity loop that runs on the roboRIO.
 *
 * By default GaitModule sends velocity setpoints to the motor controller,
 * whose onboard loop has fixed gains. With a variable ratio, though, the
 * inertia the motor sees changes with the ratio, and with a discrete shifter
 * it drops to the bare rotor while rev-matching. A DriveVelocityController
 * set with GaitModule::SetDriveVelocityController() gets the engaged ratio
 * every loop, so it can account for that. It outputs a voltage
 * (ModuleIO::SetDriveVoltage()) or a torque current
 * (ModuleIO::SetDriveCurrent()), as GetOutputType() says.
 * LQIDriveVelocityController is the built-in one.
 */
class DriveVelocityController {
 public:
  virtual ~DriveVelocityController() = default;

  /**
   * What Calculate() returns. GaitModule checks it against the ModuleIO
   * when the controller is set, so it must not change afterwards.
   */
  virtual DriveOutput GetOutputType() const = 0;

  /**
   * Command that drives the motor toward `setpoint`: volts or amps, matching
   * GetOutputType().
   *
   * @param ratio The engaged transmission ratio, or nothing while the motor
   *        is decoupled from the wheel (rev-matching in neutral).
   */
  virtual DriveEffort Calculate(units::revolutions_per_minute_t setpoint,
                                units::revolutions_per_minute_t measured,
                                std::optional<double> ratio) = 0;

  /** Clears internal state (integrators). Called when the drive coasts or
   * stops. */
  virtual void Reset() = 0;
};

}  // namespace gaitlib
