// Copyright (c) 2026 Quantum Wind
// SPDX-License-Identifier: BSD-3-Clause

#pragma once

#include <variant>

#include <units/current.h>
#include <units/voltage.h>

namespace gaitlib {

/**
 * What the drive motor is commanded in.
 *
 * Voltage control sets the motor's terminal voltage, so its torque falls as
 * back-EMF rises with speed. Torque-current control (Phoenix 6
 * TorqueCurrentFOC and friends) sets the stator current, so torque follows the
 * command directly up to the motor's voltage limit, independent of speed and
 * battery voltage.
 *
 * Torque-current control is always field-oriented. Field-oriented
 * commutation on voltage requests (Phoenix's EnableFOC) is a separate,
 * hardware-specific option that doesn't change the commanded quantity.
 */
enum class DriveOutput {
  /** Volts (VoltageOut, VelocityVoltage). */
  kVoltage,
  /** Amps of stator torque current (TorqueCurrentFOC,
     VelocityTorqueCurrentFOC). */
  kTorqueCurrent,
};

/** A drive motor command: volts or amps of torque current. */
using DriveEffort = std::variant<units::volt_t, units::ampere_t>;

}  // namespace gaitlib
