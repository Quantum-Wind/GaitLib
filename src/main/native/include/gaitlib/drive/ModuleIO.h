// Copyright (c) 2026 Quantum Wind
// SPDX-License-Identifier: BSD-3-Clause

#pragma once

#include <stdexcept>

#include <frc/geometry/Rotation2d.h>
#include <units/angle.h>
#include <units/angular_velocity.h>
#include <units/current.h>
#include <units/voltage.h>

namespace gaitlib {

/** Everything the module reads from its drive and steer hardware each loop. */
struct ModuleIOInputs {
  /** False when the drive motor or wheel encoder is not responding. */
  bool driveConnected = false;
  /** False when the steer motor or steering encoder is not responding. */
  bool steerConnected = false;

  /**
   * Wheel-side (transmission output) angle. This must come from a sensor
   * after the transmission: with a variable ratio, motor rotations do not
   * map to distance.
   */
  units::turn_t wheelPosition = 0_tr;
  /** Wheel-side (transmission output) angular velocity. */
  units::revolutions_per_minute_t wheelVelocity = 0_rpm;

  /** Drive motor rotor velocity (before any reduction). */
  units::revolutions_per_minute_t driveMotorVelocity = 0_rpm;
  /** Voltage the drive motor controller is applying. */
  units::volt_t driveAppliedVoltage = 0_V;
  /** Drive motor stator current. */
  units::ampere_t driveCurrent = 0_A;

  /** Absolute module heading. */
  frc::Rotation2d steerAngle;
  /** Module heading rate. */
  units::degrees_per_second_t steerVelocity = 0_deg_per_s;
};

/**
 * Drive and steer hardware for one module.
 *
 * The shifting mechanism is not part of this interface: it belongs to the
 * module's Transmission (CVTIO, DiscreteIO), so the same ModuleIO works with
 * either mechanism.
 *
 * GaitLib does not depend on any motor-controller vendor library. The robot
 * project implements this interface with whatever hardware the module uses
 * (gaitlib-phoenix6 ships a TalonFX implementation). sim::ModuleIOSim is the
 * physics-simulation implementation.
 */
class ModuleIO {
 public:
  virtual ~ModuleIO() = default;

  /** Refreshes the inputs from hardware. Called once per loop. */
  virtual void UpdateInputs(ModuleIOInputs& inputs) = 0;

  /**
   * Closed-loop drive motor velocity (motor side, before any reduction), on
   * the motor controller. Whether its loop outputs voltage or torque current
   * is the implementation's setting (for example
   * phoenix6::ModuleIOTalonFXConfig::driveVelocityOutput).
   */
  virtual void SetDriveMotorVelocity(
      units::revolutions_per_minute_t velocity) = 0;

  /**
   * Open-loop drive motor voltage. Used when the drive velocity loop runs on
   * the roboRIO (GaitModule::SetDriveVelocityController(), e.g.
   * LQIDriveVelocityController).
   */
  virtual void SetDriveVoltage(units::volt_t voltage) = 0;

  /**
   * Whether SetDriveCurrent() works on this hardware. False by default;
   * override both to support torque-current control.
   */
  virtual bool SupportsDriveCurrent() const { return false; }

  /**
   * Open-loop drive motor torque current (stator amps, field-oriented). Used
   * when a roboRIO-side drive loop outputs DriveOutput::kTorqueCurrent.
   * GaitModule only calls it when SupportsDriveCurrent() is true.
   *
   * @throws std::logic_error unless overridden.
   */
  virtual void SetDriveCurrent(units::ampere_t current) {
    static_cast<void>(current);
    throw std::logic_error{"this ModuleIO has no torque-current control"};
  }

  /**
   * Coast the drive motor: no torque and no braking (unlike 0 V, which brakes
   * a brushless motor). GaitLib uses this to cut drive torque while a
   * discrete shifter changes gear.
   */
  virtual void SetDriveNeutral() = 0;

  /** Closed-loop module heading. */
  virtual void SetSteerAngle(const frc::Rotation2d& angle) = 0;

  /** Neutral all outputs. */
  virtual void Stop() = 0;
};

}  // namespace gaitlib
