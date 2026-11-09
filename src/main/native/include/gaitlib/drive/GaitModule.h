// Copyright (c) 2026 Quantum Wind
// SPDX-License-Identifier: BSD-3-Clause

#pragma once

#include <memory>
#include <optional>

#include <frc/kinematics/SwerveModulePosition.h>
#include <frc/kinematics/SwerveModuleState.h>
#include <units/voltage.h>
#include <wpi/sendable/Sendable.h>
#include <wpi/sendable/SendableHelper.h>

#include "gaitlib/control/actuation/DriveVelocityController.h"
#include "gaitlib/control/shifting/ShiftPolicy.h"
#include "gaitlib/drive/EnergyMeter.h"
#include "gaitlib/drive/GaitModuleConfig.h"
#include "gaitlib/drive/ModuleIO.h"
#include "gaitlib/transmission/Transmission.h"

namespace gaitlib {

/**
 * One Gait swerve module: steering, drive, and a shifting mechanism.
 *
 * Speaks the standard WPILib swerve types, so it drops into
 * frc::SwerveDriveKinematics / frc::SwerveDrivePoseEstimator like any other
 * module (GaitDrive does this for you). Per loop:
 *
 *   module.Periodic();                  // read sensors
 *   module.SetDesiredState(state);      // command drive, steer, and ratio
 *
 * The mechanism is whatever Transmission the module is given; the module
 * only uses the common interface. The ShiftPolicy picks the wanted ratio;
 * the transmission decides how the drive motor behaves while it gets there
 * (see DriveMode).
 */
class GaitModule : public wpi::Sendable,
                   public wpi::SendableHelper<GaitModule> {
 public:
  /**
   * @param policy Ratio selection. If null, SetDesiredState(state) holds the
   *        current ratio setpoint.
   */
  GaitModule(const GaitModuleConfig& config, std::unique_ptr<ModuleIO> io,
             std::unique_ptr<Transmission> transmission,
             std::unique_ptr<ShiftPolicy> policy = nullptr);

  /** Reads hardware inputs. Call once per loop before using the getters. */
  void Periodic();

  /**
   * Optimizes, cosine-scales, and applies a module state, with the ratio
   * from this module's ShiftPolicy (or the current setpoint if it has none).
   */
  void SetDesiredState(frc::SwerveModuleState desiredState);

  /**
   * Same, but with an explicitly chosen ratio instead of the module's own
   * policy. GaitDrive uses this so all modules shift together.
   */
  void SetDesiredState(frc::SwerveModuleState desiredState, double ratio);

  /** Neutral all outputs. */
  void Stop();

  /** Measured wheel speed and heading. */
  frc::SwerveModuleState GetState() const;
  /** Measured wheel distance and heading, for odometry. */
  frc::SwerveModulePosition GetPosition() const;

  /** Ratio the drive is running through. */
  double GetRatio() const { return m_transmission->GetEffectiveRatio(); }

  /** Ratio the transmission is moving to. */
  double GetRatioSetpoint() const { return m_transmission->GetRatioSetpoint(); }

  /** Ratio implied by the encoders, when the wheel is fast enough to tell. */
  std::optional<double> GetEstimatedRatio() const { return m_estimatedRatio; }

  /**
   * Runs the drive velocity loop on the roboRIO with `controller` (for
   * example LQIDriveVelocityController) instead of the motor controller's
   * onboard loop. The module then commands ModuleIO::SetDriveVoltage() or
   * ModuleIO::SetDriveCurrent(), per the controller's output type. Pass
   * nullptr to go back to onboard velocity control.
   *
   * @throws std::invalid_argument if the controller outputs torque current
   *         and the ModuleIO doesn't support it.
   */
  void SetDriveVelocityController(
      std::unique_ptr<DriveVelocityController> controller);

  /**
   * What this module's ShiftPolicy optimizes for. Defaults to
   * ShiftObjective::Speed(). (In a GaitDrive, the GaitMode decides.)
   */
  void SetShiftObjective(const ShiftObjective& objective) {
    m_objective = objective;
  }
  /** The objective passed to this module's ShiftPolicy. */
  const ShiftObjective& GetShiftObjective() const { return m_objective; }

  /** Battery voltage passed to the ShiftPolicy. Defaults to 12 V. */
  void SetBatteryVoltage(units::volt_t voltage) { m_batteryVoltage = voltage; }

  /** Latest drive and steer readings. */
  const ModuleIOInputs& GetInputs() const { return m_inputs; }
  /** The configuration this module was built with. */
  const GaitModuleConfig& GetConfig() const { return m_config; }
  /** The module's shifting mechanism. */
  Transmission& GetTransmission() { return *m_transmission; }
  /** The module's shifting mechanism. */
  const Transmission& GetTransmission() const { return *m_transmission; }
  /** Drive motor energy use. */
  const EnergyMeter& GetEnergyMeter() const { return m_energy; }
  /** Drive motor energy use (for Reset()). */
  EnergyMeter& GetEnergyMeter() { return m_energy; }

  /**
   * Publishes speed, angle, distance, ratios, shift state, and drive motor
   * telemetry.
   */
  void InitSendable(wpi::SendableBuilder& builder) override;

 private:
  frc::SwerveModuleState Prepare(frc::SwerveModuleState state) const;
  void Apply(const frc::SwerveModuleState& state, double ratio);
  void SetDriveVelocity(units::revolutions_per_minute_t velocity,
                        std::optional<double> ratio);

  GaitModuleConfig m_config;
  std::unique_ptr<ModuleIO> m_io;
  std::unique_ptr<Transmission> m_transmission;
  std::unique_ptr<ShiftPolicy> m_policy;
  std::unique_ptr<DriveVelocityController> m_driveVelocityController;
  ModuleIOInputs m_inputs;
  std::optional<double> m_estimatedRatio;
  units::volt_t m_batteryVoltage = 12_V;
  ShiftObjective m_objective = ShiftObjective::Speed();
  EnergyMeter m_energy;
};

}  // namespace gaitlib
