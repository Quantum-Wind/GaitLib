// Copyright (c) 2026 Quantum Wind
// SPDX-License-Identifier: BSD-3-Clause

#pragma once

#include <limits>
#include <memory>

#include <frc/controller/PIDController.h>
#include <frc/simulation/DCMotorSim.h>
#include <frc/system/plant/DCMotor.h>
#include <units/current.h>
#include <units/moment_of_inertia.h>
#include <units/time.h>

#include "gaitlib/drive/ImperialUnits.h"
#include "gaitlib/drive/DriveOutput.h"
#include "gaitlib/drive/GaitModuleConfig.h"
#include "gaitlib/drive/ModuleIO.h"
#include "gaitlib/sim/SimGearbox.h"

namespace gaitlib::sim {

/** Motors, inertias, and gains for ModuleIOSim. */
struct ModuleIOSimConstants {
  /** Drive motor model. */
  frc::DCMotor driveMotor = frc::DCMotor::KrakenX60(1);
  /** Steer motor model. */
  frc::DCMotor steerMotor = frc::DCMotor::KrakenX60(1);

  /** Motor rotations per module rotation. */
  double steerReduction = 12.8;

  /**
   * Drivetrain inertia reflected to one wheel. RobotInertiaPerWheel() (in
   * DriveCycleSim.h) computes it from robot mass.
   */
  pound_square_foot_t wheelInertia = pound_square_foot_t{0.5933};

  /** Inertia of the drive motor's rotor and the parts that spin with it. */
  pound_square_foot_t driveMotorInertia = pound_square_foot_t{0.002373};

  /** Module inertia about the steering axis. */
  pound_square_foot_t steerInertia = pound_square_foot_t{0.09492};

  /** Drive stator current limit. Unlimited by default. */
  units::ampere_t driveCurrentLimit =
      units::ampere_t{std::numeric_limits<double>::infinity()};

  /** Simulation step; must match GaitModuleConfig::loopPeriod. */
  units::second_t loopPeriod = 20_ms;

  /**
   * What the simulated onboard drive velocity loop (SetDriveMotorVelocity())
   * outputs.
   */
  DriveOutput driveVelocityOutput = DriveOutput::kVoltage;

  /** Drive velocity loop gain, volts per RPM of motor velocity error. */
  volts_per_rpm_t driveKp{0.0010472};

  /**
   * Drive velocity loop gain with DriveOutput::kTorqueCurrent, amps per RPM
   * of motor velocity error.
   */
  amps_per_rpm_t driveCurrentKp{0.10472};
  /** Steer position loop gain, volts per degree of heading error. */
  double steerKp = 0.13963;
};

/**
 * Physics simulation of a module's drive and steer.
 *
 * The drive motor is coupled to the wheel through whatever ratio the shared
 * SimGearbox holds (written by CVTIOSim or DiscreteIOSim), so a shift changes
 * how hard the motor has to work. In neutral, the wheel coasts and the motor
 * spins only its own rotor. SetDriveNeutral() coasts the motor (no current);
 * Stop() applies 0 V, which brakes it. When a gear engages, angular momentum is
 * conserved, so a badly rev-matched shift shows up as a speed jump.
 *
 * Torque-current commands (SetDriveCurrent(), or the velocity loop with
 * DriveOutput::kTorqueCurrent) are ideal: the current holds for the whole
 * step as long as the battery can supply the voltage it takes, and the motor
 * falls back to full voltage once it can't.
 *
 * Each UpdateInputs() call advances the simulation by one loopPeriod.
 */
class ModuleIOSim : public ModuleIO {
 public:
  /** Simulates a module with `config` geometry, coupled through `gearbox`. */
  ModuleIOSim(const GaitModuleConfig& config,
              std::shared_ptr<const SimGearbox> gearbox,
              const ModuleIOSimConstants& constants = {});

  void UpdateInputs(ModuleIOInputs& inputs) override;
  void SetDriveMotorVelocity(units::revolutions_per_minute_t velocity) override;
  void SetDriveVoltage(units::volt_t voltage) override;
  bool SupportsDriveCurrent() const override { return true; }
  void SetDriveCurrent(units::ampere_t current) override;
  void SetDriveNeutral() override;
  void SetSteerAngle(const frc::Rotation2d& angle) override;
  void Stop() override;

 private:
  GaitModuleConfig m_config;
  std::shared_ptr<const SimGearbox> m_gearbox;
  ModuleIOSimConstants m_constants;

  frc::sim::DCMotorSim m_steerSim;
  frc::PIDController m_steerController;

  units::revolutions_per_minute_t m_driveMotorVelocity = 0_rpm;
  units::revolutions_per_minute_t m_wheelVelocity = 0_rpm;
  units::turn_t m_wheelPosition = 0_tr;
  enum class DriveRequest { kVelocity, kVoltage, kCurrent, kCoast };

  units::volt_t m_driveVoltage = 0_V;
  units::ampere_t m_driveCurrent = 0_A;
  units::volt_t m_driveOpenLoopVoltage = 0_V;
  units::ampere_t m_driveOpenLoopCurrent = 0_A;
  units::volt_t m_steerVoltage = 0_V;
  bool m_wasEngaged;

  DriveRequest m_driveRequest = DriveRequest::kVoltage;
  bool m_steerClosedLoop = false;
  units::revolutions_per_minute_t m_driveSetpoint = 0_rpm;
  frc::Rotation2d m_steerSetpoint;
};

}  // namespace gaitlib::sim
