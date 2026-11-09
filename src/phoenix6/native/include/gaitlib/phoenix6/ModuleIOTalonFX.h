// Copyright (c) 2026 Quantum Wind
// SPDX-License-Identifier: BSD-3-Clause

#pragma once

#include <ctre/phoenix6/CANBus.hpp>
#include <ctre/phoenix6/CANcoder.hpp>
#include <ctre/phoenix6/TalonFX.hpp>
#include <ctre/phoenix6/controls/CoastOut.hpp>
#include <ctre/phoenix6/controls/NeutralOut.hpp>
#include <ctre/phoenix6/controls/PositionVoltage.hpp>
#include <ctre/phoenix6/controls/TorqueCurrentFOC.hpp>
#include <ctre/phoenix6/controls/VelocityTorqueCurrentFOC.hpp>
#include <ctre/phoenix6/controls/VelocityVoltage.hpp>
#include <ctre/phoenix6/controls/VoltageOut.hpp>
#include <units/angle.h>
#include <units/current.h>

#include "gaitlib/drive/DriveOutput.h"
#include "gaitlib/drive/ModuleIO.h"

namespace gaitlib::phoenix6 {

/** CAN IDs, mounting, and gains for ModuleIOTalonFX. */
struct ModuleIOTalonFXConfig {
  /** Drive TalonFX CAN ID. */
  int driveMotorId = 0;
  /** Steer TalonFX CAN ID. */
  int steerMotorId = 0;
  /** Absolute CANcoder on the steering axis. */
  int steerEncoderId = 0;
  /**
   * CANcoder on the transmission output. With a variable ratio, drive motor
   * rotations don't map to wheel distance, so this sensor is required.
   */
  int wheelEncoderId = 0;
  /** Bus every device is on (default: the roboRIO bus). */
  ctre::phoenix6::CANBus canBus{};

  /** Wheel rotations per wheel encoder rotation. */
  double wheelEncoderToWheel = 1.0;
  /** Steer motor rotations per module rotation. */
  double steerReduction = 12.8;
  /** Steer CANcoder reading when the wheel points forward. */
  units::turn_t steerEncoderOffset = 0_tr;

  /** Drive motor turns clockwise-positive. */
  bool driveInverted = false;
  /** Steer motor turns clockwise-positive. */
  bool steerInverted = false;

  /**
   * Drive motor stator current limit. Also the peak torque current in
   * torque-current control.
   */
  units::ampere_t driveStatorCurrentLimit = 80_A;
  /** Steer motor stator current limit. */
  units::ampere_t steerStatorCurrentLimit = 40_A;

  /**
   * What the onboard drive velocity loop outputs: VelocityVoltage (kVoltage)
   * or VelocityTorqueCurrentFOC (kTorqueCurrent, needs Phoenix Pro). The
   * drive gains below are in that output's units.
   */
  DriveOutput driveVelocityOutput = DriveOutput::kVoltage;

  /**
   * Drive velocity gain, in Phoenix units: volts (or amps, in
   * kTorqueCurrent) per rotation/s of rotor velocity error. Torque-current
   * loops typically need tens of times the voltage gain (try 5).
   */
  double driveKP = 0.1;
  /** Static friction feedforward, volts (or amps). */
  double driveKS = 0.0;
  /**
   * Velocity feedforward, volts (or amps) per rotation/s. About 0.12 V for a
   * Kraken in kVoltage; near 0 in kTorqueCurrent, where holding a speed takes
   * only the load's current.
   */
  double driveKV = 0.12;

  /** Steer position gains, in Phoenix units (volts per module rotation). */
  double steerKP = 50.0;
  /** Steer derivative gain, volts per (module rotation/s). */
  double steerKD = 0.5;

  /**
   * Field-oriented commutation on the voltage-based requests (needs Phoenix
   * Pro): about 15% more peak power. Torque-current requests are always FOC.
   */
  bool useFOC = false;
};

/**
 * ModuleIO for a Gait module with Kraken/Falcon (TalonFX) drive and steer
 * motors, a steering CANcoder, and a wheel-side CANcoder.
 *
 * Drive uses VelocityVoltage or VelocityTorqueCurrentFOC on the rotor (per
 * driveVelocityOutput), and VoltageOut or TorqueCurrentFOC when GaitLib runs
 * the velocity loop itself. Steer uses PositionVoltage with the steering
 * CANcoder as a remote sensor and continuous wrap. The torque
 * cut during a shift is CoastOut; Stop() is NeutralOut (brake).
 *
 * Shifting hardware is not part of this IO: pair it with a CVTIO or DiscreteIO
 * for whatever actuator the transmission uses.
 */
class ModuleIOTalonFX : public ModuleIO {
 public:
  /** Creates and configures the four devices in `config`. */
  explicit ModuleIOTalonFX(const ModuleIOTalonFXConfig& config);

  void UpdateInputs(ModuleIOInputs& inputs) override;
  void SetDriveMotorVelocity(units::revolutions_per_minute_t velocity) override;
  void SetDriveVoltage(units::volt_t voltage) override;
  /** True: torque-current control needs a Phoenix Pro license on the drive
   * motor. */
  bool SupportsDriveCurrent() const override { return true; }
  void SetDriveCurrent(units::ampere_t current) override;
  void SetDriveNeutral() override;
  void SetSteerAngle(const frc::Rotation2d& angle) override;
  void Stop() override;

  /** The drive motor, for extra configuration or simulation. */
  ctre::phoenix6::hardware::TalonFX& GetDriveMotor() { return m_drive; }
  /** The steer motor, for extra configuration or simulation. */
  ctre::phoenix6::hardware::TalonFX& GetSteerMotor() { return m_steer; }
  /** The steering CANcoder, for extra configuration or simulation. */
  ctre::phoenix6::hardware::CANcoder& GetSteerEncoder() {
    return m_steerEncoder;
  }
  /** The wheel-side CANcoder, for extra configuration or simulation. */
  ctre::phoenix6::hardware::CANcoder& GetWheelEncoder() {
    return m_wheelEncoder;
  }

 private:
  ModuleIOTalonFXConfig m_config;
  ctre::phoenix6::hardware::TalonFX m_drive;
  ctre::phoenix6::hardware::TalonFX m_steer;
  ctre::phoenix6::hardware::CANcoder m_steerEncoder;
  ctre::phoenix6::hardware::CANcoder m_wheelEncoder;

  ctre::phoenix6::StatusSignal<units::turns_per_second_t>& m_driveVelocity;
  ctre::phoenix6::StatusSignal<units::volt_t>& m_driveVoltage;
  ctre::phoenix6::StatusSignal<units::ampere_t>& m_driveCurrent;
  ctre::phoenix6::StatusSignal<units::turn_t>& m_wheelPosition;
  ctre::phoenix6::StatusSignal<units::turns_per_second_t>& m_wheelVelocity;
  ctre::phoenix6::StatusSignal<units::turn_t>& m_steerPosition;
  ctre::phoenix6::StatusSignal<units::turns_per_second_t>& m_steerVelocity;

  ctre::phoenix6::controls::VelocityVoltage m_velocityRequest{0_tps};
  ctre::phoenix6::controls::PositionVoltage m_positionRequest{0_tr};
  ctre::phoenix6::controls::VelocityTorqueCurrentFOC m_velocityCurrentRequest{
      0_tps};
  ctre::phoenix6::controls::VoltageOut m_voltageRequest{0_V};
  ctre::phoenix6::controls::TorqueCurrentFOC m_currentRequest{0_A};
  ctre::phoenix6::controls::CoastOut m_coastRequest{};
  ctre::phoenix6::controls::NeutralOut m_neutralRequest{};
};

}  // namespace gaitlib::phoenix6
