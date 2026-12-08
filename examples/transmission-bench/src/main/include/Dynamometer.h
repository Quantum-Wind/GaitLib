// Copyright (c) 2026 Quantum Wind
// SPDX-License-Identifier: BSD-3-Clause

#pragma once

#include <optional>

#include <ctre/phoenix6/StatusSignal.hpp>
#include <ctre/phoenix6/TalonFX.hpp>
#include <ctre/phoenix6/controls/CoastOut.hpp>
#include <ctre/phoenix6/controls/NeutralOut.hpp>
#include <ctre/phoenix6/controls/TorqueCurrentFOC.hpp>
#include <ctre/phoenix6/controls/VelocityTorqueCurrentFOC.hpp>
#include <ctre/phoenix6/controls/VoltageOut.hpp>
#include <gaitlib/transmission/Transmission.h>
#include <units/angular_velocity.h>
#include <units/current.h>
#include <units/power.h>
#include <units/temperature.h>
#include <units/time.h>
#include <units/torque.h>
#include <units/voltage.h>

/** One loop's readings from both motors, referred to the transmission shafts. */
struct DynamometerReadings {
  /** Transmission input shaft speed. */
  units::revolutions_per_minute_t inputSpeed = 0_rpm;
  /** Transmission output shaft speed. */
  units::revolutions_per_minute_t outputSpeed = 0_rpm;
  /** Torque the input motor puts into the transmission input shaft. */
  units::torque::foot_pound_t inputTorque = 0_ftlb;
  /** Input motor torque current (Phoenix TorqueCurrent). */
  units::ampere_t inputTorqueCurrent = 0_A;
  /** Input motor stator current, for electrical power. */
  units::ampere_t inputStatorCurrent = 0_A;
  /** Input motor applied voltage, for electrical power. */
  units::volt_t inputVoltage = 0_V;
  /** Load motor torque current. */
  units::ampere_t loadTorqueCurrent = 0_A;
  /** Input motor rotor speed (what the shift interlocks protect). */
  units::revolutions_per_minute_t inputRotorSpeed = 0_rpm;
  /** Input motor supply (bus) voltage. */
  units::volt_t inputSupplyVoltage = 0_V;
  /** Input motor current drawn from the supply. */
  units::ampere_t inputSupplyCurrent = 0_A;
  /** Input motor temperature. */
  units::fahrenheit_t inputTemperature = 0_degF;
  /** Load motor applied voltage. */
  units::volt_t loadVoltage = 0_V;
  /** Load motor stator current. */
  units::ampere_t loadStatorCurrent = 0_A;
  /** Load motor current drawn from the supply (negative while it brakes). */
  units::ampere_t loadSupplyCurrent = 0_A;
  /** Load motor temperature. */
  units::fahrenheit_t loadTemperature = 0_degF;
};

/** What the dynamometer last told the motors. */
struct DynamometerCommands {
  /** Input speed setpoint; nothing unless the speed loop is running. */
  std::optional<units::revolutions_per_minute_t> inputSpeed;
  /** Input voltage; nothing unless the input is on a voltage. */
  std::optional<units::volt_t> inputVoltage;
  /** Load motor torque current setpoint (negative brakes forward rotation). */
  units::ampere_t loadTorqueCurrent = 0_A;
};

/**
 * The bench's two Falcon 500s (Phoenix Pro): one drives the transmission
 * input, either at a speed (VelocityTorqueCurrentFOC) or open-loop at a
 * voltage (VoltageOut with FOC), the other loads the output in
 * TorqueCurrentFOC. Both are configured so positive turns the transmission
 * forward.
 */
class Dynamometer {
 public:
  Dynamometer();

  /** Refreshes every status signal at once. Call once per loop. */
  void Refresh();

  /** Latest readings, from the last Refresh(). */
  const DynamometerReadings& GetReadings() const { return m_readings; }

  /** What the motors were last told. */
  const DynamometerCommands& GetCommands() const { return m_commands; }

  /**
   * What a GaitLib transmission needs this loop, with the ratio estimated
   * from the two encoders.
   */
  gaitlib::TransmissionContext GetContext(units::second_t dt) const;

  /** Runs the transmission input at `speed`. */
  void SetInputSpeed(units::revolutions_per_minute_t speed);

  /**
   * Drives the input motor open-loop at `voltage`, clamped to
   * bench::kMaxInputVoltage: no loop to tune, so the speed is whatever the
   * motor makes against the load.
   */
  void SetInputVoltage(units::volt_t voltage);

  /** Lets the input motor coast (torque cut). */
  void CoastInput();

  /**
   * Brakes the transmission output with `torque` (a magnitude, clamped to
   * bench::kMaxLoadTorque), always against the direction it turns.
   */
  void SetLoadTorque(units::torque::foot_pound_t torque);

  /** Neutral both motors. */
  void Stop();

  /** For the simulation. */
  ctre::phoenix6::hardware::TalonFX& GetInputMotor() { return m_input; }
  /** For the simulation. */
  ctre::phoenix6::hardware::TalonFX& GetLoadMotor() { return m_load; }

 private:
  ctre::phoenix6::hardware::TalonFX m_input;
  ctre::phoenix6::hardware::TalonFX m_load;

  ctre::phoenix6::StatusSignal<units::turns_per_second_t>& m_inputVelocity;
  ctre::phoenix6::StatusSignal<units::ampere_t>& m_inputTorqueCurrent;
  ctre::phoenix6::StatusSignal<units::ampere_t>& m_inputStatorCurrent;
  ctre::phoenix6::StatusSignal<units::volt_t>& m_inputVoltage;
  ctre::phoenix6::StatusSignal<units::turns_per_second_t>& m_loadVelocity;
  ctre::phoenix6::StatusSignal<units::ampere_t>& m_loadTorqueCurrent;
  ctre::phoenix6::StatusSignal<units::volt_t>& m_inputSupplyVoltage;
  ctre::phoenix6::StatusSignal<units::ampere_t>& m_inputSupplyCurrent;
  ctre::phoenix6::StatusSignal<units::celsius_t>& m_inputTemperature;
  ctre::phoenix6::StatusSignal<units::volt_t>& m_loadVoltage;
  ctre::phoenix6::StatusSignal<units::ampere_t>& m_loadStatorCurrent;
  ctre::phoenix6::StatusSignal<units::ampere_t>& m_loadSupplyCurrent;
  ctre::phoenix6::StatusSignal<units::celsius_t>& m_loadTemperature;

  ctre::phoenix6::controls::VelocityTorqueCurrentFOC m_velocityRequest{0_tps};
  ctre::phoenix6::controls::VoltageOut m_voltageRequest =
      ctre::phoenix6::controls::VoltageOut{0_V}.WithEnableFOC(true);
  ctre::phoenix6::controls::TorqueCurrentFOC m_torqueRequest{0_A};
  ctre::phoenix6::controls::CoastOut m_coastRequest;
  ctre::phoenix6::controls::NeutralOut m_neutralRequest;

  DynamometerReadings m_readings;
  DynamometerCommands m_commands;
};
