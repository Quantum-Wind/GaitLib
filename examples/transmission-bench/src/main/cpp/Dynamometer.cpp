// Copyright (c) 2026 Quantum Wind
// SPDX-License-Identifier: BSD-3-Clause

#include "Dynamometer.h"

#include <frc/system/plant/DCMotor.h>
#include <gaitlib/drive/Kinematics.h>
#include <units/math.h>

#include "BenchConstants.h"

namespace ctre6 = ctre::phoenix6;

namespace {
/** Motor torque per amp of torque current (FOC). */
constexpr auto kKt = bench::kMotor.Kt;

ctre6::configs::TalonFXConfiguration MotorConfig(bool inverted) {
  ctre6::configs::TalonFXConfiguration config;
  config.MotorOutput.Inverted =
      inverted ? ctre6::signals::InvertedValue::Clockwise_Positive
               : ctre6::signals::InvertedValue::CounterClockwise_Positive;
  config.MotorOutput.NeutralMode = ctre6::signals::NeutralModeValue::Coast;
  config.CurrentLimits.StatorCurrentLimit = bench::kCurrentLimit;
  config.CurrentLimits.StatorCurrentLimitEnable = true;
  config.CurrentLimits.SupplyCurrentLimit = bench::kSupplyCurrentLimit;
  config.CurrentLimits.SupplyCurrentLimitEnable = true;
  // No step down to a lower limit after a while: a measurement holds a
  // steady load for seconds.
  config.CurrentLimits.SupplyCurrentLowerTime = 0_s;
  config.TorqueCurrent.PeakForwardTorqueCurrent = bench::kCurrentLimit;
  config.TorqueCurrent.PeakReverseTorqueCurrent = -bench::kCurrentLimit;
  return config;
}
}  // namespace

Dynamometer::Dynamometer()
    : m_input{bench::kInputMotorId, ctre6::CANBus{bench::kCanBus}},
      m_load{bench::kLoadMotorId, ctre6::CANBus{bench::kCanBus}},
      m_inputVelocity{m_input.GetVelocity(false)},
      m_inputTorqueCurrent{m_input.GetTorqueCurrent(false)},
      m_inputStatorCurrent{m_input.GetStatorCurrent(false)},
      m_inputVoltage{m_input.GetMotorVoltage(false)},
      m_loadVelocity{m_load.GetVelocity(false)},
      m_loadTorqueCurrent{m_load.GetTorqueCurrent(false)},
      m_inputSupplyVoltage{m_input.GetSupplyVoltage(false)},
      m_inputSupplyCurrent{m_input.GetSupplyCurrent(false)},
      m_inputTemperature{m_input.GetDeviceTemp(false)},
      m_loadVoltage{m_load.GetMotorVoltage(false)},
      m_loadStatorCurrent{m_load.GetStatorCurrent(false)},
      m_loadSupplyCurrent{m_load.GetSupplyCurrent(false)},
      m_loadTemperature{m_load.GetDeviceTemp(false)} {
  auto input = MotorConfig(bench::kInputInverted);
  input.Slot0.kP = bench::kInputKP;
  input.Slot0.kI = bench::kInputKI;
  m_input.GetConfigurator().Apply(input);
  m_load.GetConfigurator().Apply(MotorConfig(bench::kLoadInverted));

  // Everything the efficiency math uses, sampled together at 100 Hz.
  ctre6::BaseStatusSignal::SetUpdateFrequencyForAll(
      100_Hz, m_inputVelocity, m_inputTorqueCurrent, m_inputStatorCurrent,
      m_inputVoltage, m_loadVelocity, m_loadTorqueCurrent);
  // For the log: how hard each motor works, and what it costs the supply.
  ctre6::BaseStatusSignal::SetUpdateFrequencyForAll(
      50_Hz, m_inputSupplyVoltage, m_inputSupplyCurrent, m_loadVoltage,
      m_loadStatorCurrent, m_loadSupplyCurrent);
  ctre6::BaseStatusSignal::SetUpdateFrequencyForAll(4_Hz, m_inputTemperature,
                                                    m_loadTemperature);
}

void Dynamometer::Refresh() {
  ctre6::BaseStatusSignal::RefreshAll(
      m_inputVelocity, m_inputTorqueCurrent, m_inputStatorCurrent,
      m_inputVoltage, m_loadVelocity, m_loadTorqueCurrent, m_inputSupplyVoltage,
      m_inputSupplyCurrent, m_inputTemperature, m_loadVoltage,
      m_loadStatorCurrent, m_loadSupplyCurrent, m_loadTemperature);
  units::revolutions_per_minute_t inputRotor = m_inputVelocity.GetValue();
  units::revolutions_per_minute_t loadRotor = m_loadVelocity.GetValue();

  m_readings.inputRotorSpeed = inputRotor;
  m_readings.inputSpeed = inputRotor / bench::kInputCoupling;
  m_readings.outputSpeed = loadRotor / bench::kOutputCoupling;
  m_readings.inputTorqueCurrent = m_inputTorqueCurrent.GetValue();
  m_readings.inputTorque =
      m_readings.inputTorqueCurrent * kKt * bench::kInputCoupling;
  m_readings.inputStatorCurrent = m_inputStatorCurrent.GetValue();
  m_readings.inputVoltage = m_inputVoltage.GetValue();
  m_readings.loadTorqueCurrent = m_loadTorqueCurrent.GetValue();
  m_readings.inputSupplyVoltage = m_inputSupplyVoltage.GetValue();
  m_readings.inputSupplyCurrent = m_inputSupplyCurrent.GetValue();
  m_readings.inputTemperature = m_inputTemperature.GetValue();
  m_readings.loadVoltage = m_loadVoltage.GetValue();
  m_readings.loadStatorCurrent = m_loadStatorCurrent.GetValue();
  m_readings.loadSupplyCurrent = m_loadSupplyCurrent.GetValue();
  m_readings.loadTemperature = m_loadTemperature.GetValue();
}

gaitlib::TransmissionContext Dynamometer::GetContext(units::second_t dt) const {
  gaitlib::TransmissionContext context;
  context.driveMotorVelocity = m_readings.inputRotorSpeed;
  context.wheelVelocity = m_readings.outputSpeed;
  context.driveCurrent = m_readings.inputStatorCurrent;
  context.estimatedRatio =
      gaitlib::EstimateRatio(m_readings.inputRotorSpeed, m_readings.outputSpeed,
                             bench::EstimationConfig());
  context.dt = dt;
  return context;
}

void Dynamometer::SetInputSpeed(units::revolutions_per_minute_t speed) {
  m_input.SetControl(m_velocityRequest.WithVelocity(speed * bench::kInputCoupling));
  m_commands.inputSpeed = speed;
  m_commands.inputVoltage.reset();
}

void Dynamometer::SetInputVoltage(units::volt_t voltage) {
  voltage = units::math::max(-bench::kMaxInputVoltage,
                             units::math::min(voltage, bench::kMaxInputVoltage));
  m_input.SetControl(m_voltageRequest.WithOutput(voltage));
  m_commands.inputSpeed.reset();
  m_commands.inputVoltage = voltage;
}

void Dynamometer::CoastInput() {
  m_input.SetControl(m_coastRequest);
  m_commands.inputSpeed.reset();
  m_commands.inputVoltage.reset();
}

void Dynamometer::SetLoadTorque(units::torque::foot_pound_t torque) {
  torque = units::math::min(units::math::abs(torque), bench::kMaxLoadTorque);
  units::ampere_t current = torque / bench::kOutputCoupling / kKt;
  // Brake: oppose the direction the output turns. Nothing near standstill,
  // where encoder noise would flip the sign every loop.
  constexpr auto kDeadband = 10_rpm;
  double direction = m_readings.outputSpeed > kDeadband    ? -1.0
                     : m_readings.outputSpeed < -kDeadband ? 1.0
                                                           : 0.0;
  m_load.SetControl(m_torqueRequest.WithOutput(direction * current));
  m_commands.loadTorqueCurrent = direction * current;
}

void Dynamometer::Stop() {
  m_input.SetControl(m_neutralRequest);
  m_load.SetControl(m_neutralRequest);
  m_commands = {};
}
