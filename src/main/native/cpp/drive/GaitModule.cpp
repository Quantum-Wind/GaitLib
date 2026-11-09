// Copyright (c) 2026 Quantum Wind
// SPDX-License-Identifier: BSD-3-Clause

#include "gaitlib/drive/GaitModule.h"

#include <limits>
#include <stdexcept>
#include <string>
#include <utility>

#include <units/math.h>
#include <wpi/sendable/SendableBuilder.h>

#include "gaitlib/drive/Kinematics.h"

namespace gaitlib {

GaitModule::GaitModule(const GaitModuleConfig& config,
                       std::unique_ptr<ModuleIO> io,
                       std::unique_ptr<Transmission> transmission,
                       std::unique_ptr<ShiftPolicy> policy)
    : m_config{config},
      m_io{std::move(io)},
      m_transmission{std::move(transmission)},
      m_policy{std::move(policy)} {}

void GaitModule::SetDriveVelocityController(
    std::unique_ptr<DriveVelocityController> controller) {
  if (controller &&
      controller->GetOutputType() == DriveOutput::kTorqueCurrent &&
      !m_io->SupportsDriveCurrent()) {
    throw std::invalid_argument{
        "drive controller outputs torque current, which this ModuleIO can't "
        "do"};
  }
  m_driveVelocityController = std::move(controller);
}

void GaitModule::Periodic() {
  m_io->UpdateInputs(m_inputs);
  m_estimatedRatio = EstimateRatio(m_inputs.driveMotorVelocity,
                                   m_inputs.wheelVelocity, m_config);
  m_transmission->Periodic({m_inputs.driveMotorVelocity, m_inputs.wheelVelocity,
                            m_inputs.driveCurrent, m_estimatedRatio,
                            m_config.loopPeriod});
  m_energy.Update(m_inputs.driveAppliedVoltage, m_inputs.driveCurrent,
                  m_config.loopPeriod);
}

frc::SwerveModuleState GaitModule::Prepare(frc::SwerveModuleState state) const {
  state.Optimize(m_inputs.steerAngle);
  state.CosineScale(m_inputs.steerAngle);

  auto speed =
      units::math::min(units::math::abs(state.speed), m_config.maxWheelSpeed);
  state.speed = state.speed < 0_fps ? -speed : speed;
  return state;
}

void GaitModule::SetDesiredState(frc::SwerveModuleState desiredState) {
  auto state = Prepare(desiredState);
  if (!m_policy) {
    Apply(state, GetRatioSetpoint());
    return;
  }
  double ratio = m_policy->Calculate(
      {state.speed, GetRatio(), m_batteryVoltage, m_config.loopPeriod,
       GetState().speed, m_inputs.driveMotorVelocity, m_objective});
  Apply(state, ratio);
}

void GaitModule::SetDesiredState(frc::SwerveModuleState desiredState,
                                 double ratio) {
  Apply(Prepare(desiredState), ratio);
}

void GaitModule::Apply(const frc::SwerveModuleState& state, double ratio) {
  m_transmission->RequestRatio(ratio);
  auto command = m_transmission->GetDriveCommand();
  if (command.mode == DriveMode::kNeutral) {
    m_io->SetDriveNeutral();
    if (m_driveVelocityController) {
      m_driveVelocityController->Reset();
    }
  } else if (command.mode == DriveMode::kRevMatch) {
    // No ratio is engaged while rev-matching: the motor spins only its rotor.
    SetDriveVelocity(
        m_inputs.wheelVelocity * m_config.fixedReduction * command.ratio,
        std::nullopt);
  } else {
    SetDriveVelocity(WheelToMotorSpeed(state.speed, command.ratio, m_config),
                     command.ratio);
  }
  m_io->SetSteerAngle(state.angle);
}

void GaitModule::SetDriveVelocity(units::revolutions_per_minute_t velocity,
                                  std::optional<double> ratio) {
  if (m_driveVelocityController) {
    auto effort = m_driveVelocityController->Calculate(
        velocity, m_inputs.driveMotorVelocity, ratio);
    if (const auto* current = std::get_if<units::ampere_t>(&effort)) {
      m_io->SetDriveCurrent(*current);
    } else {
      m_io->SetDriveVoltage(*std::get_if<units::volt_t>(&effort));
    }
  } else {
    m_io->SetDriveMotorVelocity(velocity);
  }
}

void GaitModule::Stop() {
  if (m_driveVelocityController) {
    m_driveVelocityController->Reset();
  }
  m_io->Stop();
  m_transmission->Stop();
}

frc::SwerveModuleState GaitModule::GetState() const {
  return {units::feet_per_second_t{m_inputs.wheelVelocity *
                                   m_config.wheelRadius / 1_rad},
          m_inputs.steerAngle};
}

frc::SwerveModulePosition GaitModule::GetPosition() const {
  return {units::foot_t{m_inputs.wheelPosition * m_config.wheelRadius / 1_rad},
          m_inputs.steerAngle};
}

void GaitModule::InitSendable(wpi::SendableBuilder& builder) {
  builder.SetSmartDashboardType("GaitModule");
  builder.AddDoubleProperty(
      "Speed (ft/s)",
      [this] { return units::feet_per_second_t{GetState().speed}.value(); },
      nullptr);
  builder.AddDoubleProperty(
      "Angle (deg)", [this] { return m_inputs.steerAngle.Degrees().value(); },
      nullptr);
  builder.AddDoubleProperty(
      "Distance (ft)",
      [this] { return units::foot_t{GetPosition().distance}.value(); },
      nullptr);
  builder.AddDoubleProperty("Ratio", [this] { return GetRatio(); }, nullptr);
  builder.AddDoubleProperty(
      "Ratio Setpoint", [this] { return GetRatioSetpoint(); }, nullptr);
  builder.AddDoubleProperty(
      "Estimated Ratio",
      [this] {
        return m_estimatedRatio.value_or(
            std::numeric_limits<double>::quiet_NaN());
      },
      nullptr);
  builder.AddStringProperty(
      "Shift State",
      [this] { return std::string{ToString(m_transmission->GetShiftState())}; },
      nullptr);
  builder.AddDoubleProperty(
      "Drive Motor Velocity (RPM)",
      [this] { return m_inputs.driveMotorVelocity.value(); }, nullptr);
  builder.AddDoubleProperty(
      "Drive Current (A)", [this] { return m_inputs.driveCurrent.value(); },
      nullptr);
  builder.AddDoubleProperty(
      "Drive Power (hp)", [this] { return m_energy.GetPower().value(); },
      nullptr);
  builder.AddDoubleProperty(
      "Drive Energy (ft-lb)", [this] { return m_energy.GetEnergy().value(); },
      nullptr);
}

}  // namespace gaitlib
