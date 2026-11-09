// Copyright (c) 2026 Quantum Wind
// SPDX-License-Identifier: BSD-3-Clause

#include "gaitlib/phoenix6/ModuleIOTalonFX.h"

#include <ctre/phoenix6/StatusSignal.hpp>

namespace gaitlib::phoenix6 {

namespace ctre6 = ctre::phoenix6;

namespace {
ctre6::signals::InvertedValue Inversion(bool inverted) {
  return inverted ? ctre6::signals::InvertedValue::Clockwise_Positive
                  : ctre6::signals::InvertedValue::CounterClockwise_Positive;
}
}  // namespace

ModuleIOTalonFX::ModuleIOTalonFX(const ModuleIOTalonFXConfig& config)
    : m_config{config},
      m_drive{config.driveMotorId, config.canBus},
      m_steer{config.steerMotorId, config.canBus},
      m_steerEncoder{config.steerEncoderId, config.canBus},
      m_wheelEncoder{config.wheelEncoderId, config.canBus},
      m_driveVelocity{m_drive.GetVelocity(false)},
      m_driveVoltage{m_drive.GetMotorVoltage(false)},
      m_driveCurrent{m_drive.GetStatorCurrent(false)},
      m_wheelPosition{m_wheelEncoder.GetPosition(false)},
      m_wheelVelocity{m_wheelEncoder.GetVelocity(false)},
      m_steerPosition{m_steerEncoder.GetAbsolutePosition(false)},
      m_steerVelocity{m_steerEncoder.GetVelocity(false)} {
  ctre6::configs::TalonFXConfiguration drive;
  drive.MotorOutput.Inverted = Inversion(config.driveInverted);
  drive.MotorOutput.NeutralMode = ctre6::signals::NeutralModeValue::Brake;
  drive.CurrentLimits.StatorCurrentLimit = config.driveStatorCurrentLimit;
  drive.CurrentLimits.StatorCurrentLimitEnable = true;
  drive.TorqueCurrent.PeakForwardTorqueCurrent = config.driveStatorCurrentLimit;
  drive.TorqueCurrent.PeakReverseTorqueCurrent =
      -config.driveStatorCurrentLimit;
  drive.Slot0.kP = config.driveKP;
  drive.Slot0.kS = config.driveKS;
  drive.Slot0.kV = config.driveKV;
  m_drive.GetConfigurator().Apply(drive);

  ctre6::configs::CANcoderConfiguration steerEncoder;
  steerEncoder.MagnetSensor.MagnetOffset = -config.steerEncoderOffset;
  m_steerEncoder.GetConfigurator().Apply(steerEncoder);

  ctre6::configs::TalonFXConfiguration steer;
  steer.MotorOutput.Inverted = Inversion(config.steerInverted);
  steer.MotorOutput.NeutralMode = ctre6::signals::NeutralModeValue::Brake;
  steer.CurrentLimits.StatorCurrentLimit = config.steerStatorCurrentLimit;
  steer.CurrentLimits.StatorCurrentLimitEnable = true;
  steer.Feedback.FeedbackRemoteSensorID = config.steerEncoderId;
  steer.Feedback.FeedbackSensorSource =
      ctre6::signals::FeedbackSensorSourceValue::RemoteCANcoder;
  steer.Feedback.RotorToSensorRatio = config.steerReduction;
  steer.ClosedLoopGeneral.ContinuousWrap = true;
  steer.Slot0.kP = config.steerKP;
  steer.Slot0.kD = config.steerKD;
  m_steer.GetConfigurator().Apply(steer);

  m_velocityRequest.EnableFOC = config.useFOC;
  m_voltageRequest.EnableFOC = config.useFOC;
  m_positionRequest.EnableFOC = config.useFOC;
}

void ModuleIOTalonFX::UpdateInputs(ModuleIOInputs& inputs) {
  auto driveStatus = ctre6::BaseStatusSignal::RefreshAll(
      m_driveVelocity, m_driveVoltage, m_driveCurrent, m_wheelPosition,
      m_wheelVelocity);
  auto steerStatus =
      ctre6::BaseStatusSignal::RefreshAll(m_steerPosition, m_steerVelocity);

  inputs.driveConnected = driveStatus.IsOK();
  inputs.steerConnected = steerStatus.IsOK();

  inputs.wheelPosition =
      m_wheelPosition.GetValue() * m_config.wheelEncoderToWheel;
  inputs.wheelVelocity =
      m_wheelVelocity.GetValue() * m_config.wheelEncoderToWheel;
  inputs.driveMotorVelocity = m_driveVelocity.GetValue();
  inputs.driveAppliedVoltage = m_driveVoltage.GetValue();
  inputs.driveCurrent = m_driveCurrent.GetValue();

  inputs.steerAngle = frc::Rotation2d{m_steerPosition.GetValue()};
  inputs.steerVelocity = m_steerVelocity.GetValue();
}

void ModuleIOTalonFX::SetDriveMotorVelocity(
    units::revolutions_per_minute_t velocity) {
  if (m_config.driveVelocityOutput == DriveOutput::kTorqueCurrent) {
    m_drive.SetControl(m_velocityCurrentRequest.WithVelocity(velocity));
  } else {
    m_drive.SetControl(m_velocityRequest.WithVelocity(velocity));
  }
}

void ModuleIOTalonFX::SetDriveVoltage(units::volt_t voltage) {
  m_drive.SetControl(m_voltageRequest.WithOutput(voltage));
}

void ModuleIOTalonFX::SetDriveCurrent(units::ampere_t current) {
  m_drive.SetControl(m_currentRequest.WithOutput(current));
}

void ModuleIOTalonFX::SetDriveNeutral() { m_drive.SetControl(m_coastRequest); }

void ModuleIOTalonFX::SetSteerAngle(const frc::Rotation2d& angle) {
  m_steer.SetControl(m_positionRequest.WithPosition(angle.Radians()));
}

void ModuleIOTalonFX::Stop() {
  m_drive.SetControl(m_neutralRequest);
  m_steer.SetControl(m_neutralRequest);
}

}  // namespace gaitlib::phoenix6
