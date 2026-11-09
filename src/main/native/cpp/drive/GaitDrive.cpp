// Copyright (c) 2026 Quantum Wind
// SPDX-License-Identifier: BSD-3-Clause

#include "gaitlib/drive/GaitDrive.h"

#include <stdexcept>
#include <string>
#include <utility>

#include <frc/RobotController.h>
#include <units/math.h>
#include <wpi/sendable/SendableBuilder.h>

namespace gaitlib {

namespace {
std::array<std::unique_ptr<GaitModule>, 4> ValidateModules(
    std::array<std::unique_ptr<GaitModule>, 4> modules) {
  for (const auto& module : modules) {
    if (!module) {
      throw std::invalid_argument{"GaitDrive needs four modules"};
    }
  }
  return modules;
}

std::unique_ptr<ShiftPolicy> ValidatePolicy(
    std::unique_ptr<ShiftPolicy> policy) {
  if (!policy) {
    throw std::invalid_argument{"GaitDrive needs a shift policy"};
  }
  return policy;
}
}  // namespace

std::string_view ToString(GaitMode mode) {
  switch (mode) {
    case GaitMode::kAuto:
      return "Auto";
    case GaitMode::kSpeed:
      return "Speed";
    case GaitMode::kEfficiency:
      return "Efficiency";
    case GaitMode::kManual:
      return "Manual";
  }
  return "Unknown";
}

GaitDrive::GaitDrive(const GaitDriveConfig& config,
                     std::array<std::unique_ptr<GaitModule>, 4> modules,
                     std::unique_ptr<GyroIO> gyro,
                     std::unique_ptr<ShiftPolicy> policy)
    : m_config{config},
      m_modules{ValidateModules(std::move(modules))},
      m_gyro{std::move(gyro)},
      m_policy{ValidatePolicy(std::move(policy))},
      m_lastPositions{GetModulePositions()},
      m_kinematics{config.moduleLocations[0], config.moduleLocations[1],
                   config.moduleLocations[2], config.moduleLocations[3]},
      m_poseEstimator{m_kinematics, frc::Rotation2d{}, m_lastPositions,
                      frc::Pose2d{}} {}

void GaitDrive::Periodic() {
  for (auto& module : m_modules) {
    module->Periodic();
  }
  if (m_gyro) {
    m_gyro->UpdateInputs(m_gyroInputs);
  }

  auto positions = GetModulePositions();
  if (m_gyroInputs.connected) {
    // Track the gyro so a dropout continues from the right heading.
    m_kinematicHeading = m_gyroInputs.yaw;
  } else {
    auto twist = m_kinematics.ToTwist2d(m_lastPositions, positions);
    m_kinematicHeading = m_kinematicHeading + frc::Rotation2d{twist.dtheta};
  }
  m_lastPositions = positions;

  m_batteryVoltage = frc::RobotController::GetBatteryVoltage();
  m_poseEstimator.Update(GetHeading(), positions);
}

void GaitDrive::Drive(const frc::ChassisSpeeds& speeds, bool fieldRelative) {
  auto robotRelative = fieldRelative
                           ? frc::ChassisSpeeds::FromFieldRelativeSpeeds(
                                 speeds, GetPose().Rotation())
                           : speeds;
  auto discrete =
      frc::ChassisSpeeds::Discretize(robotRelative, m_config.loopPeriod);
  SetModuleStates(m_kinematics.ToSwerveModuleStates(discrete));
}

void GaitDrive::SetModuleStates(wpi::array<frc::SwerveModuleState, 4> states) {
  frc::SwerveDriveKinematics<4>::DesaturateWheelSpeeds(&states,
                                                       m_config.maxModuleSpeed);
  // The fastest module sets the ratio; measurements come from that module.
  size_t fastest = 0;
  for (size_t i = 1; i < states.size(); ++i) {
    if (units::math::abs(states[i].speed) >
        units::math::abs(states[fastest].speed)) {
      fastest = i;
    }
  }
  const auto& module = *m_modules[fastest];
  double ratio = m_manualRatio;
  if (auto objective = GetActiveObjective()) {
    ratio = m_policy->Calculate(
        {units::math::abs(states[fastest].speed), module.GetRatio(),
         m_batteryVoltage, m_config.loopPeriod,
         units::math::abs(module.GetState().speed),
         units::math::abs(module.GetInputs().driveMotorVelocity), *objective});
  }
  for (size_t i = 0; i < m_modules.size(); ++i) {
    m_modules[i]->SetDesiredState(states[i], ratio);
  }
  m_desiredStates = states;
}

void GaitDrive::SetShiftPolicy(std::unique_ptr<ShiftPolicy> policy) {
  m_policy = ValidatePolicy(std::move(policy));
}

void GaitDrive::Stop() {
  for (auto& module : m_modules) {
    module->Stop();
  }
}

GaitMode GaitDrive::GetActiveMode() const {
  if (m_mode != GaitMode::kAuto) {
    return m_mode;
  }
  return m_batteryVoltage < m_config.autoEfficiencyVoltage
             ? GaitMode::kEfficiency
             : GaitMode::kSpeed;
}

std::optional<ShiftObjective> GaitDrive::GetActiveObjective() const {
  switch (GetActiveMode()) {
    case GaitMode::kEfficiency:
      return m_config.efficiencyObjective;
    case GaitMode::kManual:
      return std::nullopt;
    default:
      return m_config.speedObjective;
  }
}

frc::Pose2d GaitDrive::GetPose() const {
  return m_poseEstimator.GetEstimatedPosition();
}

void GaitDrive::ResetPose(const frc::Pose2d& pose) {
  m_poseEstimator.ResetPosition(GetHeading(), GetModulePositions(), pose);
}

void GaitDrive::AddVisionMeasurement(const frc::Pose2d& pose,
                                     units::second_t timestamp) {
  m_poseEstimator.AddVisionMeasurement(pose, timestamp);
}

frc::Rotation2d GaitDrive::GetHeading() const {
  return m_gyroInputs.connected ? m_gyroInputs.yaw : m_kinematicHeading;
}

frc::ChassisSpeeds GaitDrive::GetChassisSpeeds() const {
  return m_kinematics.ToChassisSpeeds(GetModuleStates());
}

units::energy::foot_pound_t GaitDrive::GetEnergy() const {
  units::energy::foot_pound_t total = 0_ftlbf;
  for (const auto& module : m_modules) {
    total += module->GetEnergyMeter().GetEnergy();
  }
  return total;
}

wpi::array<frc::SwerveModulePosition, 4> GaitDrive::GetModulePositions() const {
  return {m_modules[0]->GetPosition(), m_modules[1]->GetPosition(),
          m_modules[2]->GetPosition(), m_modules[3]->GetPosition()};
}

wpi::array<frc::SwerveModuleState, 4> GaitDrive::GetModuleStates() const {
  return {m_modules[0]->GetState(), m_modules[1]->GetState(),
          m_modules[2]->GetState(), m_modules[3]->GetState()};
}

void GaitDrive::InitSendable(wpi::SendableBuilder& builder) {
  builder.SetSmartDashboardType("GaitDrive");
  builder.AddStringProperty(
      "Gait Mode", [this] { return std::string{ToString(m_mode)}; }, nullptr);
  builder.AddStringProperty(
      "Active Mode", [this] { return std::string{ToString(GetActiveMode())}; },
      nullptr);
  builder.AddDoubleProperty(
      "Ratio", [this] { return m_modules[0]->GetRatio(); }, nullptr);
  builder.AddDoubleProperty(
      "Pose X (ft)", [this] { return units::foot_t{GetPose().X()}.value(); },
      nullptr);
  builder.AddDoubleProperty(
      "Pose Y (ft)", [this] { return units::foot_t{GetPose().Y()}.value(); },
      nullptr);
  builder.AddDoubleProperty(
      "Heading (deg)", [this] { return GetHeading().Degrees().value(); },
      nullptr);
  builder.AddDoubleProperty(
      "Battery (V)", [this] { return m_batteryVoltage.value(); }, nullptr);
  builder.AddDoubleProperty(
      "Drive Energy (ft-lb)", [this] { return GetEnergy().value(); }, nullptr);
}

}  // namespace gaitlib
