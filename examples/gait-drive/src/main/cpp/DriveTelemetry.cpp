// Copyright (c) 2026 Quantum Wind
// SPDX-License-Identifier: BSD-3-Clause

#include "DriveTelemetry.h"

#include <vector>

#include <networktables/NetworkTableInstance.h>
#include <units/angular_velocity.h>
#include <units/current.h>
#include <units/math.h>

DriveTelemetry::DriveTelemetry(std::string_view prefix) {
  auto table = nt::NetworkTableInstance::GetDefault().GetTable(prefix);
  m_pose = table->GetStructTopic<frc::Pose2d>("Pose").Publish();
  m_measuredStates =
      table->GetStructArrayTopic<frc::SwerveModuleState>("MeasuredStates")
          .Publish();
  m_desiredStates =
      table->GetStructArrayTopic<frc::SwerveModuleState>("DesiredStates")
          .Publish();
  m_speed = table->GetDoubleTopic("Speed (ft-s)").Publish();
  m_commandedSpeed = table->GetDoubleTopic("Commanded Speed (ft-s)").Publish();
  m_ratio = table->GetDoubleTopic("Ratio").Publish();
  m_ratioSetpoint = table->GetDoubleTopic("Ratio Setpoint").Publish();
  m_current = table->GetDoubleTopic("Current (A)").Publish();
  m_motorSpeed = table->GetDoubleTopic("Motor Speed (RPM)").Publish();
  m_energy = table->GetDoubleTopic("Energy (ft-lb)").Publish();
  m_mode = table->GetStringTopic("Mode").Publish();
  m_shiftState = table->GetStringTopic("Shift State").Publish();
  m_autoDistance = table->GetDoubleTopic("Auto/Distance (ft)").Publish();
  m_autoTime = table->GetDoubleTopic("Auto/Time (s)").Publish();
  m_autoEnergy = table->GetDoubleTopic("Auto/Energy (ft-lb)").Publish();
  m_autoFinished = table->GetBooleanTopic("Auto/Finished").Publish();
}

void DriveTelemetry::Publish(gaitlib::GaitDrive& drive,
                             const frc::ChassisSpeeds& commanded) {
  std::vector<frc::SwerveModuleState> states;
  units::ampere_t totalCurrent = 0_A;
  for (size_t i = 0; i < 4; ++i) {
    const auto& module = drive.GetModule(i);
    states.push_back(module.GetState());
    totalCurrent += module.GetInputs().driveCurrent;
  }
  const auto& desired = drive.GetDesiredModuleStates();
  auto measured = drive.GetChassisSpeeds();
  units::feet_per_second_t speed =
      units::math::hypot(measured.vx, measured.vy);
  units::feet_per_second_t commandedSpeed =
      units::math::hypot(commanded.vx, commanded.vy);
  // Every module runs the same ratio; the first one stands for all four.
  const auto& lead = drive.GetModule(0);

  m_pose.Set(drive.GetPose());
  m_measuredStates.Set(states);
  m_desiredStates.Set({desired.begin(), desired.end()});
  m_speed.Set(speed.value());
  m_commandedSpeed.Set(commandedSpeed.value());
  m_ratio.Set(lead.GetRatio());
  m_ratioSetpoint.Set(lead.GetRatioSetpoint());
  m_current.Set((totalCurrent / 4).value());
  m_motorSpeed.Set(
      units::revolutions_per_minute_t{lead.GetInputs().driveMotorVelocity}
          .value());
  m_energy.Set(drive.GetEnergy().value());
  m_mode.Set(gaitlib::ToString(drive.GetActiveMode()));
  m_shiftState.Set(gaitlib::ToString(lead.GetTransmission().GetShiftState()));
}

void DriveTelemetry::PublishAuto(units::foot_t distance, units::second_t time,
                                 units::energy::foot_pound_t energy,
                                 bool finished) {
  m_autoDistance.Set(distance.value());
  m_autoTime.Set(time.value());
  m_autoEnergy.Set(energy.value());
  m_autoFinished.Set(finished);
}
