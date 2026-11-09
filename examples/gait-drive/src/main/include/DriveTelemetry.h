// Copyright (c) 2026 Quantum Wind
// SPDX-License-Identifier: BSD-3-Clause

#pragma once

#include <string_view>

#include <frc/geometry/Pose2d.h>
#include <frc/kinematics/ChassisSpeeds.h>
#include <frc/kinematics/SwerveModuleState.h>
#include <gaitlib/drive/GaitDrive.h>
#include <networktables/BooleanTopic.h>
#include <networktables/DoubleTopic.h>
#include <networktables/NetworkTable.h>
#include <networktables/StringTopic.h>
#include <networktables/StructArrayTopic.h>
#include <networktables/StructTopic.h>
#include <units/energy.h>
#include <units/length.h>
#include <units/time.h>
#include <units/velocity.h>

/**
 * Publishes one GaitDrive's state to NetworkTables under a prefix (for
 * example "/Gait/CVT/MPC"), laid out for AdvantageScope.
 */
class DriveTelemetry {
 public:
  explicit DriveTelemetry(std::string_view prefix);

  /** Publishes `drive`'s current state, and what it was commanded. */
  void Publish(gaitlib::GaitDrive& drive, const frc::ChassisSpeeds& commanded);

  /**
   * Publishes an autonomous test so far: distance covered, and the time and
   * energy it took (final once `finished`).
   */
  void PublishAuto(units::foot_t distance, units::second_t time,
                   units::energy::foot_pound_t energy, bool finished);

 private:
  nt::StructPublisher<frc::Pose2d> m_pose;
  nt::StructArrayPublisher<frc::SwerveModuleState> m_measuredStates;
  nt::StructArrayPublisher<frc::SwerveModuleState> m_desiredStates;
  nt::DoublePublisher m_speed;
  nt::DoublePublisher m_commandedSpeed;
  nt::DoublePublisher m_ratio;
  nt::DoublePublisher m_ratioSetpoint;
  nt::DoublePublisher m_current;
  nt::DoublePublisher m_motorSpeed;
  nt::DoublePublisher m_energy;
  nt::StringPublisher m_mode;
  nt::StringPublisher m_shiftState;
  nt::DoublePublisher m_autoDistance;
  nt::DoublePublisher m_autoTime;
  nt::DoublePublisher m_autoEnergy;
  nt::BooleanPublisher m_autoFinished;
};
