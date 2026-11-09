// Copyright (c) 2026 Quantum Wind
// SPDX-License-Identifier: BSD-3-Clause

#include "Robot.h"

#include <algorithm>
#include <cstdio>
#include <string>
#include <utility>
#include <vector>

#include <frc/DataLogManager.h>
#include <frc/DriverStation.h>
#include <frc/MathUtil.h>
#include <frc/RobotBase.h>
#include <frc/smartdashboard/SmartDashboard.h>
#include <units/acceleration.h>
#include <units/angular_velocity.h>
#include <units/length.h>
#include <units/math.h>

namespace {
constexpr auto kMaxSpeed = 16.4_fps;
constexpr auto kMaxTurnRate = 343.8_deg_per_s;
constexpr auto kBenchSpeed = 9.84_fps;
constexpr auto kBenchShiftPeriod = 2_s;
// Every drivetrain brakes into the line at the same rate, below what the
// weakest one can do (a CVT at its fastest ratio manages ~19 ft/s^2 at 80 A).
constexpr units::feet_per_second_squared_t kBrakingDeceleration{15};
// Speed per foot left in the last few inches, so the stop doesn't oscillate.
constexpr auto kFinalApproachGain = 4_fps / 1_ft;
// At rest on the line: this close, and this slow.
constexpr auto kLineTolerance = 0.25_ft;
constexpr auto kStoppedSpeed = 0.5_fps;
constexpr auto kLaneX = 3_ft;
constexpr auto kFirstLaneY = 1.4_ft;
constexpr auto kLaneSpacing = 2.2_ft;
}  // namespace

frc::Pose2d Robot::LaneStart(size_t index) {
  return {kLaneX, kFirstLaneY + kLaneSpacing * static_cast<double>(index),
          frc::Rotation2d{}};
}

std::string Robot::TopicPrefix(Mechanism mechanism, std::string_view policy) {
  return "/Gait/" + std::string{MechanismName(mechanism)} + "/" +
         std::string{policy};
}

Robot::Robot() {
  frc::DataLogManager::Start();
  frc::DriverStation::StartDataLog(frc::DataLogManager::GetLog());

  // Every combination races in simulation. A real robot has one drivetrain,
  // and a second set of hardware IO would claim the same CAN IDs.
  bool simulation = frc::RobotBase::IsSimulation();
  std::vector<Mechanism> mechanisms =
      simulation ? std::vector{Mechanism::kCVT, Mechanism::kTwoSpeed}
                 : std::vector{kHardwareMechanism};
  for (auto mechanism : mechanisms) {
    auto policies = ShiftPolicies(mechanism);
    size_t count = simulation ? policies.size() : 1;
    for (size_t i = 0; i < count; ++i) {
      auto& option = policies[i];
      Combo combo{mechanism, option, MakeDrive(mechanism, option.make()),
                  DriveTelemetry{TopicPrefix(mechanism, option.name)},
                  LaneStart(m_combos.size())};
      combo.drive->ResetPose(combo.start);
      frc::SmartDashboard::PutData("Drive (" +
                                       std::string{MechanismName(mechanism)} +
                                       ", " + option.name + ")",
                                   combo.drive.get());
      m_combos.push_back(std::move(combo));
    }
  }
  frc::SmartDashboard::PutData("Field", &m_field);

  for (size_t i = 0; i < kAutoTests.size(); ++i) {
    if (i == 0) {
      m_autoTestChooser.SetDefaultOption(kAutoTests[i].name, i);
    } else {
      m_autoTestChooser.AddOption(kAutoTests[i].name, i);
    }
  }
  frc::SmartDashboard::PutData("Auto Test", &m_autoTestChooser);
}

void Robot::RobotPeriodic() {
  for (auto& combo : m_combos) {
    combo.drive->Periodic();
    combo.telemetry.Publish(*combo.drive, combo.commanded);
    m_field
        .GetObject(std::string{MechanismName(combo.mechanism)} + " " +
                   combo.policy.name)
        ->SetPose(combo.drive->GetPose());
  }
  m_field.SetRobotPose(m_combos.front().drive->GetPose());
}

void Robot::DriveAll(const frc::ChassisSpeeds& speeds, bool fieldRelative) {
  for (auto& combo : m_combos) {
    combo.commanded = speeds;
    combo.drive->Drive(speeds, fieldRelative);
  }
}

void Robot::SetGaitModeAll(gaitlib::GaitMode mode) {
  for (auto& combo : m_combos) {
    combo.drive->SetGaitMode(mode);
  }
}

void Robot::DisabledInit() {
  for (auto& combo : m_combos) {
    combo.commanded = {};
    combo.drive->Stop();
  }
}

void Robot::AutonomousInit() {
  m_autoTest = kAutoTests.at(m_autoTestChooser.GetSelected());
  m_autoResultsPrinted = false;
  for (auto& combo : m_combos) {
    // A fresh policy each run, so runs repeat (the neural network learns).
    combo.drive->SetShiftPolicy(combo.policy.make());
    combo.drive->SetGaitMode(m_autoTest.mode);
    combo.drive->ResetPose(combo.start);
    combo.autoStartEnergy = combo.drive->GetEnergy();
    combo.autoTime = 0_s;
    combo.autoEnergy = 0_ftlbf;
    combo.autoFinished = false;
  }
  m_autoTimer.Restart();
}

void Robot::AutonomousPeriodic() {
  // Full throttle, then brake to rest on the line. Time and energy are taken
  // once each drivetrain is stopped there, so braking counts.
  for (auto& combo : m_combos) {
    units::foot_t distance = combo.drive->GetPose().X() - combo.start.X();
    units::foot_t remaining = m_autoTest.distance - distance;
    units::feet_per_second_t speed = combo.drive->GetChassisSpeeds().vx;
    if (!combo.autoFinished &&
        units::math::abs(remaining) <= kLineTolerance &&
        units::math::abs(speed) <= kStoppedSpeed) {
      combo.autoFinished = true;
      combo.autoTime = m_autoTimer.Get();
      combo.autoEnergy = combo.drive->GetEnergy() - combo.autoStartEnergy;
    }
    // The fastest speed that can still stop at the line, capped at full
    // throttle; signed, so an overshoot creeps back.
    units::feet_per_second_t brakingSpeed = units::math::sqrt(
        2.0 * kBrakingDeceleration * units::math::abs(remaining));
    units::feet_per_second_t approach =
        units::math::min(units::math::min(ModuleGeometry().maxWheelSpeed,
                                          brakingSpeed),
                         kFinalApproachGain * units::math::abs(remaining));
    combo.commanded = {remaining < 0_ft ? -approach : approach, 0_fps,
                       0_deg_per_s};
    combo.drive->Drive(combo.commanded, false);
    combo.telemetry.PublishAuto(
        distance, combo.autoFinished ? combo.autoTime : m_autoTimer.Get(),
        combo.autoFinished ? combo.autoEnergy
                           : combo.drive->GetEnergy() - combo.autoStartEnergy,
        combo.autoFinished);
  }

  bool allFinished = std::all_of(m_combos.begin(), m_combos.end(),
                                 [](const Combo& c) { return c.autoFinished; });
  if (allFinished && !m_autoResultsPrinted) {
    PrintAutoResults();
    m_autoResultsPrinted = true;
  }
}

void Robot::PrintAutoResults() const {
  // Fastest first for the speed test, most efficient first otherwise.
  std::vector<const Combo*> ranked;
  for (const auto& combo : m_combos) {
    ranked.push_back(&combo);
  }
  bool bySpeed = m_autoTest.mode == gaitlib::GaitMode::kSpeed;
  std::sort(ranked.begin(), ranked.end(), [&](const Combo* a, const Combo* b) {
    return bySpeed ? a->autoTime < b->autoTime : a->autoEnergy < b->autoEnergy;
  });
  std::printf("\n%s results\n%-30s %8s %14s\n", m_autoTest.name,
              "drivetrain", "time (s)", "energy (ft-lb)");
  for (const auto* combo : ranked) {
    std::string name = std::string{MechanismName(combo->mechanism)} + ", " +
                       combo->policy.name;
    std::printf("%-30s %8.2f %14.1f\n", name.c_str(), combo->autoTime.value(),
                combo->autoEnergy.value());
  }
  std::fflush(stdout);
}

void Robot::TeleopInit() { SetGaitModeAll(gaitlib::GaitMode::kAuto); }

void Robot::TeleopPeriodic() {
  if (m_controller.GetAButtonPressed()) {
    SetGaitModeAll(gaitlib::GaitMode::kSpeed);
  } else if (m_controller.GetBButtonPressed()) {
    SetGaitModeAll(gaitlib::GaitMode::kEfficiency);
  } else if (m_controller.GetXButtonPressed()) {
    SetGaitModeAll(gaitlib::GaitMode::kAuto);
  }

  // Joystick forward is -Y; field +X is away from the driver.
  auto vx = -frc::ApplyDeadband(m_controller.GetLeftY(), 0.1) * kMaxSpeed;
  auto vy = -frc::ApplyDeadband(m_controller.GetLeftX(), 0.1) * kMaxSpeed;
  auto omega =
      -frc::ApplyDeadband(m_controller.GetRightX(), 0.1) * kMaxTurnRate;
  DriveAll({vx, vy, omega}, true);
}

void Robot::TestInit() {
  SetGaitModeAll(gaitlib::GaitMode::kManual);
  m_benchShifts = 0;
  m_benchHighRatio = true;
  m_benchTimer.Restart();
}

void Robot::TestPeriodic() {
  if (m_benchTimer.AdvanceIfElapsed(kBenchShiftPeriod)) {
    m_benchHighRatio = !m_benchHighRatio;
    ++m_benchShifts;
  }
  for (auto& combo : m_combos) {
    const auto& transmission = combo.drive->GetModule(0).GetTransmission();
    combo.drive->SetManualRatio(m_benchHighRatio ? transmission.GetMaxRatio()
                                                 : transmission.GetMinRatio());
  }
  DriveAll({kBenchSpeed, 0_fps, 0_deg_per_s}, false);
  frc::SmartDashboard::PutNumber("Bench/Shifts Commanded", m_benchShifts);
}

#ifndef RUNNING_FRC_TESTS
int main() { return frc::StartRobot<Robot>(); }
#endif
