// Copyright (c) 2026 Quantum Wind
// SPDX-License-Identifier: BSD-3-Clause

#include <array>
#include <memory>
#include <stdexcept>
#include <string>

#include <frc/Timer.h>
#include <frc/simulation/RoboRioSim.h>
#include <frc/smartdashboard/SendableBuilderImpl.h>
#include <gtest/gtest.h>
#include <networktables/NetworkTableInstance.h>
#include <wpi/sendable/SendableRegistry.h>
#include <units/math.h>

#include "TestModules.h"
#include "gaitlib/control/shifting/ManualPolicy.h"
#include "gaitlib/control/shifting/PowerBandPolicy.h"
#include "gaitlib/drive/GaitDrive.h"

using namespace gaitlib;
using namespace gaitlib::test;

namespace {

struct FakeGyro : GyroIO {
  void UpdateInputs(GyroIOInputs& inputs) override { inputs = *next; }
  std::shared_ptr<GyroIOInputs> next = std::make_shared<GyroIOInputs>();
};

struct DriveRig {
  std::unique_ptr<GaitDrive> drive;
  std::array<CVTTransmission*, 4> transmissions{};
  RecordingPolicy* policy = nullptr;
};

std::array<std::unique_ptr<GaitModule>, 4> MakeModules(
    std::array<CVTTransmission*, 4>& transmissions) {
  std::array<std::unique_ptr<GaitModule>, 4> modules;
  for (size_t i = 0; i < modules.size(); ++i) {
    auto rig = MakeCVTRig();
    transmissions[i] = rig.transmission;
    modules[i] = std::move(rig.module);
  }
  return modules;
}

DriveRig MakeDrive(std::unique_ptr<GyroIO> gyro = nullptr,
                   bool recording = false) {
  DriveRig rig;
  std::unique_ptr<ShiftPolicy> policy;
  if (recording) {
    auto recorder = std::make_unique<RecordingPolicy>(1.3);
    rig.policy = recorder.get();
    policy = std::move(recorder);
  } else {
    policy = std::make_unique<PowerBandPolicy>(GaitModuleConfig{},
                                               28647.9_deg_per_s);
  }
  rig.drive = std::make_unique<GaitDrive>(GaitDriveConfig{},
                                          MakeModules(rig.transmissions),
                                          std::move(gyro), std::move(policy));
  return rig;
}

void RunDrive(GaitDrive& drive, const frc::ChassisSpeeds& speeds,
              bool fieldRelative, int loops) {
  for (int i = 0; i < loops; ++i) {
    drive.Periodic();
    drive.Drive(speeds, fieldRelative);
  }
  drive.Periodic();
}

}  // namespace

TEST(GaitDriveTest, RejectsMissingParts) {
  std::array<CVTTransmission*, 4> transmissions{};
  auto modules = MakeModules(transmissions);
  modules[2].reset();
  EXPECT_THROW(
      (GaitDrive{
          {}, std::move(modules), nullptr, std::make_unique<ManualPolicy>()}),
      std::invalid_argument);
  EXPECT_THROW((GaitDrive{{}, MakeModules(transmissions), nullptr, nullptr}),
               std::invalid_argument);
}

TEST(GaitDriveTest, DrivesRobotRelative) {
  auto rig = MakeDrive();
  RunDrive(*rig.drive, {6.56_fps, 0_fps, 0_deg_per_s}, false, 150);

  auto speeds = rig.drive->GetChassisSpeeds();
  EXPECT_NEAR(units::feet_per_second_t{speeds.vx}.value(), 6.56, 0.16);
  EXPECT_NEAR(units::feet_per_second_t{speeds.vy}.value(), 0, 0.16);
  EXPECT_GT(units::foot_t{rig.drive->GetPose().X()}.value(), 9.84);
  EXPECT_NEAR(units::foot_t{rig.drive->GetPose().Y()}.value(), 0, 0.16);
}

TEST(GaitDriveTest, FieldRelativeUsesGyroHeading) {
  auto gyro = std::make_unique<FakeGyro>();
  auto inputs = gyro->next;
  inputs->connected = true;
  inputs->yaw = frc::Rotation2d{90_deg};
  auto rig = MakeDrive(std::move(gyro));

  RunDrive(*rig.drive, {3.28_fps, 0_fps, 0_deg_per_s}, true, 100);

  EXPECT_TRUE(rig.drive->GetGyroInputs().connected);
  EXPECT_NEAR(rig.drive->GetHeading().Degrees().value(), 90.0, 1e-9);
  EXPECT_GT(units::foot_t{rig.drive->GetPose().X()}.value(), 3.28);
  EXPECT_NEAR(units::foot_t{rig.drive->GetPose().Y()}.value(), 0, 0.33);
  // Robot-relative, that's driving to the robot's right.
  EXPECT_NEAR(
      units::feet_per_second_t{rig.drive->GetChassisSpeeds().vy}.value(), -3.28,
      0.16);
}

TEST(GaitDriveTest, IntegratesHeadingWithoutGyro) {
  auto rig = MakeDrive();
  RunDrive(*rig.drive, {0_fps, 0_fps, 57.3_deg_per_s}, false, 100);

  EXPECT_FALSE(rig.drive->GetGyroInputs().connected);
  EXPECT_NEAR(rig.drive->GetHeading().Radians().value(), 2.0, 0.2);
}

TEST(GaitDriveTest, GyroDropoutContinuesFromLastHeading) {
  auto gyro = std::make_unique<FakeGyro>();
  auto inputs = gyro->next;
  inputs->connected = true;
  inputs->yaw = frc::Rotation2d{30_deg};
  auto rig = MakeDrive(std::move(gyro));
  rig.drive->Periodic();

  inputs->connected = false;
  inputs->yaw = frc::Rotation2d{};
  rig.drive->Periodic();
  EXPECT_NEAR(rig.drive->GetHeading().Degrees().value(), 30.0, 1e-6);
}

TEST(GaitDriveTest, AllModulesShareOneRatio) {
  auto rig = MakeDrive();
  // Translating while spinning gives every module a different speed.
  RunDrive(*rig.drive, {3.28_fps, 0_fps, 171.9_deg_per_s}, false, 20);

  double setpoint = rig.transmissions[0]->GetRatioSetpoint();
  for (auto* transmission : rig.transmissions) {
    EXPECT_DOUBLE_EQ(transmission->GetRatioSetpoint(), setpoint);
  }
}

TEST(GaitDriveTest, PolicySeesTheFastestModule) {
  auto rig = MakeDrive(nullptr, true);
  RunDrive(*rig.drive, {3.28_fps, 0_fps, 171.9_deg_per_s}, false, 30);

  units::feet_per_second_t fastest = 0_fps;
  for (size_t i = 0; i < 4; ++i) {
    fastest = units::math::max(
        fastest, units::math::abs(rig.drive->GetModule(i).GetState().speed));
  }
  EXPECT_GT(rig.policy->last.measuredWheelSpeed.value(), 0.5);
  EXPECT_LE(rig.policy->last.measuredWheelSpeed, fastest + 0.66_fps);
  EXPECT_GT(rig.policy->last.motorVelocity.value(), 0.0);
}

TEST(GaitDriveTest, ReportsDesiredModuleStates) {
  auto rig = MakeDrive();
  for (const auto& state : rig.drive->GetDesiredModuleStates()) {
    EXPECT_EQ(state.speed, 0_fps);
  }

  // Unsaturated: what the kinematics asked for.
  frc::ChassisSpeeds slow{3.28_fps, 1_fps, 0_deg_per_s};
  rig.drive->Drive(slow, false);
  auto expected = rig.drive->GetKinematics().ToSwerveModuleStates(
      frc::ChassisSpeeds::Discretize(slow, 20_ms));
  for (size_t i = 0; i < 4; ++i) {
    EXPECT_NEAR(rig.drive->GetDesiredModuleStates()[i].speed.value(),
                expected[i].speed.value(), 1e-9);
    EXPECT_NEAR(rig.drive->GetDesiredModuleStates()[i].angle.Degrees().value(),
                expected[i].angle.Degrees().value(), 1e-9);
  }

  // Saturated: scaled down to the module speed limit.
  rig.drive->Drive({50_fps, 0_fps, 0_deg_per_s}, false);
  for (const auto& state : rig.drive->GetDesiredModuleStates()) {
    EXPECT_NEAR(units::feet_per_second_t{state.speed}.value(),
                GaitDriveConfig{}.maxModuleSpeed.value(), 1e-9);
  }
}

TEST(GaitDriveTest, SetShiftPolicyReplacesThePolicy) {
  auto rig = MakeDrive();
  auto replacement = std::make_unique<RecordingPolicy>(1.3);
  auto* recorder = replacement.get();
  rig.drive->SetShiftPolicy(std::move(replacement));
  EXPECT_EQ(&rig.drive->GetShiftPolicy(), recorder);

  rig.drive->SetGaitMode(GaitMode::kSpeed);
  RunDrive(*rig.drive, {3.28_fps, 0_fps, 0_deg_per_s}, false, 5);
  EXPECT_GT(recorder->calls, 0);
  for (auto* transmission : rig.transmissions) {
    EXPECT_DOUBLE_EQ(transmission->GetRatioSetpoint(), 1.3);
  }

  // A null policy is rejected and the current one stays.
  EXPECT_THROW(rig.drive->SetShiftPolicy(nullptr), std::invalid_argument);
  EXPECT_EQ(&rig.drive->GetShiftPolicy(), recorder);
}

TEST(GaitDriveTest, AutoModeSwitchesToEfficiencyOnLowBattery) {
  auto rig = MakeDrive(nullptr, true);
  EXPECT_EQ(rig.drive->GetGaitMode(), GaitMode::kAuto);

  GaitDriveConfig defaults;
  RunDrive(*rig.drive, {6.56_fps, 0_fps, 0_deg_per_s}, false, 1);
  EXPECT_EQ(rig.drive->GetActiveMode(), GaitMode::kSpeed);
  EXPECT_EQ(rig.policy->calls, 1);
  EXPECT_DOUBLE_EQ(rig.policy->last.objective.energyWeight,
                   defaults.speedObjective.energyWeight);
  EXPECT_DOUBLE_EQ(rig.transmissions[0]->GetRatioSetpoint(), 1.3);
  EXPECT_NEAR(rig.policy->last.wheelSpeed.value(), 6.56, 1e-9);

  frc::sim::RoboRioSim::SetVInVoltage(10_V);
  rig.drive->Periodic();
  EXPECT_DOUBLE_EQ(rig.drive->GetBatteryVoltage().value(), 10.0);
  EXPECT_EQ(rig.drive->GetActiveMode(), GaitMode::kEfficiency);
  rig.drive->Drive({6.56_fps, 0_fps, 0_deg_per_s}, false);
  EXPECT_EQ(rig.policy->calls, 2);
  EXPECT_DOUBLE_EQ(rig.policy->last.objective.energyWeight,
                   defaults.efficiencyObjective.energyWeight);
  EXPECT_DOUBLE_EQ(rig.policy->last.batteryVoltage.value(), 10.0);
  frc::sim::RoboRioSim::ResetData();
}

TEST(GaitDriveTest, ExplicitModes) {
  auto rig = MakeDrive(nullptr, true);
  auto& drive = *rig.drive;
  drive.Periodic();

  EXPECT_EQ(&drive.GetShiftPolicy(), rig.policy);

  drive.SetGaitMode(GaitMode::kEfficiency);
  drive.Drive({3.28_fps, 0_fps, 0_deg_per_s}, false);
  EXPECT_EQ(rig.policy->calls, 1);
  EXPECT_DOUBLE_EQ(rig.policy->last.objective.energyWeight,
                   ShiftObjective::Efficiency().energyWeight);
  EXPECT_DOUBLE_EQ(drive.GetActiveObjective()->energyWeight,
                   ShiftObjective::Efficiency().energyWeight);

  drive.SetGaitMode(GaitMode::kSpeed);
  drive.Drive({3.28_fps, 0_fps, 0_deg_per_s}, false);
  EXPECT_EQ(rig.policy->calls, 2);
  EXPECT_DOUBLE_EQ(rig.policy->last.objective.energyWeight,
                   ShiftObjective::Speed().energyWeight);

  // Manual mode doesn't consult the policy.
  drive.SetGaitMode(GaitMode::kManual);
  drive.SetManualRatio(0.7);
  drive.Drive({3.28_fps, 0_fps, 0_deg_per_s}, false);
  EXPECT_EQ(rig.policy->calls, 2);
  EXPECT_EQ(drive.GetGaitMode(), GaitMode::kManual);
  EXPECT_EQ(drive.GetActiveMode(), GaitMode::kManual);
  EXPECT_FALSE(drive.GetActiveObjective().has_value());
  EXPECT_DOUBLE_EQ(rig.transmissions[3]->GetRatioSetpoint(), 0.7);
}

TEST(GaitDriveTest, ModeNames) {
  EXPECT_EQ(ToString(GaitMode::kAuto), "Auto");
  EXPECT_EQ(ToString(GaitMode::kSpeed), "Speed");
  EXPECT_EQ(ToString(GaitMode::kEfficiency), "Efficiency");
  EXPECT_EQ(ToString(GaitMode::kManual), "Manual");
  EXPECT_EQ(ToString(static_cast<GaitMode>(99)), "Unknown");
}

TEST(GaitDriveTest, ResetPoseAndVision) {
  auto rig = MakeDrive();
  rig.drive->Periodic();
  rig.drive->ResetPose(frc::Pose2d{3.28_ft, 6.56_ft, frc::Rotation2d{}});
  EXPECT_NEAR(units::foot_t{rig.drive->GetPose().X()}.value(), 3.28, 1e-9);
  EXPECT_NEAR(units::foot_t{rig.drive->GetPose().Y()}.value(), 6.56, 1e-9);

  rig.drive->Periodic();
  rig.drive->AddVisionMeasurement(
      frc::Pose2d{9.84_ft, 6.56_ft, frc::Rotation2d{}},
      frc::Timer::GetFPGATimestamp());
  // Default std devs trust odometry 9x more than one vision sample.
  EXPECT_NEAR(units::foot_t{rig.drive->GetPose().X()}.value(), 3.94, 0.16);
}

TEST(GaitDriveTest, EnergyAndStop) {
  auto rig = MakeDrive();
  RunDrive(*rig.drive, {9.84_fps, 0_fps, 0_deg_per_s}, false, 50);

  units::energy::foot_pound_t sum = 0_ftlbf;
  for (size_t i = 0; i < 4; ++i) {
    sum += rig.drive->GetModule(i).GetEnergyMeter().GetEnergy();
  }
  EXPECT_GT(sum.value(), 0.0);
  EXPECT_DOUBLE_EQ(rig.drive->GetEnergy().value(), sum.value());

  rig.drive->Stop();
  rig.drive->Periodic();
  for (size_t i = 0; i < 4; ++i) {
    EXPECT_DOUBLE_EQ(
        rig.drive->GetModule(i).GetInputs().driveAppliedVoltage.value(), 0.0);
  }
  auto states = rig.drive->GetKinematics().ToSwerveModuleStates(
      frc::ChassisSpeeds{3.28_fps, 0_fps, 0_deg_per_s});
  EXPECT_NEAR(units::feet_per_second_t{states[0].speed}.value(), 3.28, 1e-9);
}

TEST(GaitDriveTest, SendablePublishesTelemetry) {
  auto rig = MakeDrive();
  RunDrive(*rig.drive, {6.56_fps, 3.28_fps, 28.6_deg_per_s}, false, 50);

  auto inst = nt::NetworkTableInstance::Create();
  auto table = inst.GetTable("drive");
  frc::SendableBuilderImpl builder;
  builder.SetTable(table);
  rig.drive->InitSendable(builder);
  builder.Update();

  auto pose = rig.drive->GetPose();
  EXPECT_EQ(table->GetString("Gait Mode", ""), "Auto");
  EXPECT_EQ(table->GetString("Active Mode", ""), "Speed");
  EXPECT_DOUBLE_EQ(table->GetNumber("Ratio", -1),
                   rig.drive->GetModule(0).GetRatio());
  EXPECT_DOUBLE_EQ(table->GetNumber("Pose X (ft)", -1),
                   units::foot_t{pose.X()}.value());
  EXPECT_DOUBLE_EQ(table->GetNumber("Pose Y (ft)", -1),
                   units::foot_t{pose.Y()}.value());
  EXPECT_DOUBLE_EQ(table->GetNumber("Heading (deg)", -1),
                   rig.drive->GetHeading().Degrees().value());
  EXPECT_DOUBLE_EQ(table->GetNumber("Battery (V)", -1), 12.0);
  EXPECT_DOUBLE_EQ(table->GetNumber("Drive Energy (ft-lb)", -1),
                   rig.drive->GetEnergy().value());

  nt::NetworkTableInstance::Destroy(inst);
}

TEST(GaitDriveTest, LeavesTheSendableRegistryWhenDestroyed) {
  auto rig = MakeDrive();
  const wpi::Sendable* sendable = rig.drive.get();
  wpi::SendableRegistry::Add(rig.drive.get(), "GaitDriveTest");
  EXPECT_TRUE(wpi::SendableRegistry::Contains(sendable));
  rig.drive.reset();
  EXPECT_FALSE(wpi::SendableRegistry::Contains(sendable));
}
