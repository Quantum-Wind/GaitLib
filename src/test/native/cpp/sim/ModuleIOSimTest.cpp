// Copyright (c) 2026 Quantum Wind
// SPDX-License-Identifier: BSD-3-Clause

#include <memory>

#include <gtest/gtest.h>

#include "gaitlib/sim/ModuleIOSim.h"

using namespace gaitlib;

namespace {
ModuleIOInputs Step(sim::ModuleIOSim& io, int loops) {
  ModuleIOInputs inputs;
  for (int i = 0; i < loops; ++i) {
    io.UpdateInputs(inputs);
  }
  return inputs;
}

std::shared_ptr<sim::SimGearbox> Gearbox(std::optional<double> ratio) {
  auto gearbox = std::make_shared<sim::SimGearbox>();
  gearbox->engagedRatio = ratio;
  return gearbox;
}

}  // namespace

TEST(ModuleIOSimTest, StartsAtRest) {
  sim::ModuleIOSim io{GaitModuleConfig{}, Gearbox(2.0)};
  auto inputs = Step(io, 1);

  EXPECT_TRUE(inputs.driveConnected);
  EXPECT_TRUE(inputs.steerConnected);
  EXPECT_DOUBLE_EQ(inputs.driveMotorVelocity.value(), 0.0);
  EXPECT_DOUBLE_EQ(inputs.wheelPosition.value(), 0.0);
  EXPECT_DOUBLE_EQ(inputs.driveAppliedVoltage.value(), 0.0);
}

TEST(ModuleIOSimTest, DriveTracksVelocitySetpointThroughGearbox) {
  GaitModuleConfig config;
  auto gearbox = Gearbox(1.5);
  sim::ModuleIOSim io{config, gearbox};

  io.SetDriveMotorVelocity(2864.8_rpm);
  auto inputs = Step(io, 150);

  EXPECT_NEAR(inputs.driveMotorVelocity.value(), 2864.8, 48.0);
  EXPECT_NEAR(inputs.wheelVelocity.value(),
              inputs.driveMotorVelocity.value() / (config.fixedReduction * 1.5),
              1e-9);
  EXPECT_GT(inputs.wheelPosition.value(), 0.0);
  EXPECT_GE(inputs.driveCurrent.value(), 0.0);
}

TEST(ModuleIOSimTest, SteerTracksAngleSetpoint) {
  sim::ModuleIOSim io{GaitModuleConfig{}, Gearbox(1.0)};

  io.SetSteerAngle(frc::Rotation2d{90_deg});
  auto inputs = Step(io, 150);

  EXPECT_NEAR(inputs.steerAngle.Degrees().value(), 90.0, 1.0);
}

TEST(ModuleIOSimTest, OutputVoltageIsClamped) {
  sim::ModuleIOSim io{GaitModuleConfig{}, Gearbox(1.0)};

  io.SetDriveMotorVelocity(1e7_rpm);
  EXPECT_DOUBLE_EQ(Step(io, 1).driveAppliedVoltage.value(), 12.0);

  io.SetDriveMotorVelocity(-1e7_rpm);
  EXPECT_DOUBLE_EQ(Step(io, 1).driveAppliedVoltage.value(), -12.0);
}

TEST(ModuleIOSimTest, CurrentLimitCapsVoltageFromStandstill) {
  sim::ModuleIOSimConstants constants;
  constants.driveCurrentLimit = 40_A;
  sim::ModuleIOSim io{GaitModuleConfig{}, Gearbox(1.0), constants};

  io.SetDriveMotorVelocity(1e7_rpm);
  auto inputs = Step(io, 1);
  // At standstill there's no back-EMF, so V is capped at I_limit * R.
  EXPECT_NEAR(inputs.driveAppliedVoltage.value(),
              40.0 * constants.driveMotor.R.value(), 1e-9);
  EXPECT_LT(inputs.driveAppliedVoltage.value(), 12.0);
}

TEST(ModuleIOSimTest, OpenLoopVoltage) {
  sim::ModuleIOSim io{GaitModuleConfig{}, Gearbox(1.0)};
  io.SetDriveMotorVelocity(2864.8_rpm);
  Step(io, 10);

  io.SetDriveVoltage(3_V);
  auto inputs = Step(io, 200);
  EXPECT_DOUBLE_EQ(inputs.driveAppliedVoltage.value(), 3.0);
  // Settles at the free speed for 3 V.
  EXPECT_NEAR(inputs.driveMotorVelocity.value(),
              units::revolutions_per_minute_t{
                  3_V * sim::ModuleIOSimConstants{}.driveMotor.Kv}
                  .value(),
              19.0);
}

TEST(ModuleIOSimTest, NeutralDriveCoastsWithoutBraking) {
  sim::ModuleIOSim io{GaitModuleConfig{}, Gearbox(1.0)};
  io.SetDriveMotorVelocity(2864.8_rpm);
  double spinning = Step(io, 150).driveMotorVelocity.value();

  io.SetDriveNeutral();
  auto coasting = Step(io, 10);
  EXPECT_DOUBLE_EQ(coasting.driveAppliedVoltage.value(), 0.0);
  EXPECT_DOUBLE_EQ(coasting.driveCurrent.value(), 0.0);
  EXPECT_DOUBLE_EQ(coasting.driveMotorVelocity.value(), spinning);

  // A velocity command takes back over.
  io.SetDriveMotorVelocity(954.9_rpm);
  EXPECT_NEAR(Step(io, 150).driveMotorVelocity.value(), 954.9, 48.0);
}

TEST(ModuleIOSimTest, NeutralLetsWheelCoast) {
  auto gearbox = Gearbox(1.0);
  sim::ModuleIOSim io{GaitModuleConfig{}, gearbox};
  io.SetDriveMotorVelocity(2864.8_rpm);
  double wheel = Step(io, 150).wheelVelocity.value();

  gearbox->engagedRatio.reset();
  io.Stop();
  auto inputs = Step(io, 10);

  // The wheel keeps its speed while the motor spins down on its own.
  EXPECT_DOUBLE_EQ(inputs.wheelVelocity.value(), wheel);
  EXPECT_LT(inputs.driveMotorVelocity.value(), 10.0);
}

TEST(ModuleIOSimTest, EngagementConservesMomentum) {
  sim::ModuleIOSimConstants constants;
  GaitModuleConfig config;
  auto gearbox = Gearbox(1.0);
  sim::ModuleIOSim io{config, gearbox, constants};
  io.SetDriveMotorVelocity(2864.8_rpm);
  double wheel = Step(io, 150).wheelVelocity.value();

  // Neutral with the motor braked to a stop, then slam into a gear unmatched
  // with the motor coasting, so nothing but the lock-up changes its speed.
  gearbox->engagedRatio.reset();
  io.Stop();
  Step(io, 50);
  io.SetDriveNeutral();
  gearbox->engagedRatio = 1.0;
  auto inputs = Step(io, 1);

  double reduction = config.fixedReduction;
  auto motorInertia = constants.driveMotorInertia;
  auto wheelInertia = constants.wheelInertia;
  pound_square_foot_t reflected = wheelInertia / (reduction * reduction);
  double expectedMotor =
      wheelInertia / reduction * wheel / (motorInertia + reflected);
  EXPECT_NEAR(inputs.driveMotorVelocity.value(), expectedMotor, 1e-6);
  EXPECT_LT(inputs.wheelVelocity.value(), wheel);
}

TEST(ModuleIOSimTest, StopNeutralsOutputsUntilNextCommand) {
  sim::ModuleIOSim io{GaitModuleConfig{}, Gearbox(1.0)};
  io.SetDriveMotorVelocity(2864.8_rpm);
  io.SetSteerAngle(frc::Rotation2d{45_deg});
  double moving = Step(io, 50).driveMotorVelocity.value();

  io.Stop();
  auto inputs = Step(io, 50);

  EXPECT_DOUBLE_EQ(inputs.driveAppliedVoltage.value(), 0.0);
  EXPECT_LT(inputs.driveMotorVelocity.value(), moving);
}

TEST(ModuleIOSimTest, TorqueCurrentHoldsTorqueConstant) {
  sim::ModuleIOSimConstants constants;
  GaitModuleConfig config;
  sim::ModuleIOSim io{config, Gearbox(1.0), constants};
  EXPECT_TRUE(io.SupportsDriveCurrent());

  io.SetDriveCurrent(30_A);
  auto first = Step(io, 1);
  auto second = Step(io, 1);
  EXPECT_DOUBLE_EQ(first.driveCurrent.value(), 30.0);
  EXPECT_DOUBLE_EQ(second.driveCurrent.value(), 30.0);

  // Same acceleration every step, whatever the speed: torque = Kt * I.
  const auto& motor = constants.driveMotor;
  double reduction = config.fixedReduction;
  pound_square_foot_t inertia =
      constants.driveMotorInertia +
      constants.wheelInertia / (reduction * reduction);
  units::revolutions_per_minute_t perStep =
      motor.Kt * 30_A * 1_rad / inertia * 20_ms;
  EXPECT_NEAR(first.driveMotorVelocity.value(), perStep.value(), 1e-6);
  EXPECT_NEAR(second.driveMotorVelocity.value(), 2 * perStep.value(), 1e-6);
  // The controller supplies whatever voltage that takes.
  EXPECT_NEAR(second.driveAppliedVoltage.value(),
              units::volt_t{30_A * motor.R}.value() +
                  units::volt_t{second.driveMotorVelocity / motor.Kv}.value(),
              1e-9);
}

TEST(ModuleIOSimTest, TorqueCurrentObeysCurrentLimit) {
  sim::ModuleIOSimConstants constants;
  constants.driveCurrentLimit = 40_A;
  sim::ModuleIOSim io{GaitModuleConfig{}, Gearbox(1.0), constants};
  io.SetDriveCurrent(-100_A);
  EXPECT_DOUBLE_EQ(Step(io, 1).driveCurrent.value(), 40.0);  // magnitude
}

TEST(ModuleIOSimTest, TorqueCurrentRunsOutOfVoltageAtSpeed) {
  sim::ModuleIOSim io{GaitModuleConfig{}, Gearbox(1.0)};
  io.SetDriveCurrent(40_A);
  auto inputs = Step(io, 400);

  // Near free speed the battery can't push 40 A against the back-EMF.
  EXPECT_DOUBLE_EQ(inputs.driveAppliedVoltage.value(), 12.0);
  EXPECT_LT(inputs.driveCurrent.value(), 40.0);
  EXPECT_GT(inputs.driveMotorVelocity.value(),
            units::revolutions_per_minute_t{
                0.9 * 12_V * sim::ModuleIOSimConstants{}.driveMotor.Kv}
                .value());
}

TEST(ModuleIOSimTest, TorqueCurrentSpinsOnlyTheRotorInNeutral) {
  sim::ModuleIOSim io{GaitModuleConfig{}, Gearbox(std::nullopt)};
  io.SetDriveCurrent(5_A);
  auto inputs = Step(io, 5);
  EXPECT_GT(inputs.driveMotorVelocity.value(), 0.0);
  EXPECT_DOUBLE_EQ(inputs.wheelVelocity.value(), 0.0);
}

TEST(ModuleIOSimTest, TorqueCurrentVelocityLoop) {
  sim::ModuleIOSimConstants constants;
  constants.driveVelocityOutput = DriveOutput::kTorqueCurrent;
  sim::ModuleIOSim io{GaitModuleConfig{}, Gearbox(1.0), constants};

  io.SetDriveMotorVelocity(2864.8_rpm);
  auto inputs = Step(io, 150);
  EXPECT_NEAR(inputs.driveMotorVelocity.value(), 2864.8, 9.5);
  // No load and no friction: holding speed takes almost no current.
  EXPECT_LT(inputs.driveCurrent.value(), 1.0);
}
