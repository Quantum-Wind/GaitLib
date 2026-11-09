// Copyright (c) 2026 Quantum Wind
// SPDX-License-Identifier: BSD-3-Clause

#include <cmath>
#include <string>

#include <gtest/gtest.h>

#include "PhoenixTestUtil.h"
#include "gaitlib/phoenix6/ModuleIOTalonFX.h"

using namespace gaitlib;
using namespace gaitlib::phoenix6;

namespace {

ModuleIOTalonFXConfig Ids(int base) {
  ModuleIOTalonFXConfig config;
  config.driveMotorId = base;
  config.steerMotorId = base + 1;
  config.steerEncoderId = base + 2;
  config.wheelEncoderId = base + 3;
  return config;
}

std::string AppliedControl(ctre::phoenix6::hardware::TalonFX& motor) {
  auto control = motor.GetAppliedControl();
  return control ? std::string{control->GetName()} : std::string{};
}

}  // namespace

TEST(ModuleIOTalonFXTest, ReadsSensorsInGaitUnits) {
  auto config = Ids(10);
  config.wheelEncoderToWheel = 0.5;
  ModuleIOTalonFX io{config};

  io.GetDriveMotor().GetSimState().SetSupplyVoltage(12_V);
  io.GetDriveMotor().GetSimState().SetRotorVelocity(10_tps);
  io.GetWheelEncoder().GetSimState().SetRawPosition(4_tr);
  io.GetWheelEncoder().GetSimState().SetVelocity(2_tps);
  io.GetSteerEncoder().GetSimState().SetRawPosition(0.25_tr);

  ModuleIOInputs inputs;
  ASSERT_TRUE(test::WaitFor([&] {
    io.UpdateInputs(inputs);
    return inputs.driveConnected && inputs.steerConnected &&
           std::abs(inputs.wheelPosition.value() - 2.0) < 1e-6 &&
           std::abs(inputs.steerAngle.Degrees().value() - 90.0) < 1e-3;
  }));

  // Simulated sensors quantize velocity; 1% is well inside that.
  EXPECT_NEAR(inputs.driveMotorVelocity.value(), 600.0, 6.0);
  EXPECT_NEAR(inputs.wheelVelocity.value(), 60.0, 0.6);
}

TEST(ModuleIOTalonFXTest, SendsTheRightControlRequests) {
  auto config = Ids(20);
  config.driveInverted = true;
  config.steerInverted = true;
  config.useFOC = true;
  ModuleIOTalonFX io{config};

  io.SetDriveMotorVelocity(954.9_rpm);
  EXPECT_EQ(AppliedControl(io.GetDriveMotor()), "VelocityVoltage");

  io.SetDriveVoltage(3_V);
  EXPECT_EQ(AppliedControl(io.GetDriveMotor()), "VoltageOut");

  EXPECT_TRUE(io.SupportsDriveCurrent());
  io.SetDriveCurrent(20_A);
  EXPECT_EQ(AppliedControl(io.GetDriveMotor()), "TorqueCurrentFOC");

  io.SetDriveNeutral();
  EXPECT_EQ(AppliedControl(io.GetDriveMotor()), "CoastOut");

  io.SetSteerAngle(frc::Rotation2d{45_deg});
  EXPECT_EQ(AppliedControl(io.GetSteerMotor()), "PositionVoltage");

  io.Stop();
  EXPECT_EQ(AppliedControl(io.GetDriveMotor()), "NeutralOut");
  EXPECT_EQ(AppliedControl(io.GetSteerMotor()), "NeutralOut");
}

TEST(ModuleIOTalonFXTest, TorqueCurrentVelocityLoop) {
  auto config = Ids(30);
  config.driveVelocityOutput = DriveOutput::kTorqueCurrent;
  ModuleIOTalonFX io{config};

  io.SetDriveMotorVelocity(954.9_rpm);
  EXPECT_EQ(AppliedControl(io.GetDriveMotor()), "VelocityTorqueCurrentFOC");
}
