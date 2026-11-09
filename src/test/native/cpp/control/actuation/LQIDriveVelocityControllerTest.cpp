// Copyright (c) 2026 Quantum Wind
// SPDX-License-Identifier: BSD-3-Clause

#include <optional>
#include <variant>

#include <gtest/gtest.h>

#include "TestModules.h"
#include "gaitlib/control/actuation/LQIDriveVelocityController.h"

using namespace gaitlib;

namespace {

// The same DC motor plant the controller models, plus a constant load
// (expressed as a voltage the motor has to overcome), stepped exactly.
struct Plant {
  Plant(const LQIDriveVelocityControllerConfig& config,
        std::optional<double> ratio)
      : motor{config.motor}, inertia{config.motorInertia} {
    if (ratio) {
      double reduction = config.module.fixedReduction * *ratio;
      inertia += config.wheelInertia / (reduction * reduction);
    }
  }

  void Step(units::volt_t voltage, units::volt_t loadVoltage,
            units::second_t dt) {
    per_second_t rate = motor.Kt * 1_rad / (motor.R * motor.Kv * inertia);
    double decay = units::math::exp(units::dimensionless::scalar_t{-rate * dt});
    velocity = decay * velocity +
               (1.0 - decay) * units::revolutions_per_minute_t{
                                   (voltage - loadVoltage) * motor.Kv};
  }

  frc::DCMotor motor;
  pound_square_foot_t inertia;
  units::revolutions_per_minute_t velocity = 0_rpm;
};

// Torque-current plant: current sets torque, with a constant load torque
// (expressed as the current it takes to hold off).
struct CurrentPlant {
  CurrentPlant(const LQIDriveVelocityControllerConfig& config,
               std::optional<double> ratio)
      : motor{config.motor}, inertia{Plant{config, ratio}.inertia} {}

  void Step(units::ampere_t current, units::ampere_t loadCurrent,
            units::second_t dt) {
    velocity += units::revolutions_per_minute_t{
        motor.Kt * (current - loadCurrent) * 1_rad / inertia * dt};
  }

  frc::DCMotor motor;
  pound_square_foot_t inertia;
  units::revolutions_per_minute_t velocity = 0_rpm;
};

units::revolutions_per_minute_t RunCurrentLoop(
    LQIDriveVelocityController& controller, CurrentPlant& plant,
    units::revolutions_per_minute_t setpoint, units::ampere_t loadCurrent,
    std::optional<double> ratio, int loops) {
  for (int i = 0; i < loops; ++i) {
    auto current = std::get<units::ampere_t>(
        controller.Calculate(setpoint, plant.velocity, ratio));
    plant.Step(current, loadCurrent, 20_ms);
  }
  return plant.velocity;
}

units::revolutions_per_minute_t RunLoop(
    LQIDriveVelocityController& controller, Plant& plant,
    units::revolutions_per_minute_t setpoint, units::volt_t loadVoltage,
    std::optional<double> ratio, int loops) {
  for (int i = 0; i < loops; ++i) {
    auto voltage = std::get<units::volt_t>(
        controller.Calculate(setpoint, plant.velocity, ratio));
    plant.Step(voltage, loadVoltage, 20_ms);
  }
  return plant.velocity;
}

}  // namespace

TEST(LQIDriveVelocityControllerTest, GainsDependOnTheEngagedRatio) {
  LQIDriveVelocityController controller{test::TestLQIConfig()};
  auto torqueEnd = controller.ComputeGains(2.0);
  auto speedEnd = controller.ComputeGains(0.5);
  auto neutral = controller.ComputeGains(std::nullopt);

  // More reflected inertia at the speed end needs more effort per error.
  EXPECT_GT(speedEnd(0), torqueEnd(0));
  EXPECT_GT(speedEnd(1), 0.0);
  EXPECT_LT(neutral(0), torqueEnd(0));
}

TEST(LQIDriveVelocityControllerTest, RejectsConstantLoad) {
  auto config = test::TestLQIConfig();
  LQIDriveVelocityController controller{config};
  Plant plant{config, 1.0};

  auto final = RunLoop(controller, plant, 2864.8_rpm, 1.5_V, 1.0, 400);
  EXPECT_NEAR(final.value(), 2864.8, 4.8);
  // The integrator is what's holding off the load.
  EXPECT_LT(controller.GetIntegral(), 0_tr);
}

TEST(LQIDriveVelocityControllerTest, TracksInNeutral) {
  auto config = test::TestLQIConfig();
  LQIDriveVelocityController controller{config};
  Plant plant{config, std::nullopt};
  auto final = RunLoop(controller, plant, 1909.9_rpm, 0_V, std::nullopt, 50);
  EXPECT_NEAR(final.value(), 1909.9, 9.5);
}

TEST(LQIDriveVelocityControllerTest, SaturatesWithoutWindup) {
  LQIDriveVelocityController controller{test::TestLQIConfig()};
  auto voltage = controller.Calculate(47746.5_rpm, 0_rpm, 1.0);
  EXPECT_DOUBLE_EQ(std::get<units::volt_t>(voltage).value(), 12.0);
  EXPECT_DOUBLE_EQ(controller.GetIntegral().value(), 0.0);

  voltage = controller.Calculate(-47746.5_rpm, 0_rpm, 1.0);
  EXPECT_DOUBLE_EQ(std::get<units::volt_t>(voltage).value(), -12.0);
  EXPECT_DOUBLE_EQ(controller.GetIntegral().value(), 0.0);
}

TEST(LQIDriveVelocityControllerTest, ReschedulesOnlyWhenTheRatioMoves) {
  LQIDriveVelocityController controller{test::TestLQIConfig()};
  controller.Calculate(954.9_rpm, 859.4_rpm, 1.0);
  auto atOne = controller.GetGains();
  EXPECT_TRUE(atOne.isApprox(controller.ComputeGains(1.0)));

  // Inside the tolerance: same gains.
  controller.Calculate(954.9_rpm, 859.4_rpm, 1.005);
  EXPECT_TRUE(controller.GetGains().isApprox(atOne));

  controller.Calculate(954.9_rpm, 859.4_rpm, 1.5);
  EXPECT_TRUE(controller.GetGains().isApprox(controller.ComputeGains(1.5)));

  controller.Calculate(954.9_rpm, 859.4_rpm, std::nullopt);
  EXPECT_TRUE(
      controller.GetGains().isApprox(controller.ComputeGains(std::nullopt)));
  controller.Calculate(954.9_rpm, 859.4_rpm, std::nullopt);
  controller.Calculate(954.9_rpm, 859.4_rpm, 1.5);
  EXPECT_TRUE(controller.GetGains().isApprox(controller.ComputeGains(1.5)));
}

TEST(LQIDriveVelocityControllerTest, ResetClearsIntegral) {
  LQIDriveVelocityController controller{test::TestLQIConfig()};
  controller.Calculate(954.9_rpm, 859.4_rpm, 1.0);
  EXPECT_NE(controller.GetIntegral(), 0_tr);
  controller.Reset();
  EXPECT_DOUBLE_EQ(controller.GetIntegral().value(), 0.0);
}

TEST(LQIDriveVelocityControllerTest, VoltageOutputByDefault) {
  LQIDriveVelocityController controller{test::TestLQIConfig()};
  EXPECT_EQ(controller.GetOutputType(), DriveOutput::kVoltage);
  EXPECT_TRUE(std::holds_alternative<units::volt_t>(
      controller.Calculate(954.9_rpm, 859.4_rpm, 1.0)));
}

TEST(LQIDriveVelocityControllerTest, TorqueCurrentOutput) {
  auto config = test::TestLQIConfig();
  config.output = DriveOutput::kTorqueCurrent;
  LQIDriveVelocityController controller{config};
  EXPECT_EQ(controller.GetOutputType(), DriveOutput::kTorqueCurrent);

  // At the setpoint with no load, no current: there's no back-EMF to cover.
  auto atSetpoint = controller.Calculate(2864.8_rpm, 2864.8_rpm, 1.0);
  ASSERT_TRUE(std::holds_alternative<units::ampere_t>(atSetpoint));
  EXPECT_DOUBLE_EQ(std::get<units::ampere_t>(atSetpoint).value(), 0.0);

  // The torque-current plant has no back-EMF damping, so its gains differ.
  LQIDriveVelocityController voltage{test::TestLQIConfig()};
  EXPECT_FALSE(
      controller.ComputeGains(1.0).isApprox(voltage.ComputeGains(1.0)));
}

TEST(LQIDriveVelocityControllerTest, TorqueCurrentRejectsConstantLoad) {
  auto config = test::TestLQIConfig();
  config.output = DriveOutput::kTorqueCurrent;
  LQIDriveVelocityController controller{config};
  CurrentPlant plant{config, 1.0};

  auto loaded = RunCurrentLoop(controller, plant, 2864.8_rpm, 10_A, 1.0, 400);
  EXPECT_NEAR(loaded.value(), 2864.8, 4.8);
  EXPECT_LT(controller.GetIntegral(), 0_tr);

  CurrentPlant rotor{config, std::nullopt};
  LQIDriveVelocityController neutral{config};
  auto bare = RunCurrentLoop(neutral, rotor, 1909.9_rpm, 0_A, std::nullopt, 50);
  EXPECT_NEAR(bare.value(), 1909.9, 9.5);
}

TEST(LQIDriveVelocityControllerTest, TorqueCurrentSaturatesAtMaxCurrent) {
  auto config = test::TestLQIConfig();
  config.output = DriveOutput::kTorqueCurrent;
  config.maxCurrent = 60_A;
  LQIDriveVelocityController controller{config};

  auto up = controller.Calculate(47746.5_rpm, 0_rpm, 1.0);
  EXPECT_DOUBLE_EQ(std::get<units::ampere_t>(up).value(), 60.0);
  auto down = controller.Calculate(-47746.5_rpm, 0_rpm, 1.0);
  EXPECT_DOUBLE_EQ(std::get<units::ampere_t>(down).value(), -60.0);
  EXPECT_DOUBLE_EQ(controller.GetIntegral().value(), 0.0);
}
