// Copyright (c) 2026 Quantum Wind
// SPDX-License-Identifier: BSD-3-Clause

#include <cmath>
#include <memory>

#include <gtest/gtest.h>

#include "TestModules.h"
#include "gaitlib/control/shifting/NeuralNetworkPolicy.h"
#include "gaitlib/control/shifting/PowerBandPolicy.h"

using namespace gaitlib;

namespace {

ShiftContext Moving(units::feet_per_second_t speed,
                    units::revolutions_per_minute_t motorVelocity) {
  ShiftContext context;
  context.wheelSpeed = speed;
  context.measuredWheelSpeed = speed;
  context.motorVelocity = motorVelocity;
  return context;
}

// Cruise a simulated CVT module at 9.84 ft/s and return the motor-speed error
// from the policy's target at the end.
double CruiseError(std::unique_ptr<ShiftPolicy> policy, int loops) {
  auto rig = test::MakeCVTRig({}, test::TestCVTConfig(), std::move(policy));
  test::RunLoops(*rig.module, {9.84_fps, frc::Rotation2d{}}, loops);
  return std::abs(rig.module->GetInputs().driveMotorVelocity.value() -
                  test::kTargetMotorSpeed.value());
}

}  // namespace

TEST(NeuralNetworkPolicyTest, TorqueEndWhenStopped) {
  NeuralNetworkPolicy policy{test::TestNetworkConfig()};
  EXPECT_TRUE(std::isinf(policy.Calculate(Moving(0_fps, 0_rpm))));
  EXPECT_DOUBLE_EQ(policy.GetCorrection(), 0.0);
}

TEST(NeuralNetworkPolicyTest, IsPowerBandPlusABoundedCorrection) {
  auto config = test::TestNetworkConfig();
  NeuralNetworkPolicy policy{config};
  PowerBandPolicy powerBand{config.module, config.targetMotorSpeed};

  auto context = Moving(9.84_fps, 2864.8_rpm);
  double ratio = policy.Calculate(context);
  EXPECT_NEAR(ratio, powerBand.Calculate(context) + policy.GetCorrection(),
              1e-12);
  EXPECT_LE(std::abs(policy.GetCorrection()), config.maxCorrection);
}

TEST(NeuralNetworkPolicyTest, NothingToLearnAtZeroError) {
  NeuralNetworkPolicy policy{test::TestNetworkConfig()};
  double before = policy.Evaluate(0.0, 0.0);
  for (int i = 0; i < 20; ++i) {
    policy.Calculate(Moving(9.84_fps, 4774.6_rpm));
  }
  EXPECT_EQ(policy.GetTrainingSteps(), 19);
  EXPECT_DOUBLE_EQ(policy.Evaluate(0.0, 0.0), before);
}

TEST(NeuralNetworkPolicyTest, PersistentErrorPushesTheCorrection) {
  NeuralNetworkPolicy policy{test::TestNetworkConfig()};
  // Motor too slow: the network should learn to ask for more ratio.
  double first = policy.Calculate(Moving(9.84_fps, 2864.8_rpm));
  for (int i = 0; i < 200; ++i) {
    policy.Calculate(Moving(9.84_fps, 2864.8_rpm));
  }
  PowerBandPolicy powerBand{GaitModuleConfig{}, test::kTargetMotorSpeed};
  double feedforward = powerBand.Calculate(Moving(9.84_fps, 0_rpm));
  EXPECT_GT(policy.GetCorrection(), first - feedforward);
  EXPECT_GT(policy.GetCorrection(), 0.3);
}

TEST(NeuralNetworkPolicyTest, NoTrainingWhileCreeping) {
  NeuralNetworkPolicy policy{test::TestNetworkConfig()};
  auto context = Moving(0.66_fps, 2864.8_rpm);
  for (int i = 0; i < 10; ++i) {
    policy.Calculate(context);
  }
  EXPECT_EQ(policy.GetTrainingSteps(), 0);
}

TEST(NeuralNetworkPolicyTest, NoTrainingWhileAccelerating) {
  NeuralNetworkPolicy policy{test::TestNetworkConfig()};
  auto context = Moving(16.4_fps, 2864.8_rpm);
  context.measuredWheelSpeed = 9.84_fps;
  for (int i = 0; i < 10; ++i) {
    policy.Calculate(context);
  }
  EXPECT_EQ(policy.GetTrainingSteps(), 0);
}

TEST(NeuralNetworkPolicyTest, ResetAndSeeds) {
  auto config = test::TestNetworkConfig();
  NeuralNetworkPolicy policy{config};
  double initial = policy.Evaluate(0.5, 0.1);
  for (int i = 0; i < 50; ++i) {
    policy.Calculate(Moving(9.84_fps, 2864.8_rpm));
  }
  EXPECT_NE(policy.Evaluate(0.5, 0.1), initial);

  policy.Reset();
  EXPECT_DOUBLE_EQ(policy.Evaluate(0.5, 0.1), initial);
  EXPECT_EQ(policy.GetTrainingSteps(), 0);

  config.seed = 2;
  EXPECT_NE(NeuralNetworkPolicy{config}.Evaluate(0.5, 0.1), initial);
}

TEST(NeuralNetworkPolicyTest, LearnsAroundAWrongReduction) {
  // The real module is 5:1, but the feedforward thinks it's 4:1, so plain
  // power band overshoots the target motor speed.
  GaitModuleConfig wrong;
  wrong.fixedReduction = 4.0;

  auto config = test::TestNetworkConfig();
  config.module = wrong;
  double powerBandError =
      CruiseError(std::make_unique<PowerBandPolicy>(wrong, 4774.6_rpm), 1000);
  double learnedError =
      CruiseError(std::make_unique<NeuralNetworkPolicy>(config), 1000);

  EXPECT_GT(powerBandError, 477.0);
  EXPECT_LT(learnedError, powerBandError / 5.0);
}
