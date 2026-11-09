// Copyright (c) 2026 Quantum Wind
// SPDX-License-Identifier: BSD-3-Clause

#include <stdexcept>

#include <gtest/gtest.h>

#include "TestModules.h"
#include "gaitlib/control/shifting/MPCPolicy.h"

using namespace gaitlib;

namespace {
// Debug builds of Sleipnir are much slower than release; don't let the
// timeout decide these tests.
MPCPolicyConfig Config() {
  MPCPolicyConfig config{test::TestDriveModel(), 0.5, 2.0};
  config.solveTimeout = 2_s;
  return config;
}

ShiftContext State(units::feet_per_second_t commanded,
                   units::feet_per_second_t measured, double ratio,
                   ShiftObjective objective = ShiftObjective::Speed()) {
  ShiftContext context;
  context.objective = objective;
  context.wheelSpeed = commanded;
  context.measuredWheelSpeed = measured;
  context.currentRatio = ratio;
  return context;
}
}  // namespace

TEST(MPCPolicyTest, RejectsEmptyHorizon) {
  auto config = Config();
  config.horizon = 0;
  EXPECT_THROW(MPCPolicy{config}, std::invalid_argument);
}

TEST(MPCPolicyTest, LaunchHeadsForTheTorqueEndAtTheRateLimit) {
  auto config = Config();
  MPCPolicy policy{config};

  double ratio = policy.Calculate(State(13.12_fps, 0_fps, 1.0));
  ASSERT_TRUE(policy.GetLastSolveSucceeded());
  EXPECT_GT(ratio, 1.0);
  EXPECT_LE(ratio, 1.0 + config.maxRatioRate * 0.02 + 1e-6);
  EXPECT_EQ(policy.GetPlan().size(), static_cast<size_t>(config.horizon));
  EXPECT_GT(policy.GetLastSolveTime().value(), 0.0);
}

TEST(MPCPolicyTest, BacksOffWhenTheMotorRunsOutOfVoltage) {
  MPCPolicy policy{Config()};
  // At 16.4 ft/s, ratio 1.5 needs ~7070 RPM from a motor that tops out at
  // ~6000.
  double ratio = policy.Calculate(State(19.69_fps, 16.4_fps, 1.5));
  ASSERT_TRUE(policy.GetLastSolveSucceeded());
  EXPECT_LT(ratio, 1.5);
}

TEST(MPCPolicyTest, WarmStartsFromThePreviousPlan) {
  MPCPolicy policy{Config()};
  double first = policy.Calculate(State(13.12_fps, 0_fps, 1.0));
  double second = policy.Calculate(State(13.12_fps, 0.66_fps, first));
  ASSERT_TRUE(policy.GetLastSolveSucceeded());
  EXPECT_GE(second, first);
}

TEST(MPCPolicyTest, LeadsALaggingActuator) {
  // Fast and wanting more speed: the ratio has to come down.
  auto lagging = Config();
  auto instant = Config();
  instant.actuatorTimeConstant = 0_s;
  MPCPolicy withLag{lagging};
  MPCPolicy withoutLag{instant};

  double lagCommand = withLag.Calculate(State(19.69_fps, 13.12_fps, 1.6));
  double instantCommand =
      withoutLag.Calculate(State(19.69_fps, 13.12_fps, 1.6));
  ASSERT_TRUE(withLag.GetLastSolveSucceeded());
  ASSERT_TRUE(withoutLag.GetLastSolveSucceeded());
  EXPECT_LT(instantCommand, 1.6);
  // Knowing the actuator lags, it commands at least as hard.
  EXPECT_LE(lagCommand, instantCommand + 1e-6);
}

TEST(MPCPolicyTest, HoldsTheRatioOnTimeout) {
  auto config = Config();
  config.solveTimeout = 0_s;
  MPCPolicy policy{config};
  EXPECT_DOUBLE_EQ(policy.Calculate(State(13.12_fps, 0_fps, 1.3)), 1.3);
  EXPECT_FALSE(policy.GetLastSolveSucceeded());
}

TEST(MPCPolicyTest, HoldsTheRatioWhenInfeasible) {
  auto config = Config();
  config.model.currentLimit = -1_A;  // no current satisfies |I| <= -1 A
  MPCPolicy policy{config};

  EXPECT_DOUBLE_EQ(policy.Calculate(State(13.12_fps, 3.28_fps, 1.2)), 1.2);
  EXPECT_FALSE(policy.GetLastSolveSucceeded());
  EXPECT_TRUE(policy.GetPlan().empty());
  // Held ratios are clamped to the range.
  EXPECT_DOUBLE_EQ(policy.Calculate(State(13.12_fps, 3.28_fps, 3.0)), 2.0);
}

TEST(MPCPolicyTest, FollowsTheObjective) {
  MPCPolicy speed{Config()};
  MPCPolicy frugal{Config()};
  speed.Calculate(State(19.69_fps, 6.56_fps, 1.0));
  frugal.Calculate(State(19.69_fps, 6.56_fps, 1.0, ShiftObjective{1.0, 146.0}));
  ASSERT_TRUE(speed.GetLastSolveSucceeded());
  ASSERT_TRUE(frugal.GetLastSolveSucceeded());
  // Both launch at the rate limit. Chasing speed, the plan turns back toward
  // the speed end; saving energy, it keeps climbing to draw less current.
  EXPECT_NEAR(speed.GetPlan().front(), frugal.GetPlan().front(), 1e-3);
  EXPECT_GT(frugal.GetPlan().back(), speed.GetPlan().back() + 0.2);
}
