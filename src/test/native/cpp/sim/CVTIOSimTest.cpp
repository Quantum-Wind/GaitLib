// Copyright (c) 2026 Quantum Wind
// SPDX-License-Identifier: BSD-3-Clause

#include <memory>

#include <gtest/gtest.h>

#include "TestModules.h"
#include "gaitlib/sim/CVTIOSim.h"

using namespace gaitlib;

namespace {
CVTIOInputs Step(sim::CVTIOSim& io, int loops) {
  CVTIOInputs inputs;
  for (int i = 0; i < loops; ++i) {
    io.UpdateInputs(inputs);
  }
  return inputs;
}
}  // namespace

TEST(CVTIOSimTest, StartsAtTorqueEnd) {
  auto config = test::TestCVTConfig();
  auto gearbox = std::make_shared<sim::SimGearbox>();
  sim::CVTIOSim io{config, gearbox};
  EXPECT_DOUBLE_EQ(*gearbox->engagedRatio, config.maxRatio);

  auto inputs = Step(io, 1);
  EXPECT_TRUE(inputs.connected);
  EXPECT_DOUBLE_EQ(inputs.ratio, config.maxRatio);
  EXPECT_DOUBLE_EQ(inputs.actuatorPosition, 1.0);
}

TEST(CVTIOSimTest, RatioLagsTowardClampedSetpoint) {
  auto config = test::TestCVTConfig();
  auto gearbox = std::make_shared<sim::SimGearbox>();
  sim::CVTIOSim io{config, gearbox};

  io.SetRatio(-5.0);
  double afterOneStep = Step(io, 1).ratio;
  EXPECT_LT(afterOneStep, config.maxRatio);
  EXPECT_GT(afterOneStep, config.minRatio);
  EXPECT_DOUBLE_EQ(*gearbox->engagedRatio, afterOneStep);

  auto settled = Step(io, 100);
  EXPECT_NEAR(settled.ratio, config.minRatio, 1e-4);
  EXPECT_NEAR(settled.actuatorPosition, 0.0, 1e-4);

  io.SetRatio(100.0);
  EXPECT_NEAR(Step(io, 100).ratio, config.maxRatio, 1e-4);
}

TEST(CVTIOSimTest, StopHoldsCurrentRatio) {
  sim::CVTIOSim io{test::TestCVTConfig(), std::make_shared<sim::SimGearbox>()};
  io.SetRatio(0.5);
  double moving = Step(io, 2).ratio;
  io.Stop();
  EXPECT_DOUBLE_EQ(Step(io, 10).ratio, moving);
}

TEST(CVTIOSimTest, SimulatesSensorDropout) {
  sim::CVTIOSim io{test::TestCVTConfig(), std::make_shared<sim::SimGearbox>()};
  io.SetConnected(false);
  EXPECT_FALSE(Step(io, 1).connected);
}
