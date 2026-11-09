// Copyright (c) 2026 Quantum Wind
// SPDX-License-Identifier: BSD-3-Clause

#include <memory>

#include <gtest/gtest.h>

#include "TestModules.h"
#include "gaitlib/sim/DiscreteIOSim.h"

using namespace gaitlib;

namespace {
DiscreteIOInputs Step(sim::DiscreteIOSim& io, int loops) {
  DiscreteIOInputs inputs;
  for (int i = 0; i < loops; ++i) {
    io.UpdateInputs(inputs);
  }
  return inputs;
}
}  // namespace

TEST(DiscreteIOSimTest, StartsInInitialGear) {
  auto config = test::TestDiscreteConfig();
  config.initialGear = 1;
  auto gearbox = std::make_shared<sim::SimGearbox>();
  sim::DiscreteIOSim io{config, gearbox};
  EXPECT_DOUBLE_EQ(*gearbox->engagedRatio, 1.0);

  auto inputs = Step(io, 1);
  EXPECT_TRUE(inputs.connected);
  EXPECT_EQ(inputs.engagedGear, 1);
  EXPECT_DOUBLE_EQ(inputs.actuatorPosition, 1.0);
}

TEST(DiscreteIOSimTest, ShiftPassesThroughNeutral) {
  auto gearbox = std::make_shared<sim::SimGearbox>();
  sim::DiscreteIOSim io{test::TestDiscreteConfig(), gearbox};

  io.SetGear(1);
  EXPECT_FALSE(gearbox->engagedRatio.has_value());
  EXPECT_FALSE(Step(io, 2).engagedGear.has_value());  // 40 of 60 ms

  auto inputs = Step(io, 1);
  EXPECT_EQ(inputs.engagedGear, 1);
  EXPECT_DOUBLE_EQ(*gearbox->engagedRatio, 1.0);
}

TEST(DiscreteIOSimTest, CommandingTheEngagedGearIsANoOp) {
  auto gearbox = std::make_shared<sim::SimGearbox>();
  sim::DiscreteIOSim io{test::TestDiscreteConfig(), gearbox};
  io.SetGear(0);
  EXPECT_EQ(Step(io, 1).engagedGear, 0);
}

TEST(DiscreteIOSimTest, SimulatesMissedShift) {
  auto gearbox = std::make_shared<sim::SimGearbox>();
  sim::DiscreteIOSim io{test::TestDiscreteConfig(), gearbox};
  io.SetFailToEngage(true);
  io.SetGear(1);
  EXPECT_FALSE(Step(io, 20).engagedGear.has_value());

  io.SetFailToEngage(false);
  EXPECT_EQ(Step(io, 1).engagedGear, 1);
}

TEST(DiscreteIOSimTest, SimulatesSensorDropout) {
  sim::DiscreteIOSim io{test::TestDiscreteConfig(),
                        std::make_shared<sim::SimGearbox>()};
  io.Stop();
  io.SetConnected(false);
  EXPECT_FALSE(Step(io, 1).connected);
}
