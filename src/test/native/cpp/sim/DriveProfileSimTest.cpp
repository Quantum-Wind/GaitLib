// Copyright (c) 2026 Quantum Wind
// SPDX-License-Identifier: BSD-3-Clause

#include <memory>
#include <vector>

#include <gtest/gtest.h>
#include <units/math.h>

#include "TestModules.h"
#include "gaitlib/sim/DriveProfileSim.h"
#include "gaitlib/transmission/FixedTransmission.h"

using namespace gaitlib;
using gaitlib::test::RobotConstants;

namespace {

GaitModule MakeFixed(double ratio = 1.0) {
  GaitModuleConfig config;
  auto gearbox = std::make_shared<sim::SimGearbox>();
  gearbox->engagedRatio = ratio;
  return GaitModule{config,
                    std::make_unique<sim::ModuleIOSim>(config, gearbox,
                                                       RobotConstants(config)),
                    std::make_unique<FixedTransmission>(ratio)};
}

}  // namespace

TEST(DriveProfileSimTest, MatchCycleProfileRepeats) {
  auto one = sim::MatchCycleProfile(20_fps, 1);
  auto three = sim::MatchCycleProfile(20_fps, 3);
  ASSERT_EQ(one.size(), 6u);
  EXPECT_EQ(three.size(), 18u);
  EXPECT_TRUE(sim::MatchCycleProfile(20_fps, 0).empty());

  units::second_t length = 0_s;
  for (const auto& segment : one) {
    length += segment.duration;
    EXPECT_LE(units::math::abs(segment.speed), 20_fps);
  }
  EXPECT_NEAR(length.value(), 6.0, 1e-9);
  EXPECT_EQ(one.front().speed, 20_fps);
  EXPECT_EQ(one[3].speed, -20_fps);
  EXPECT_EQ(three[6].speed, one.front().speed);
}

TEST(DriveProfileSimTest, EmptyProfileDoesNothing) {
  auto module = MakeFixed();
  auto result = sim::RunDriveProfile(module, {});
  EXPECT_EQ(result.time, 0_s);
  EXPECT_EQ(result.rmsSpeedError, 0_fps);
  EXPECT_EQ(result.energy, 0_ftlbf);
  EXPECT_DOUBLE_EQ(result.ratioTravel, 0.0);
  EXPECT_TRUE(result.trace.empty());
}

TEST(DriveProfileSimTest, ZeroLengthSegmentIsSkipped) {
  auto module = MakeFixed();
  auto result = sim::RunDriveProfile(module, {{0_s, 10_fps}, {5_ms, 10_fps}});
  EXPECT_EQ(result.time, 0_s);
  EXPECT_EQ(result.rmsSpeedError, 0_fps);
}

TEST(DriveProfileSimTest, FixedRatioTracksAModestCommand) {
  auto module = MakeFixed();
  auto result = sim::RunDriveProfile(module, {{2_s, 5_fps}});

  EXPECT_NEAR(result.time.value(), 2.0, 1e-9);
  // An 80 A launch reaches 5 ft/s in well under 0.2 s, so the error is mostly
  // that first moment.
  EXPECT_GT(result.rmsSpeedError, 0_fps);
  EXPECT_LT(result.rmsSpeedError, 1.5_fps);
  EXPECT_NEAR(result.distance.value(), 10.0, 1.0);
  EXPECT_DOUBLE_EQ(result.ratioTravel, 0.0);
  EXPECT_GT(result.energy, 0_ftlbf);
  EXPECT_LE(result.peakCurrent.value(), 80.0 + 1e-6);
}

TEST(DriveProfileSimTest, ReversingProfileComesBack) {
  auto module = MakeFixed();
  sim::DriveProfileConfig config;
  config.recordTrace = true;
  auto result = sim::RunDriveProfile(
      module, {{1_s, 8_fps}, {0.5_s, 0_fps}, {1_s, -8_fps}, {0.5_s, 0_fps}},
      config);

  EXPECT_NEAR(result.distance.value(), 0.0, 0.5);
  auto slowest = result.trace.front().speed;
  for (const auto& sample : result.trace) {
    slowest = units::math::min(slowest, sample.speed);
  }
  EXPECT_LT(slowest, -7_fps);
}

TEST(DriveProfileSimTest, RecordsTrace) {
  auto module = MakeFixed();
  sim::DriveProfileConfig config;
  config.recordTrace = true;
  auto result =
      sim::RunDriveProfile(module, {{1_s, 6_fps}, {0.5_s, -3_fps}}, config);

  ASSERT_EQ(result.trace.size(), 75u);  // 1.5 s at 20 ms
  EXPECT_NEAR(result.trace.back().time.value(), result.time.value(), 1e-9);
  EXPECT_EQ(result.trace.front().commandedSpeed, 6_fps);
  EXPECT_EQ(result.trace.back().commandedSpeed, -3_fps);
  EXPECT_EQ(result.trace.back().distance, result.distance);
  EXPECT_DOUBLE_EQ(result.trace.back().energy.value(), result.energy.value());
  EXPECT_DOUBLE_EQ(result.trace.front().ratio, 1.0);
}

TEST(DriveProfileSimTest, ScalesEnergyByModuleCount) {
  auto one = MakeFixed();
  auto four = MakeFixed();
  sim::DriveProfileConfig single;
  single.moduleCount = 1;
  auto oneResult = sim::RunDriveProfile(one, {{1_s, 10_fps}}, single);
  auto fourResult = sim::RunDriveProfile(four, {{1_s, 10_fps}});
  EXPECT_NEAR(fourResult.energy.value(), 4 * oneResult.energy.value(), 1e-6);
}

TEST(DriveProfileSimTest, EnergyGrowsWithCycles) {
  GaitModuleConfig config;
  auto oneModule = MakeFixed();
  auto twoModule = MakeFixed();
  auto one = sim::RunDriveProfile(
      oneModule, sim::MatchCycleProfile(config.maxWheelSpeed, 1));
  auto two = sim::RunDriveProfile(
      twoModule, sim::MatchCycleProfile(config.maxWheelSpeed, 2));
  EXPECT_NEAR(two.time.value(), 2 * one.time.value(), 1e-9);
  EXPECT_GT(two.energy, one.energy * 1.5);
}

TEST(DriveProfileSimTest, CVTRatioMovesThroughAMatchCycle) {
  GaitModuleConfig config;
  auto rig = test::MakeCVTRig(config, test::TestCVTConfig(), nullptr,
                              RobotConstants(config));
  auto result = sim::RunDriveProfile(
      *rig.module, sim::MatchCycleProfile(config.maxWheelSpeed, 1));

  EXPECT_GT(result.ratioTravel, 0.0);
  EXPECT_GT(result.energy, 0_ftlbf);
  EXPECT_LE(result.peakCurrent.value(), 80.0 + 1e-6);
  EXPECT_LT(result.rmsSpeedError, config.maxWheelSpeed / 2);
}
