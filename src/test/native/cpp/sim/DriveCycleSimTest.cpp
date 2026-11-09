// Copyright (c) 2026 Quantum Wind
// SPDX-License-Identifier: BSD-3-Clause

#include <algorithm>
#include <limits>
#include <memory>

#include <gtest/gtest.h>

#include "TestModules.h"
#include "gaitlib/control/shifting/MPCPolicy.h"
#include "gaitlib/control/shifting/RatioSearchPolicy.h"
#include "gaitlib/sim/DriveCycleSim.h"
#include "gaitlib/transmission/FixedTransmission.h"

using namespace gaitlib;
using gaitlib::test::RobotConstants;

namespace {

GaitModule MakeMk5n() {
  auto config = sim::Mk5nR3Config();
  return GaitModule{
      config,
      std::make_unique<sim::ModuleIOSim>(
          config, std::make_shared<sim::SimGearbox>(), RobotConstants(config)),
      std::make_unique<FixedTransmission>(1.0)};
}

}  // namespace

TEST(DriveCycleSimTest, Mk5nPreset) {
  auto config = sim::Mk5nR3Config();
  EXPECT_DOUBLE_EQ(config.wheelRadius.value(), 2.0);
  EXPECT_DOUBLE_EQ(config.fixedReduction, 5.27);
}

TEST(DriveCycleSimTest, RobotInertiaPerWheel) {
  // 115 lb over 4 wheels, at a 1/6 ft radius.
  EXPECT_NEAR(sim::RobotInertiaPerWheel(115_lb, 4, 2_in).value(), 28.75 / 36.0,
              1e-9);
}

TEST(DriveCycleSimTest, BaselineSprintMatchesHandCalculation) {
  auto module = MakeMk5n();
  auto result = sim::RunDriveCycle(module);

  ASSERT_TRUE(result.completed);
  // Kraken X60 free speed through 5.27:1 on a 2" wheel is ~19.85 ft/s, and an
  // 80 A limit gives ~39 ft/s^2 of launch. 40 ft takes a bit under 2.5 s.
  EXPECT_GT(result.time.value(), 1.8);
  EXPECT_LT(result.time.value(), 3.0);
  EXPECT_LT(result.peakSpeed.value(), 20.0);
  EXPECT_LE(result.peakCurrent.value(), 80.0 + 1e-6);
  EXPECT_GT(result.energy.value(), 0.0);
  EXPECT_TRUE(result.trace.empty());
  // The module is stopped afterwards and slows down.
  for (int i = 0; i < 50; ++i) {
    module.Periodic();
  }
  EXPECT_LT(module.GetState().speed, result.peakSpeed / 2);
}

TEST(DriveCycleSimTest, RecordsTrace) {
  auto module = MakeMk5n();
  sim::DriveCycleConfig cycle;
  cycle.recordTrace = true;
  auto result = sim::RunDriveCycle(module, cycle);

  ASSERT_FALSE(result.trace.empty());
  EXPECT_NEAR(result.trace.back().time.value(), result.time.value(), 1e-9);
  EXPECT_GE(result.trace.back().distance, cycle.distance);
  EXPECT_DOUBLE_EQ(result.trace.back().energy.value(), result.energy.value());
  EXPECT_DOUBLE_EQ(result.trace.front().ratio, 1.0);
  EXPECT_EQ(result.trace.front().commandedSpeed,
            sim::Mk5nR3Config().maxWheelSpeed);
  for (size_t i = 1; i < result.trace.size(); ++i) {
    EXPECT_GE(result.trace[i].energy, result.trace[i - 1].energy);
  }
}

TEST(DriveCycleSimTest, ReportsTimeout) {
  auto module = MakeMk5n();
  sim::DriveCycleConfig cycle;
  cycle.timeout = 0.2_s;
  auto result = sim::RunDriveCycle(module, cycle);

  EXPECT_FALSE(result.completed);
  EXPECT_NEAR(result.time.value(), 0.2, 1e-9);
}

TEST(DriveCycleSimTest, GaitCVTCompletesTheCycle) {
  GaitModuleConfig config;
  auto rig = test::MakeCVTRig(config, test::TestCVTConfig(), nullptr,
                              RobotConstants(config));
  auto result = sim::RunDriveCycle(*rig.module);
  EXPECT_TRUE(result.completed);
}

TEST(DriveCycleSimTest, CVTPolicyBeatsEveryFixedRatio) {
  GaitModuleConfig config;
  config.maxWheelSpeed = 22.97_fps;
  auto cvt = test::TestCVTConfig();

  auto best = std::numeric_limits<double>::infinity();
  for (double ratio :
       RatioSearchPolicyConfig::RatioSweep(cvt.minRatio, cvt.maxRatio, 7)) {
    auto gearbox = std::make_shared<sim::SimGearbox>();
    gearbox->engagedRatio = ratio;
    GaitModule fixed{config,
                     std::make_unique<sim::ModuleIOSim>(config, gearbox,
                                                        RobotConstants(config)),
                     std::make_unique<FixedTransmission>(ratio)};
    best = std::min(best, sim::RunDriveCycle(fixed).time.value());
  }

  auto rig = test::MakeCVTRig(config, cvt, nullptr, RobotConstants(config));
  EXPECT_LE(sim::RunDriveCycle(*rig.module).time.value(), best);
}

TEST(DriveCycleSimTest, MPCIsNoSlowerThanPowerBand) {
  GaitModuleConfig config;
  config.maxWheelSpeed = 22.97_fps;
  auto constants = RobotConstants(config);

  auto powerBand =
      test::MakeCVTRig(config, test::TestCVTConfig(), nullptr, constants);
  double powerBandTime = sim::RunDriveCycle(*powerBand.module).time.value();

  MPCPolicyConfig mpc{test::TestDriveModel(config, constants.driveCurrentLimit),
                      0.5, 2.0};
  mpc.solveTimeout = 2_s;  // debug builds solve slowly
  auto rig = test::MakeCVTRig(config, test::TestCVTConfig(),
                              std::make_unique<MPCPolicy>(mpc), constants);
  EXPECT_LE(sim::RunDriveCycle(*rig.module).time.value(), powerBandTime);
}

TEST(DriveCycleSimTest, RatioSearchFollowsTheObjective) {
  GaitModuleConfig config;
  config.maxWheelSpeed = 22.97_fps;
  auto constants = RobotConstants(config);

  auto powerBand =
      test::MakeCVTRig(config, test::TestCVTConfig(), nullptr, constants);
  double powerBandTime = sim::RunDriveCycle(*powerBand.module).time.value();

  RatioSearchPolicyConfig search{
      test::TestDriveModel(config, constants.driveCurrentLimit),
      RatioSearchPolicyConfig::RatioSweep(0.5, 2.0, 16)};
  auto speed =
      test::MakeCVTRig(config, test::TestCVTConfig(),
                       std::make_unique<RatioSearchPolicy>(search), constants);
  auto efficient =
      test::MakeCVTRig(config, test::TestCVTConfig(),
                       std::make_unique<RatioSearchPolicy>(search), constants);
  efficient.module->SetShiftObjective(ShiftObjective::Efficiency());

  auto speedResult = sim::RunDriveCycle(*speed.module);
  auto efficientResult = sim::RunDriveCycle(*efficient.module);
  EXPECT_LE(speedResult.time.value(), powerBandTime);
  EXPECT_LT(efficientResult.energy, speedResult.energy * 0.95);
  EXPECT_GT(efficientResult.time, speedResult.time);
}
