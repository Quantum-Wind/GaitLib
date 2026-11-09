// Copyright (c) 2026 Quantum Wind
// SPDX-License-Identifier: BSD-3-Clause

#include <stdexcept>

#include <gtest/gtest.h>

#include "gaitlib/control/shifting/SpeedThresholdPolicy.h"

using namespace gaitlib;

namespace {
ShiftContext AtSpeed(units::feet_per_second_t speed,
                     units::volt_t battery = 12_V) {
  ShiftContext context;
  context.wheelSpeed = speed;
  context.batteryVoltage = battery;
  return context;
}
}  // namespace

TEST(SpeedThresholdPolicyTest, SpeedThresholdRejectsMismatchedLists) {
  EXPECT_THROW((SpeedThresholdPolicy{{}, {}}), std::invalid_argument);
  EXPECT_THROW((SpeedThresholdPolicy{{2.0, 1.0}, {}}), std::invalid_argument);
}

TEST(SpeedThresholdPolicyTest, SpeedThresholdShiftsWithHysteresis) {
  SpeedThresholdPolicy policy{{2.0, 1.0}, {6.56_fps}, 1.31_fps};
  EXPECT_DOUBLE_EQ(policy.Calculate(AtSpeed(6.89_fps)), 2.0);
  EXPECT_DOUBLE_EQ(policy.Calculate(AtSpeed(7.55_fps)), 1.0);
  EXPECT_DOUBLE_EQ(policy.Calculate(AtSpeed(-6.23_fps)), 1.0);
  EXPECT_DOUBLE_EQ(policy.Calculate(AtSpeed(5.58_fps)), 2.0);
}

TEST(SpeedThresholdPolicyTest, SpeedThresholdJumpsSeveralRatios) {
  SpeedThresholdPolicy policy{{3.0, 2.0, 1.0}, {3.28_fps, 6.56_fps}};
  EXPECT_DOUBLE_EQ(policy.Calculate(AtSpeed(16.4_fps)), 1.0);
  EXPECT_DOUBLE_EQ(policy.Calculate(AtSpeed(0_fps)), 3.0);
}
