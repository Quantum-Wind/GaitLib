// Copyright (c) 2026 Quantum Wind
// SPDX-License-Identifier: BSD-3-Clause

#include <gtest/gtest.h>

#include "gaitlib/control/shifting/ManualPolicy.h"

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

TEST(ManualPolicyTest, ManualReturnsSetRatio) {
  ManualPolicy policy;
  EXPECT_DOUBLE_EQ(policy.GetRatio(), 1.0);
  policy.SetRatio(1.7);
  EXPECT_DOUBLE_EQ(policy.GetRatio(), 1.7);
  EXPECT_DOUBLE_EQ(policy.Calculate(AtSpeed(9.84_fps)), 1.7);
}
