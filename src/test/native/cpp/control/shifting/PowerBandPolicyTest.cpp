// Copyright (c) 2026 Quantum Wind
// SPDX-License-Identifier: BSD-3-Clause

#include <cmath>

#include <gtest/gtest.h>

#include "gaitlib/control/shifting/PowerBandPolicy.h"
#include "gaitlib/drive/Kinematics.h"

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

TEST(PowerBandPolicyTest, PowerBandSaturatesAtTorqueEndWhenStopped) {
  PowerBandPolicy policy{GaitModuleConfig{}, 4774.6_rpm};
  EXPECT_TRUE(std::isinf(policy.Calculate(AtSpeed(0_fps))));
}

TEST(PowerBandPolicyTest, PowerBandHoldsTargetMotorSpeed) {
  GaitModuleConfig config;
  PowerBandPolicy policy{config, 3819.7_rpm};
  auto wheelSpeed = MotorToWheelSpeed(3819.7_rpm, 1.25, config);

  double ratio = policy.Calculate(AtSpeed(wheelSpeed));
  EXPECT_NEAR(ratio, 1.25, 1e-9);
  EXPECT_DOUBLE_EQ(policy.Calculate(AtSpeed(-wheelSpeed)), ratio);
}
