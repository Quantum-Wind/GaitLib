// Copyright (c) 2026 Quantum Wind
// SPDX-License-Identifier: BSD-3-Clause

#include <gtest/gtest.h>

#include "gaitlib/drive/Kinematics.h"

using namespace gaitlib;

TEST(KinematicsTest, MotorWheelRoundTrip) {
  GaitModuleConfig config;
  for (double ratio : {0.5, 1.0, 2.0}) {
    auto motorSpeed = WheelToMotorSpeed(9.84_fps, ratio, config);
    EXPECT_NEAR(MotorToWheelSpeed(motorSpeed, ratio, config).value(), 9.84,
                1e-9);
  }
}

TEST(KinematicsTest, HigherRatioNeedsFasterMotor) {
  GaitModuleConfig config;
  auto low = WheelToMotorSpeed(6.56_fps, 0.5, config);
  auto high = WheelToMotorSpeed(6.56_fps, 2.0, config);
  EXPECT_NEAR((high / low).value(), 4.0, 1e-9);
}

TEST(KinematicsTest, EstimatesRatioFromEncoders) {
  GaitModuleConfig config;
  // 1000 RPM at the wheel through 5 * 1.5 is 7500 RPM at the motor.
  auto estimate = EstimateRatio(7500_rpm, 1000_rpm, config);
  ASSERT_TRUE(estimate.has_value());
  EXPECT_NEAR(*estimate, 1.5, 1e-9);

  auto reversed = EstimateRatio(-7500_rpm, -1000_rpm, config);
  ASSERT_TRUE(reversed.has_value());
  EXPECT_NEAR(*reversed, 1.5, 1e-9);
}

TEST(KinematicsTest, NoEstimateNearStandstill) {
  GaitModuleConfig config;
  EXPECT_FALSE(EstimateRatio(95.5_rpm, 9.5_rpm, config).has_value());
  EXPECT_FALSE(EstimateRatio(95.5_rpm, -9.5_rpm, config).has_value());
}
