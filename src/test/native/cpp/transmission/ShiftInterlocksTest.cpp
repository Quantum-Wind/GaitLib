// Copyright (c) 2026 Quantum Wind
// SPDX-License-Identifier: BSD-3-Clause

#include <cmath>

#include <gtest/gtest.h>

#include "gaitlib/transmission/ShiftInterlocks.h"

using namespace gaitlib;

TEST(ShiftInterlocksTest, UnlimitedCurrentByDefault) {
  TransmissionContext context;
  context.driveCurrent = 1000_A;
  EXPECT_TRUE(CurrentAllowsShift(context, ShiftInterlocks{6000_rpm}));
}

TEST(ShiftInterlocksTest, BlocksShiftAboveCurrentLimit) {
  ShiftInterlocks interlocks{6000_rpm};
  interlocks.maxShiftCurrent = 40_A;
  TransmissionContext context;

  context.driveCurrent = 39_A;
  EXPECT_TRUE(CurrentAllowsShift(context, interlocks));
  context.driveCurrent = 41_A;
  EXPECT_FALSE(CurrentAllowsShift(context, interlocks));
  context.driveCurrent = -41_A;
  EXPECT_FALSE(CurrentAllowsShift(context, interlocks));
}

TEST(ShiftInterlocksTest, OverRevCeilingScalesWithMotorSpeed) {
  ShiftInterlocks interlocks{6000_rpm};
  interlocks.maxMotorSpeed = 5729.6_rpm;
  TransmissionContext context;

  context.driveMotorVelocity = 2864.8_rpm;
  EXPECT_DOUBLE_EQ(MaxRatioBeforeOverRev(1.0, context, interlocks), 2.0);
  context.driveMotorVelocity = -2864.8_rpm;
  EXPECT_DOUBLE_EQ(MaxRatioBeforeOverRev(1.5, context, interlocks), 3.0);
}

TEST(ShiftInterlocksTest, NoOverRevCeilingAtStandstill) {
  TransmissionContext context;
  ShiftInterlocks interlocks{6000_rpm};
  EXPECT_TRUE(std::isinf(MaxRatioBeforeOverRev(1.0, context, interlocks)));
}
