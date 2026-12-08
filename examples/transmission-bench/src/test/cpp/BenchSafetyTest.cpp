// Copyright (c) 2026 Quantum Wind
// SPDX-License-Identifier: BSD-3-Clause

#include <gtest/gtest.h>

#include "BenchSafety.h"

using gaitlib::ShiftState;

namespace {
BenchSafety Safety() { return BenchSafety{{6000_rpm, 0.2, 0.1_s, 175_degF}}; }

SafetyStatus Running() {
  SafetyStatus status;
  status.inputSpeed = 3000_rpm;
  status.outputSpeed = 1500_rpm;
  status.inputSetpoint = 3000_rpm;
  return status;
}
}  // namespace

TEST(BenchSafetyTest, FineWhileInsideLimits) {
  auto safety = Safety();
  EXPECT_FALSE(safety.Check(Running()));
  EXPECT_FALSE(safety.GetTrip());
}

TEST(BenchSafetyTest, TripsOnOverspeedAndStaysTripped) {
  auto safety = Safety();
  auto status = Running();
  status.outputSpeed = -6500_rpm;
  EXPECT_EQ(safety.Check(status), "shaft overspeed");
  EXPECT_EQ(safety.Check(Running()), "shaft overspeed");
  safety.Reset();
  EXPECT_FALSE(safety.Check(Running()));

  status = Running();
  status.inputSpeed = 6500_rpm;
  EXPECT_EQ(safety.Check(status), "shaft overspeed");
}

TEST(BenchSafetyTest, TripsOnAStallThatLasts) {
  auto safety = Safety();
  auto stalled = Running();
  stalled.inputSpeed = 100_rpm;
  for (int i = 0; i < 4; ++i) {
    EXPECT_FALSE(safety.Check(stalled));
  }
  EXPECT_FALSE(safety.Check(Running()));  // recovered: timer restarts
  for (int i = 0; i < 4; ++i) {
    EXPECT_FALSE(safety.Check(stalled));
  }
  EXPECT_EQ(safety.Check(stalled), "input stalled");

  // Not driving: a stopped input isn't a stall.
  safety.Reset();
  SafetyStatus idle;
  for (int i = 0; i < 10; ++i) {
    EXPECT_FALSE(safety.Check(idle));
  }
}

TEST(BenchSafetyTest, TripsOnLoadCellAndTransmissionFaults) {
  auto safety = Safety();
  auto status = Running();
  status.loadCellConnected = false;
  EXPECT_EQ(safety.Check(status), "load cell disconnected");

  safety.Reset();
  status = Running();
  status.shiftState = ShiftState::kFault;
  EXPECT_EQ(safety.Check(status), "transmission fault");
}

TEST(BenchSafetyTest, TripsWhenAMotorOverheats) {
  auto safety = Safety();
  auto status = Running();
  status.inputTemperature = 175_degF;
  EXPECT_FALSE(safety.Check(status));  // at the limit is fine
  status.loadTemperature = 176_degF;
  EXPECT_EQ(safety.Check(status), "motor overheated");
  safety.Reset();
  status = Running();
  status.inputTemperature = 180_degF;
  EXPECT_EQ(safety.Check(status), "motor overheated");
}
