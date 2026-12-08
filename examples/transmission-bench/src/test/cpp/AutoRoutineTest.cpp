// Copyright (c) 2026 Quantum Wind
// SPDX-License-Identifier: BSD-3-Clause

#include <gtest/gtest.h>

#include "AutoRoutine.h"

TEST(AutoRoutineTest, NamesEachRoutine) {
  EXPECT_EQ(AutoRoutineName(AutoRoutine::kNone), "Do nothing");
  EXPECT_EQ(AutoRoutineName(AutoRoutine::kSpinUpCheck), "Spin-up check");
  EXPECT_EQ(AutoRoutineName(AutoRoutine::kSingleRatioSweep),
            "Single-ratio sweep");
  EXPECT_EQ(AutoRoutineFileName(AutoRoutine::kNone), "none");
  EXPECT_EQ(AutoRoutineFileName(AutoRoutine::kSpinUpCheck), "spin-up-check");
  EXPECT_EQ(AutoRoutineFileName(AutoRoutine::kSingleRatioSweep),
            "single-ratio-sweep");
  EXPECT_EQ(AutoRoutineName(AutoRoutine::kTractionLimit), "Traction limit");
  EXPECT_EQ(AutoRoutineFileName(AutoRoutine::kTractionLimit),
            "traction-limit");
  EXPECT_EQ(AutoRoutineName(AutoRoutine::kShiftTest), "Shift test (two-speed)");
  EXPECT_EQ(AutoRoutineFileName(AutoRoutine::kShiftTest), "shift-test");
  EXPECT_EQ(AutoRoutineName(AutoRoutine::kServoHome), "Servo home");
  EXPECT_EQ(AutoRoutineFileName(AutoRoutine::kServoHome), "servo-home");
  EXPECT_EQ(AutoRoutineName(AutoRoutine::kServoMin), "Servo start (0 deg)");
  EXPECT_EQ(AutoRoutineName(AutoRoutine::kServoMax), "Servo end (320 deg)");
}

TEST(AutoRoutineTest, DoNothingHasNoPoints) {
  EXPECT_TRUE(AutoRoutinePoints(AutoRoutine::kNone).empty());
  // The traction limit runs TractionGrid() points instead.
  EXPECT_TRUE(AutoRoutinePoints(AutoRoutine::kTractionLimit).empty());
  EXPECT_TRUE(AutoRoutinePoints(AutoRoutine::kShiftTest).empty());
  EXPECT_TRUE(AutoRoutinePoints(AutoRoutine::kServoHome).empty());
  EXPECT_TRUE(AutoRoutinePoints(AutoRoutine::kServoMin).empty());
  EXPECT_TRUE(AutoRoutinePoints(AutoRoutine::kServoMax).empty());
}

TEST(AutoRoutineTest, ServoRoutinesGoToTheMiddleAndEnds) {
  EXPECT_EQ(AutoRoutineServoPosition(AutoRoutine::kServoHome), 0.5);
  EXPECT_EQ(AutoRoutineServoPosition(AutoRoutine::kServoMin), 0.0);
  EXPECT_EQ(AutoRoutineServoPosition(AutoRoutine::kServoMax), 1.0);
  EXPECT_FALSE(AutoRoutineServoPosition(AutoRoutine::kSingleRatioSweep));
  EXPECT_FALSE(AutoRoutineServoPosition(AutoRoutine::kNone));
}

TEST(AutoRoutineTest, SpinUpCheckStepsSpeedsWithoutLoad) {
  auto points = AutoRoutinePoints(AutoRoutine::kSpinUpCheck);
  auto speeds = bench::SpinUpSpeeds();
  ASSERT_EQ(points.size(), speeds.size());
  for (size_t i = 0; i < points.size(); ++i) {
    EXPECT_DOUBLE_EQ(points[i].ratio, bench::kFixedRatio);
    EXPECT_EQ(points[i].inputSpeed, speeds[i]);
    EXPECT_EQ(points[i].loadTorque, 0_ftlb);
  }
}

TEST(AutoRoutineTest, SingleRatioSweepCoversVoltagesAndLoadsAtTheFixedRatio) {
  auto points = AutoRoutinePoints(AutoRoutine::kSingleRatioSweep);
  EXPECT_EQ(points.size(), static_cast<size_t>(bench::kSweepRatioCount *
                                               bench::kSweepRatioCount));
  for (const auto& point : points) {
    EXPECT_DOUBLE_EQ(point.ratio, bench::kFixedRatio);
    EXPECT_TRUE(point.inputVoltage);
    EXPECT_FALSE(WhyUnreachable(point, SweepLimits()));
  }
}

TEST(AutoRoutineTest, CVTSweepCoversEveryRatioFully) {
  auto ratios = bench::SweepRatios(Mechanism::kCVT);
  ASSERT_EQ(ratios.size(), static_cast<size_t>(bench::kSweepRatioCount));
  EXPECT_GE(bench::kSweepRatioCount, 10);
  EXPECT_DOUBLE_EQ(ratios.front(), bench::CVTConfig().maxRatio);
  EXPECT_DOUBLE_EQ(ratios.back(), bench::CVTConfig().minRatio);

  // Every ratio reachable, every point inside the limits: nothing skipped.
  auto points = EfficiencySweepPoints(ratios);
  EXPECT_EQ(points.size(), ratios.size() * bench::kSweepRatioCount *
                               bench::kSweepRatioCount);
  for (const auto& point : points) {
    auto why = WhyUnreachable(point, SweepLimits());
    EXPECT_FALSE(why) << point.ratio << ", " << point.inputVoltage->value()
                      << " V, " << point.loadTorque.value()
                      << " ft-lb: " << *why;
  }
}

TEST(AutoRoutineTest, FixedMechanismSweepsOnlyItsRatio) {
  EXPECT_EQ(MechanismName(Mechanism::kFixed), "Fixed-ratio");
  EXPECT_EQ(bench::SweepRatios(Mechanism::kFixed),
            std::vector<double>{bench::kFixedRatio});
}
