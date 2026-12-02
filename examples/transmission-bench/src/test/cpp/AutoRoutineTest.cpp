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
}

TEST(AutoRoutineTest, DoNothingHasNoPoints) {
  EXPECT_TRUE(AutoRoutinePoints(AutoRoutine::kNone).empty());
  // The traction limit runs TractionGrid() points instead.
  EXPECT_TRUE(AutoRoutinePoints(AutoRoutine::kTractionLimit).empty());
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

TEST(AutoRoutineTest, SingleRatioSweepCoversSpeedsAndLoadsAtTheFixedRatio) {
  auto points = AutoRoutinePoints(AutoRoutine::kSingleRatioSweep);
  EXPECT_EQ(points.size(), bench::SweepInputSpeeds().size() *
                               bench::SweepLoadTorques().size());
  for (const auto& point : points) {
    EXPECT_DOUBLE_EQ(point.ratio, bench::kFixedRatio);
  }
}

TEST(AutoRoutineTest, FixedMechanismSweepsOnlyItsRatio) {
  EXPECT_EQ(MechanismName(Mechanism::kFixed), "Fixed-ratio");
  EXPECT_EQ(bench::SweepRatios(Mechanism::kFixed),
            std::vector<double>{bench::kFixedRatio});
}
