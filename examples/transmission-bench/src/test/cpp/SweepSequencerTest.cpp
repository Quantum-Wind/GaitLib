// Copyright (c) 2026 Quantum Wind
// SPDX-License-Identifier: BSD-3-Clause

#include <gtest/gtest.h>

#include "SweepSequencer.h"

using gaitlib::ShiftState;

namespace {
SweepTiming Timing() {
  return {0.1_s, 0.2_s, 1_s, 50_rpm, foot_pounds_per_second_t{50.0}};
}

/** Runs `loops` updates with the bench doing exactly what it's told. */
void Follow(SweepSequencer& sweep, int loops,
            ShiftState state = ShiftState::kEngaged) {
  for (int i = 0; i < loops; ++i) {
    sweep.Update({state, sweep.GetSetpoint().inputSpeed, 20_ms});
  }
}
}  // namespace

TEST(SweepSequencerTest, GridIsRatioMajor) {
  auto grid = SweepGrid({2.0, 1.0}, {1000_rpm, 2000_rpm}, {1_ftlb});
  ASSERT_EQ(grid.size(), 4u);
  EXPECT_DOUBLE_EQ(grid[1].ratio, 2.0);
  EXPECT_DOUBLE_EQ(grid[1].inputSpeed.value(), 2000);
  EXPECT_DOUBLE_EQ(grid[2].ratio, 1.0);
}

TEST(SweepSequencerTest, EmptySweepIsDone) {
  SweepSequencer sweep{{}, Timing()};
  EXPECT_TRUE(sweep.IsDone());
  sweep.Update({});
  EXPECT_EQ(sweep.GetSetpoint().inputSpeed, 0_rpm);
  EXPECT_EQ(sweep.GetPhaseName(), "Done");
}

TEST(SweepSequencerTest, ShiftsLoadsSettlesThenMeasures) {
  SweepSequencer sweep{{{1.5, 3000_rpm, 2_ftlb}}, Timing()};
  EXPECT_EQ(sweep.GetPhaseName(), "Shift");

  // Not engaged yet: keep waiting, unloaded, at speed.
  sweep.Update({ShiftState::kShifting, 3000_rpm, 20_ms});
  EXPECT_EQ(sweep.GetPhaseName(), "Shift");
  EXPECT_DOUBLE_EQ(sweep.GetSetpoint().ratio, 1.5);
  EXPECT_EQ(sweep.GetSetpoint().inputSpeed, 3000_rpm);
  EXPECT_EQ(sweep.GetSetpoint().loadTorque, 0_ftlb);
  // Engaged but still spinning up.
  sweep.Update({ShiftState::kEngaged, 2000_rpm, 20_ms});
  EXPECT_EQ(sweep.GetPhaseName(), "Shift");
  sweep.Update({ShiftState::kEngaged, 2980_rpm, 20_ms});
  EXPECT_EQ(sweep.GetPhaseName(), "Load");

  // 50 ft-lb/s: 1 ft-lb per loop, so two loops to 2 ft-lb.
  Follow(sweep, 1);
  EXPECT_NEAR(sweep.GetSetpoint().loadTorque.value(), 1.0, 1e-9);
  Follow(sweep, 1);
  EXPECT_EQ(sweep.GetPhaseName(), "Settle");
  EXPECT_FALSE(sweep.IsMeasuring());

  Follow(sweep, 5);  // 0.1 s settle
  EXPECT_TRUE(sweep.IsMeasuring());
  EXPECT_FALSE(sweep.TakeFinished());
  Follow(sweep, 9);
  EXPECT_TRUE(sweep.IsMeasuring());
  Follow(sweep, 1);  // 0.2 s measure

  auto finished = sweep.TakeFinished();
  ASSERT_TRUE(finished);
  EXPECT_EQ(finished->index, 0u);
  EXPECT_TRUE(finished->measured);
  EXPECT_TRUE(finished->failedPhase.empty());
  EXPECT_FALSE(sweep.TakeFinished());  // reported once
  EXPECT_TRUE(sweep.IsDone());
  Follow(sweep, 1);
  EXPECT_EQ(sweep.GetSetpoint().loadTorque, 0_ftlb);
}

TEST(SweepSequencerTest, UnloadsBeforeTheNextShift) {
  SweepSequencer sweep{{{2.0, 1000_rpm, 2_ftlb}, {1.0, 1000_rpm, 1_ftlb}},
                       Timing()};
  Follow(sweep, 1 + 2 + 5 + 10);
  ASSERT_TRUE(sweep.TakeFinished());
  EXPECT_EQ(sweep.GetPointIndex(), 1u);
  EXPECT_EQ(sweep.GetPointCount(), 2u);

  // Ramps down before it may leave the shift phase.
  Follow(sweep, 1);
  EXPECT_NEAR(sweep.GetSetpoint().loadTorque.value(), 1.0, 1e-9);
  EXPECT_EQ(sweep.GetPhaseName(), "Shift");
  Follow(sweep, 1);
  EXPECT_EQ(sweep.GetSetpoint().loadTorque, 0_ftlb);
  EXPECT_EQ(sweep.GetPhaseName(), "Load");
}

TEST(SweepSequencerTest, SkipsAPointThatTimesOut) {
  SweepSequencer sweep{{{2.0, 1000_rpm, 1_ftlb}, {1.0, 1000_rpm, 1_ftlb}},
                       Timing()};
  Follow(sweep, 49, ShiftState::kShifting);
  EXPECT_FALSE(sweep.TakeFinished());
  Follow(sweep, 1, ShiftState::kShifting);  // 1 s

  auto finished = sweep.TakeFinished();
  ASSERT_TRUE(finished);
  EXPECT_FALSE(finished->measured);
  EXPECT_EQ(finished->failedPhase, "Shift");
  EXPECT_EQ(sweep.GetPointIndex(), 1u);
  EXPECT_DOUBLE_EQ(sweep.GetSetpoint().ratio, 2.0);  // until the next update
  Follow(sweep, 1);
  EXPECT_DOUBLE_EQ(sweep.GetSetpoint().ratio, 1.0);
}

TEST(SweepSequencerTest, LoadPhaseTimesOutToo) {
  auto timing = Timing();
  timing.loadRampRate = foot_pounds_per_second_t{0.1};
  SweepSequencer sweep{{{1.0, 1000_rpm, 5_ftlb}}, timing};
  Follow(sweep, 1);
  EXPECT_EQ(sweep.GetPhaseName(), "Load");
  Follow(sweep, 50);
  auto finished = sweep.TakeFinished();
  ASSERT_TRUE(finished);
  EXPECT_EQ(finished->failedPhase, "Load");
  EXPECT_TRUE(sweep.IsDone());
}

TEST(SweepSequencerTest, FlagsPointsTheBenchCantRun) {
  BenchLimits limits{6000_rpm, 1_ftlb, 1_ftlb, 0.8};
  EXPECT_FALSE(WhyUnreachable({2.0, 3000_rpm, 0.5_ftlb}, limits));
  // At the limit is still fine.
  EXPECT_FALSE(WhyUnreachable({0.5, 3000_rpm, 0_ftlb}, limits));
  EXPECT_FALSE(WhyUnreachable({1.0, 1000_rpm, 0.8_ftlb}, limits));

  EXPECT_EQ(WhyUnreachable({0.0, 1000_rpm, 0_ftlb}, limits),
            "ratio not positive");
  EXPECT_EQ(WhyUnreachable({2.0, 6500_rpm, 0_ftlb}, limits),
            "input overspeed");
  // Overdrive: the output turns faster than the input.
  EXPECT_EQ(WhyUnreachable({0.5, 3100_rpm, 0_ftlb}, limits),
            "output overspeed");
  EXPECT_EQ(WhyUnreachable({2.0, 1000_rpm, 1.5_ftlb}, limits),
            "load beyond the load motor");
  // 0.5 ft-lb out at 0.5 and 80% needs 1.25 ft-lb in.
  EXPECT_EQ(WhyUnreachable({0.5, 1000_rpm, -0.5_ftlb}, limits),
            "load beyond the input motor");
}
