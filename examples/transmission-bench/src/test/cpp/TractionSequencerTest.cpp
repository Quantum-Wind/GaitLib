// Copyright (c) 2026 Quantum Wind
// SPDX-License-Identifier: BSD-3-Clause

#include <optional>

#include <gtest/gtest.h>

#include "TractionSequencer.h"

using gaitlib::ShiftState;

namespace {
TractionSettings Settings() {
  // Settle 0.1 s, reference 0.2 s, 1 s timeout; ramp 1 ft-lb/s (0.02 per
  // loop), unload at 50 ft-lb/s; 10% slip for 0.1 s; no ratio filter.
  return {{0.1_s, 0.2_s, 1_s, 50_rpm, foot_pounds_per_second_t{50.0}},
          0.10,
          0.1_s,
          foot_pounds_per_second_t{1.0},
          0_s,
          60_rpm};
}

// The motor fields only matter at voltage points, which this doesn't use.
BenchLimits Limits() {
  return {6000_rpm, 0.8_ftlb, 0.75_ftlb, 0.8, frc::DCMotor::Falcon500FOC(1),
          1.0,      11_V,     500_rpm};
}

/**
 * Runs `loops` updates with the input at its setpoint and the output turning
 * at `ratio` through it.
 */
void Follow(TractionSequencer& sequencer, int loops, double ratio,
            ShiftState state = ShiftState::kEngaged) {
  for (int i = 0; i < loops; ++i) {
    auto input = sequencer.GetSetpoint().inputSpeed;
    sequencer.Update({state, input, input / ratio, 20_ms});
  }
}

/** Shifts, settles and measures a 4:1 reference at 800 rpm. */
TractionSequencer ReadyToRamp(units::torque::foot_pound_t maxLoad) {
  TractionSequencer sequencer{{{4.0, 800_rpm, maxLoad}}, Settings()};
  Follow(sequencer, 1, 4.0);  // shift: engaged and up to speed
  EXPECT_EQ(sequencer.GetPhaseName(), "Settle");
  Follow(sequencer, 5, 4.0);
  EXPECT_EQ(sequencer.GetPhaseName(), "Reference");
  Follow(sequencer, 10, 4.0);
  EXPECT_EQ(sequencer.GetPhaseName(), "Ramp");
  return sequencer;
}
}  // namespace

TEST(TractionSequencerTest, GridCapsTheLoadAtWhatTheMotorsCanDo) {
  auto grid = TractionGrid({2.0, 0.5}, {500_rpm, 4000_rpm}, Limits());
  // 4,000 rpm at 0.5 is 8,000 rpm out: left out.
  ASSERT_EQ(grid.size(), 3u);
  // At 2:1 the load motor is the limit.
  EXPECT_EQ(grid[0].maxLoad, 0.75_ftlb);
  // At 0.5:1 the input is: 0.8 x 0.5 x 0.8.
  EXPECT_NEAR(grid[2].maxLoad.value(), 0.32, 1e-9);
  EXPECT_DOUBLE_EQ(grid[2].ratio, 0.5);
}

TEST(TractionSequencerTest, EmptySweepIsDone) {
  TractionSequencer sequencer{{}, Settings()};
  EXPECT_TRUE(sequencer.IsDone());
  sequencer.Update({});
  EXPECT_EQ(sequencer.GetSetpoint().inputSpeed, 0_rpm);
  EXPECT_EQ(sequencer.GetPhaseName(), "Done");
  EXPECT_FALSE(sequencer.TakeFinished());
}

TEST(TractionSequencerTest, WaitsForEngagedAndSpeedUnloaded) {
  TractionSequencer sequencer{{{4.0, 800_rpm, 0.5_ftlb}}, Settings()};
  sequencer.Update({ShiftState::kShifting, 800_rpm, 200_rpm, 20_ms});
  EXPECT_EQ(sequencer.GetPhaseName(), "Shift");
  sequencer.Update({ShiftState::kEngaged, 500_rpm, 125_rpm, 20_ms});
  EXPECT_EQ(sequencer.GetPhaseName(), "Shift");
  EXPECT_EQ(sequencer.GetSetpoint().loadTorque, 0_ftlb);
  EXPECT_DOUBLE_EQ(sequencer.GetSetpoint().ratio, 4.0);
  EXPECT_EQ(sequencer.GetSetpoint().inputSpeed, 800_rpm);
}

TEST(TractionSequencerTest, FindsTheLoadWhereSlipStarts) {
  auto sequencer = ReadyToRamp(0.5_ftlb);
  Follow(sequencer, 10, 4.0);  // up to 0.2 ft-lb, no slip
  EXPECT_NEAR(sequencer.GetSetpoint().loadTorque.value(), 0.2, 1e-9);
  EXPECT_NEAR(*sequencer.GetSlip(), 0.0, 1e-9);
  EXPECT_FALSE(sequencer.IsSlipping());

  // 5:1 is 20% slip against 4:1.
  Follow(sequencer, 1, 5.0);
  EXPECT_TRUE(sequencer.IsSlipping());
  EXPECT_NEAR(*sequencer.GetSlip(), 0.2, 1e-9);
  Follow(sequencer, 3, 5.0);
  EXPECT_FALSE(sequencer.TakeFinished());
  Follow(sequencer, 1, 5.0);  // 0.1 s past the threshold

  auto result = sequencer.TakeFinished();
  ASSERT_TRUE(result);
  EXPECT_EQ(result->outcome, TractionOutcome::kSlipped);
  EXPECT_NEAR(*result->referenceRatio, 4.0, 1e-9);
  EXPECT_NEAR(result->slipLoad->value(), 0.22, 1e-9);
  EXPECT_NEAR(result->peakLoad.value(), 0.30, 1e-9);
  EXPECT_TRUE(result->failedPhase.empty());
  EXPECT_TRUE(sequencer.IsDone());
}

TEST(TractionSequencerTest, ABriefSlipDoesntCount) {
  auto sequencer = ReadyToRamp(0.5_ftlb);
  Follow(sequencer, 3, 5.0);
  Follow(sequencer, 1, 4.0);
  Follow(sequencer, 3, 5.0);
  EXPECT_FALSE(sequencer.TakeFinished());
  EXPECT_EQ(sequencer.GetPhaseName(), "Ramp");
}

TEST(TractionSequencerTest, StoppedOutputIsCompleteSlip) {
  auto sequencer = ReadyToRamp(0.5_ftlb);
  sequencer.Update({ShiftState::kEngaged, 800_rpm, 10_rpm, 20_ms});
  EXPECT_DOUBLE_EQ(*sequencer.GetSlip(), 1.0);
  EXPECT_TRUE(sequencer.IsSlipping());
}

TEST(TractionSequencerTest, HoldingTheMaxLoadEndsThePoint) {
  auto sequencer = ReadyToRamp(0.1_ftlb);
  Follow(sequencer, 4, 4.0);  // still ramping
  EXPECT_FALSE(sequencer.TakeFinished());
  std::optional<TractionResult> result;
  for (int i = 0; i < 10 && !result; ++i) {
    Follow(sequencer, 1, 4.0);
    result = sequencer.TakeFinished();
  }
  ASSERT_TRUE(result);
  EXPECT_EQ(result->outcome, TractionOutcome::kHeld);
  EXPECT_FALSE(result->slipLoad);
  EXPECT_NEAR(result->peakLoad.value(), 0.1, 1e-9);
}

TEST(TractionSequencerTest, InputThatCantHoldSpeedEndsThePoint) {
  auto sequencer = ReadyToRamp(0.5_ftlb);
  for (int i = 0; i < 5; ++i) {
    sequencer.Update({ShiftState::kEngaged, 700_rpm, 175_rpm, 20_ms});
  }
  auto result = sequencer.TakeFinished();
  ASSERT_TRUE(result);
  EXPECT_EQ(result->outcome, TractionOutcome::kInputSlowed);

  // A dip that recovers doesn't count.
  auto other = ReadyToRamp(0.5_ftlb);
  other.Update({ShiftState::kEngaged, 700_rpm, 175_rpm, 20_ms});
  Follow(other, 1, 4.0);
  other.Update({ShiftState::kEngaged, 700_rpm, 175_rpm, 20_ms});
  EXPECT_FALSE(other.TakeFinished());
}

TEST(TractionSequencerTest, NoOutputGivesNoReference) {
  TractionSequencer sequencer{{{4.0, 800_rpm, 0.5_ftlb}}, Settings()};
  Follow(sequencer, 6, 4.0);
  for (int i = 0; i < 10; ++i) {
    sequencer.Update({ShiftState::kEngaged, 800_rpm, 0_rpm, 20_ms});
  }
  auto result = sequencer.TakeFinished();
  ASSERT_TRUE(result);
  EXPECT_EQ(result->outcome, TractionOutcome::kSkipped);
  EXPECT_EQ(result->failedPhase, "Reference");
  EXPECT_FALSE(result->referenceRatio);
}

TEST(TractionSequencerTest, ShiftThatNeverEngagesTimesOut) {
  TractionSequencer sequencer{{{4.0, 800_rpm, 0.5_ftlb},
                               {2.0, 800_rpm, 0.5_ftlb}},
                              Settings()};
  Follow(sequencer, 50, 4.0, ShiftState::kShifting);
  auto result = sequencer.TakeFinished();
  ASSERT_TRUE(result);
  EXPECT_EQ(result->outcome, TractionOutcome::kSkipped);
  EXPECT_EQ(result->failedPhase, "Shift");
  EXPECT_EQ(sequencer.GetPointIndex(), 1u);
  EXPECT_EQ(sequencer.GetPointCount(), 2u);
}

TEST(TractionSequencerTest, RampThatNeverEndsTimesOut) {
  // A hold longer than the timeout: the 0.5 s ramp plus the 1 s timeout runs
  // out before the 2 s at the max load counts as holding it.
  auto settings = Settings();
  settings.slipHoldTime = 2_s;
  TractionSequencer sequencer{{{4.0, 800_rpm, 0.5_ftlb}}, settings};
  Follow(sequencer, 16, 4.0);
  ASSERT_EQ(sequencer.GetPhaseName(), "Ramp");
  Follow(sequencer, 74, 4.0);
  EXPECT_FALSE(sequencer.TakeFinished());
  Follow(sequencer, 1, 4.0);  // 1.5 s
  auto result = sequencer.TakeFinished();
  ASSERT_TRUE(result);
  EXPECT_EQ(result->outcome, TractionOutcome::kSkipped);
  EXPECT_EQ(result->failedPhase, "Ramp");
}

TEST(TractionSequencerTest, UnloadsAtTheOldRatioBeforeTheNextPoint) {
  TractionSequencer sequencer{{{4.0, 800_rpm, 0.5_ftlb},
                               {2.0, 500_rpm, 0.5_ftlb}},
                              Settings()};
  Follow(sequencer, 16, 4.0);
  Follow(sequencer, 10, 4.0);  // 0.2 ft-lb
  Follow(sequencer, 5, 5.0);   // slipped
  ASSERT_TRUE(sequencer.TakeFinished());
  EXPECT_EQ(sequencer.GetPhaseName(), "Shift");

  // One loop of unloading at 50 ft-lb/s takes it to zero, still at 4:1.
  EXPECT_DOUBLE_EQ(sequencer.GetSetpoint().ratio, 4.0);
  sequencer.Update({ShiftState::kEngaged, 800_rpm, 200_rpm, 20_ms});
  EXPECT_EQ(sequencer.GetSetpoint().loadTorque, 0_ftlb);
  EXPECT_DOUBLE_EQ(sequencer.GetSetpoint().ratio, 2.0);
  EXPECT_EQ(sequencer.GetSetpoint().inputSpeed, 500_rpm);
}

TEST(TractionSequencerTest, NamesOutcomes) {
  EXPECT_EQ(TractionOutcomeName(TractionOutcome::kSlipped), "slipped");
  EXPECT_EQ(TractionOutcomeName(TractionOutcome::kHeld), "held max load");
  EXPECT_EQ(TractionOutcomeName(TractionOutcome::kInputSlowed),
            "input slowed");
  EXPECT_EQ(TractionOutcomeName(TractionOutcome::kSkipped), "skipped");
}
