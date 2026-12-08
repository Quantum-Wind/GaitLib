// Copyright (c) 2026 Quantum Wind
// SPDX-License-Identifier: BSD-3-Clause

#include <gtest/gtest.h>

#include "SweepSequencer.h"

using gaitlib::ShiftState;

namespace {
SweepTiming Timing() {
  return {0.1_s, 0.2_s, 1_s, 50_rpm, foot_pounds_per_second_t{50.0}, 0.1_s};
}

/**
 * An ideal motor that's easy to work by hand: 500 rpm per volt, and 1 V of
 * IR drop per 0.5 N-m (Kt = 0.05 N-m/A, R = 0.1 ohm).
 */
constexpr frc::DCMotor kMotor{12_V, 6_Nm, 120_A, 0_A, 6000_rpm};

BenchLimits Limits() {
  return {6000_rpm, 1_ftlb, 1_ftlb, 0.8, kMotor, 1.0, 11_V, 500_rpm};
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
  auto limits = Limits();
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

TEST(SweepSequencerTest, FlagsVoltagePointsTheBenchCantRun) {
  auto limits = Limits();
  auto at = [](double ratio, units::volt_t voltage,
               units::torque::foot_pound_t load) {
    OperatingPoint point;
    point.ratio = ratio;
    point.inputVoltage = voltage;
    point.loadTorque = load;
    return point;
  };
  EXPECT_FALSE(WhyUnreachable(at(1.0, 6_V, 0.5_ftlb), limits));
  // The speed field is ignored at a voltage point.
  auto point = at(1.0, 6_V, 0_ftlb);
  point.inputSpeed = 9000_rpm;
  EXPECT_FALSE(WhyUnreachable(point, limits));

  EXPECT_EQ(WhyUnreachable(at(1.0, 11.5_V, 0_ftlb), limits),
            "voltage beyond the input motor");
  // 11 V turns it at 5500 rpm free; 500 rpm per volt.
  limits.maxShaftSpeed = 5000_rpm;
  EXPECT_EQ(WhyUnreachable(at(1.0, 11_V, 0_ftlb), limits), "input overspeed");
  // Overdrive: 6 V is 3000 rpm in, 6000 rpm out.
  EXPECT_EQ(WhyUnreachable(at(0.5, 6_V, 0_ftlb), limits), "output overspeed");
  limits = Limits();
  // 0.8 ft-lb at 1.0 and 80% needs 1 ft-lb (1.356 N-m) in: 2.71 V of drop,
  // leaving 1.29 V (645 rpm) at 4 V but only 145 rpm at 3 V.
  EXPECT_FALSE(WhyUnreachable(at(1.0, 4_V, 0.8_ftlb), limits));
  EXPECT_EQ(WhyUnreachable(at(1.0, 3_V, 0.8_ftlb), limits),
            "input too slow under load");
}

TEST(SweepSequencerTest, InputSpeedFollowsTheMotorAndCoupling) {
  auto limits = Limits();
  EXPECT_NEAR(InputSpeedAt(4_V, 0_ftlb, limits).value(), 2000, 1e-6);
  // 0.5 N-m drops 1 V.
  EXPECT_NEAR(InputSpeedAt(4_V, 0.5_Nm, limits).value(), 1500, 1e-6);
  // A 2:1 coupling: the shaft turns at half the motor and takes twice its
  // torque.
  limits.inputCoupling = 2.0;
  EXPECT_NEAR(InputSpeedAt(4_V, 1_Nm, limits).value(), 750, 1e-6);
}

TEST(SweepSequencerTest, RangeFollowsEachRatiosLimits) {
  auto limits = Limits();
  // Reduction: the load motor's 1 ft-lb sets the load; the voltage stops at
  // maxInputVoltage before the input reaches 6000 rpm (12 V).
  auto range = RangeAtRatio(2.0, limits);
  EXPECT_NEAR(range.maxLoadTorque.value(), 1.0, 1e-9);
  EXPECT_NEAR(range.maxVoltage.value(), 11.0, 1e-9);
  // 1 ft-lb out at 2.0 and 80% is 0.625 ft-lb (0.847 N-m) in: 1.695 V of
  // drop on top of 1 V for 500 rpm.
  units::newton_meter_t input = 0.625_ftlb;
  EXPECT_NEAR(range.minVoltage.value(), 1.0 + input.value() / 0.5, 1e-9);

  // Overdrive: the output limit caps the input at 3000 rpm (6 V), and the
  // input motor's 1 ft-lb at 80% caps the load at 0.4 ft-lb.
  range = RangeAtRatio(0.5, limits);
  EXPECT_NEAR(range.maxVoltage.value(), 6.0, 1e-9);
  EXPECT_NEAR(range.maxLoadTorque.value(), 0.4, 1e-9);
  EXPECT_FALSE(range.IsEmpty());

  // A floor speed the input can't reach under that load leaves nothing.
  limits.minLoadedSpeed = 2900_rpm;
  EXPECT_TRUE(RangeAtRatio(0.5, limits).IsEmpty());
  EXPECT_TRUE(RangeAtRatio(0.0, limits).IsEmpty());
}

TEST(SweepSequencerTest, VoltageGridSplitsEachRatioLikeTheRatios) {
  auto limits = Limits();
  for (int steps : {3, 10}) {
    std::vector<double> ratios{2.0, 1.0, 0.5};
    auto grid = VoltageSweepGrid(ratios, steps, limits);
    ASSERT_EQ(grid.size(), ratios.size() * steps * steps);
    for (size_t r = 0; r < ratios.size(); ++r) {
      auto range = RangeAtRatio(ratios[r], limits);
      for (int i = 0; i < steps; ++i) {
        for (int k = 0; k < steps; ++k) {
          const auto& point = grid[(r * steps + i) * steps + k];
          EXPECT_DOUBLE_EQ(point.ratio, ratios[r]);
          ASSERT_TRUE(point.inputVoltage);
          EXPECT_NEAR(point.inputVoltage->value(),
                      (range.minVoltage + (range.maxVoltage - range.minVoltage) *
                                              i / (steps - 1))
                          .value(),
                      1e-9);
          // max / steps up to max: never zero.
          EXPECT_NEAR(point.loadTorque.value(),
                      range.maxLoadTorque.value() * (k + 1) / steps, 1e-9);
          EXPECT_FALSE(WhyUnreachable(point, limits));
        }
      }
    }
  }

  // A ratio with nothing reachable is left out.
  limits.minLoadedSpeed = 2900_rpm;
  auto grid = VoltageSweepGrid({2.0, 0.5}, 3, limits);
  EXPECT_EQ(grid.size(), 9u);
  EXPECT_TRUE(VoltageSweepGrid({2.0}, 0, limits).empty());
}

TEST(SweepSequencerTest, VoltagePointWaitsForASteadySpeed) {
  OperatingPoint point;
  point.ratio = 1.0;
  point.inputVoltage = 6_V;
  point.loadTorque = 1_ftlb;
  SweepSequencer sweep{{point}, Timing()};
  ASSERT_TRUE(sweep.GetSetpoint().inputVoltage);
  EXPECT_EQ(*sweep.GetSetpoint().inputVoltage, 6_V);

  // Still accelerating: never steady.
  for (int i = 0; i < 20; ++i) {
    sweep.Update({ShiftState::kEngaged, units::revolutions_per_minute_t{
                                            100.0 * i}, 20_ms});
  }
  EXPECT_EQ(sweep.GetPhaseName(), "Shift");
  // Held within 50 rpm for 0.1 s (5 loops) after the reference loop.
  for (int i = 0; i < 5; ++i) {
    sweep.Update({ShiftState::kEngaged, 3000_rpm + 10_rpm * (i % 2), 20_ms});
    EXPECT_EQ(sweep.GetPhaseName(), "Shift");
  }
  sweep.Update({ShiftState::kEngaged, 3000_rpm, 20_ms});
  EXPECT_EQ(sweep.GetPhaseName(), "Load");
  EXPECT_EQ(*sweep.GetSetpoint().inputVoltage, 6_V);
}

TEST(SweepSequencerTest, SteadyOnlyCountsOnceEngaged) {
  OperatingPoint point;
  point.ratio = 1.0;
  point.inputVoltage = 6_V;
  SweepSequencer sweep{{point}, Timing()};
  for (int i = 0; i < 20; ++i) {
    sweep.Update({ShiftState::kShifting, 3000_rpm, 20_ms});
  }
  EXPECT_EQ(sweep.GetPhaseName(), "Shift");
  // The time spent shifting doesn't count: 0.1 s engaged is 5 loops.
  for (int i = 0; i < 4; ++i) {
    sweep.Update({ShiftState::kEngaged, 3000_rpm, 20_ms});
  }
  EXPECT_EQ(sweep.GetPhaseName(), "Shift");
  sweep.Update({ShiftState::kEngaged, 3000_rpm, 20_ms});
  EXPECT_EQ(sweep.GetPhaseName(), "Load");
}
