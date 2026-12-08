// Copyright (c) 2026 Quantum Wind
// SPDX-License-Identifier: BSD-3-Clause

#include <stdexcept>

#include <gtest/gtest.h>

#include "ShiftTestSequencer.h"

namespace {

constexpr units::second_t kDt = 20_ms;
constexpr double kLow = 0.0;
constexpr double kHigh = 0.2875;

// 0.4 s homing (20 loops), 1 s holds (50 loops), 0.2 s torque cuts (10).
ShiftTestConfig Config() { return {kLow, kHigh, 3_V, 1_s, 0.2_s, 0.4_s}; }

/** A test past its homing step, at the start of low gear. */
ShiftTestSequencer Homed() {
  ShiftTestSequencer test{Config()};
  for (int i = 0; i < 20; ++i) {
    test.Update(kDt, 0_rpm, 0_A);
  }
  return test;
}

/** Runs `loops` loops at `rpm` and `amps`, returning the last command. */
ShiftTestCommand Loops(ShiftTestSequencer& test, int loops, double rpm = 1500,
                       double amps = 2) {
  ShiftTestCommand command{};
  for (int i = 0; i < loops; ++i) {
    command = test.Update(kDt, units::revolutions_per_minute_t{rpm},
                          units::ampere_t{amps});
  }
  return command;
}

}  // namespace

TEST(ShiftTestSequencerTest, RejectsTimesThatAreNotPositive) {
  EXPECT_THROW(ShiftTestSequencer({kLow, kHigh, 3_V, 0_s, 0.2_s, 0.4_s}),
               std::invalid_argument);
  EXPECT_THROW(ShiftTestSequencer({kLow, kHigh, 3_V, 1_s, 0_s, 0.4_s}),
               std::invalid_argument);
  EXPECT_THROW(ShiftTestSequencer({kLow, kHigh, 3_V, 1_s, 0.2_s, 0_s}),
               std::invalid_argument);
}

TEST(ShiftTestSequencerTest, StartsBySendingTheServoHomeWithTheInputOff) {
  ShiftTestSequencer test{Config()};
  EXPECT_EQ(test.GetStep(), ShiftTestStep::kHome);
  auto command = Loops(test, 19, 0, 0);
  EXPECT_EQ(test.GetStep(), ShiftTestStep::kHome);
  EXPECT_DOUBLE_EQ(command.servoPosition, kLow);
  EXPECT_FALSE(command.inputVoltage);
  // Then low gear, driving.
  command = Loops(test, 1, 0, 0);
  EXPECT_EQ(test.GetStep(), ShiftTestStep::kLowGear);
  ASSERT_TRUE(command.inputVoltage);
}

TEST(ShiftTestSequencerTest, ShiftsUpAndBackDownWithATorqueCutEachTime) {
  auto test = Homed();

  auto command = Loops(test, 49);
  EXPECT_EQ(test.GetStep(), ShiftTestStep::kLowGear);
  EXPECT_DOUBLE_EQ(command.servoPosition, kLow);
  ASSERT_TRUE(command.inputVoltage);
  EXPECT_DOUBLE_EQ(command.inputVoltage->value(), 3.0);

  // Upshift: the input coasts and the servo heads for high gear.
  command = Loops(test, 1);
  EXPECT_EQ(test.GetStep(), ShiftTestStep::kUpshift);
  EXPECT_DOUBLE_EQ(command.servoPosition, kHigh);
  EXPECT_FALSE(command.inputVoltage);
  command = Loops(test, 9);
  EXPECT_EQ(test.GetStep(), ShiftTestStep::kUpshift);
  EXPECT_FALSE(command.inputVoltage);

  // The voltage comes back in high gear.
  command = Loops(test, 1);
  EXPECT_EQ(test.GetStep(), ShiftTestStep::kHighGear);
  EXPECT_DOUBLE_EQ(command.servoPosition, kHigh);
  ASSERT_TRUE(command.inputVoltage);

  command = Loops(test, 50);
  EXPECT_EQ(test.GetStep(), ShiftTestStep::kDownshift);
  EXPECT_DOUBLE_EQ(command.servoPosition, kLow);
  EXPECT_FALSE(command.inputVoltage);

  command = Loops(test, 10);
  EXPECT_EQ(test.GetStep(), ShiftTestStep::kLowGearAgain);
  ASSERT_TRUE(command.inputVoltage);

  command = Loops(test, 50);
  EXPECT_TRUE(test.IsDone());
  EXPECT_DOUBLE_EQ(command.servoPosition, kLow);
  EXPECT_FALSE(command.inputVoltage);
  // Done stays done.
  Loops(test, 5);
  EXPECT_TRUE(test.IsDone());
}

TEST(ShiftTestSequencerTest, ReadsEachGearOverTheSecondHalfOfItsHold) {
  auto test = Homed();
  // Spinning up for the first half, then steady.
  Loops(test, 24, 500, 20);
  Loops(test, 26, 1500, 2);
  auto low = test.GetReading(ShiftTestStep::kLowGear);
  ASSERT_TRUE(low);
  EXPECT_NEAR(low->speed.value(), 1500, 1e-9);
  EXPECT_NEAR(low->current.value(), 2, 1e-9);
  EXPECT_FALSE(test.GetReading(ShiftTestStep::kHighGear));
  EXPECT_FALSE(test.GetReading(ShiftTestStep::kUpshift));
}

TEST(ShiftTestSequencerTest, TimesTheRecoveryAfterEachShift) {
  auto test = Homed();
  Loops(test, 50, 1500);
  Loops(test, 10, 1000);  // coasting through the torque cut
  // Back to 95% of 1500 on the fourth loop in high gear.
  Loops(test, 3, 1200);
  Loops(test, 47, 1500);
  auto recovery = test.GetRecoveryTime(ShiftTestStep::kHighGear);
  ASSERT_TRUE(recovery);
  EXPECT_NEAR(recovery->value(), 0.08, 1e-9);

  // Never back to speed after the downshift.
  Loops(test, 10, 1000);
  Loops(test, 50, 1000);
  EXPECT_FALSE(test.GetRecoveryTime(ShiftTestStep::kLowGearAgain));
  auto summary = test.FormatSummary();
  EXPECT_NE(summary.find("High gear: input 1500 rpm, 2.0 A, back to speed "
                         "0.08 s after the shift"),
            std::string::npos)
      << summary;
  EXPECT_NE(summary.find("never back to speed"), std::string::npos)
      << summary;
}
