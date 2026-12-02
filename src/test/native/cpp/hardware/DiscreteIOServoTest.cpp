// Copyright (c) 2026 Quantum Wind
// SPDX-License-Identifier: BSD-3-Clause

#include <stdexcept>
#include <utility>
#include <vector>

#include <frc/simulation/AnalogInputSim.h>
#include <frc/simulation/PWMSim.h>
#include <gtest/gtest.h>

#include "gaitlib/hardware/DiscreteIOServo.h"

using namespace gaitlib;
using namespace gaitlib::hardware;

namespace {
DiscreteIOServoConfig Config(std::vector<double> positions = {0.2, 0.8},
                             double tolerance = 0.05) {
  return {ServoConfig{0, 1000_us, 2000_us}, std::move(positions), tolerance};
}
}  // namespace

TEST(DiscreteIOServoTest, RejectsBadConfig) {
  EXPECT_THROW(DiscreteIOServo{Config({})}, std::invalid_argument);
  EXPECT_THROW(DiscreteIOServo{Config({0.2, 1.2})}, std::invalid_argument);
  EXPECT_THROW(DiscreteIOServo{Config({-0.1, 0.8})}, std::invalid_argument);
  EXPECT_THROW(DiscreteIOServo{Config({0.2, 0.8}, -0.1)},
               std::invalid_argument);
}

TEST(DiscreteIOServoTest, ReportsCommandedGearWithoutSensor) {
  DiscreteIOServo io{Config()};
  frc::sim::PWMSim pwm{0};
  DiscreteIOInputs inputs;

  io.UpdateInputs(inputs);
  EXPECT_TRUE(inputs.connected);
  EXPECT_FALSE(inputs.engagedGear);
  EXPECT_DOUBLE_EQ(inputs.actuatorPosition, 0.0);

  io.SetGear(1);
  EXPECT_EQ(pwm.GetPulseMicrosecond(), 1800);
  io.UpdateInputs(inputs);
  EXPECT_EQ(inputs.engagedGear, 1);
  EXPECT_DOUBLE_EQ(inputs.actuatorPosition, 0.8);

  EXPECT_THROW(io.SetGear(2), std::out_of_range);
  EXPECT_THROW(io.SetGear(-1), std::out_of_range);

  io.Stop();
  EXPECT_EQ(pwm.GetPulseMicrosecond(), 0);
}

TEST(DiscreteIOServoTest, ReportsGearAtMeasuredPosition) {
  auto config = Config();
  config.servo.feedback =
      ServoFeedbackConfig{ServoFeedbackConfig::Type::kAnalog, 0, 0.0, 5.0};
  DiscreteIOServo io{config};
  frc::sim::AnalogInputSim pot{0};
  DiscreteIOInputs inputs;

  io.SetGear(1);
  pot.SetVoltage(2.5);  // between gears
  io.UpdateInputs(inputs);
  EXPECT_FALSE(inputs.engagedGear);
  EXPECT_DOUBLE_EQ(inputs.actuatorPosition, 0.5);

  pot.SetVoltage(3.9);  // position 0.78, within 0.05 of gear 1
  io.UpdateInputs(inputs);
  EXPECT_EQ(inputs.engagedGear, 1);

  pot.SetVoltage(1.0);  // gear 0's position
  io.UpdateInputs(inputs);
  EXPECT_EQ(inputs.engagedGear, 0);
}
