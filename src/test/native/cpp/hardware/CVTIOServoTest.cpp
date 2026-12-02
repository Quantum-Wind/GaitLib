// Copyright (c) 2026 Quantum Wind
// SPDX-License-Identifier: BSD-3-Clause

#include <stdexcept>
#include <utility>
#include <vector>

#include <frc/simulation/AnalogInputSim.h>
#include <frc/simulation/PWMSim.h>
#include <gtest/gtest.h>

#include "gaitlib/hardware/CVTIOServo.h"

using namespace gaitlib;
using namespace gaitlib::hardware;

namespace {
// Torque end at position 0, nonlinear toward the speed end.
std::vector<RatioCalibrationPoint> Decreasing() {
  return {{0.0, 2.0}, {0.5, 1.0}, {1.0, 0.5}};
}

CVTIOServoConfig Config(std::vector<RatioCalibrationPoint> calibration,
                        int channel = 0) {
  return {ServoConfig{channel, 1000_us, 2000_us}, std::move(calibration)};
}
}  // namespace

TEST(CVTIOServoTest, RejectsBadCalibration) {
  EXPECT_THROW(CVTIOServo{Config({{0.0, 1.0}})}, std::invalid_argument);
  EXPECT_THROW(CVTIOServo{Config({{-0.1, 1.0}, {1.0, 2.0}})},
               std::invalid_argument);
  EXPECT_THROW(CVTIOServo{Config({{0.0, 1.0}, {1.1, 2.0}})},
               std::invalid_argument);
  // Positions not increasing.
  EXPECT_THROW(CVTIOServo{Config({{0.5, 1.0}, {0.5, 2.0}})},
               std::invalid_argument);
  // Ratio turns around.
  EXPECT_THROW(CVTIOServo{Config({{0.0, 1.0}, {0.5, 2.0}, {1.0, 1.5}})},
               std::invalid_argument);
  EXPECT_THROW(CVTIOServo{Config({{0.0, 2.0}, {0.5, 1.0}, {1.0, 1.5}})},
               std::invalid_argument);
}

TEST(CVTIOServoTest, InterpolatesBothWays) {
  CVTIOServo io{Config(Decreasing())};
  EXPECT_DOUBLE_EQ(io.PositionToRatio(0.25), 1.5);
  EXPECT_DOUBLE_EQ(io.PositionToRatio(0.75), 0.75);
  EXPECT_DOUBLE_EQ(io.PositionToRatio(-1.0), 2.0);  // clamped
  EXPECT_DOUBLE_EQ(io.PositionToRatio(2.0), 0.5);
  EXPECT_DOUBLE_EQ(io.RatioToPosition(1.5), 0.25);
  EXPECT_DOUBLE_EQ(io.RatioToPosition(0.75), 0.75);
  EXPECT_DOUBLE_EQ(io.RatioToPosition(3.0), 0.0);
  EXPECT_DOUBLE_EQ(io.RatioToPosition(0.1), 1.0);

  CVTIOServo increasing{Config({{0.2, 0.5}, {0.8, 2.0}}, 1)};
  EXPECT_DOUBLE_EQ(increasing.RatioToPosition(1.25), 0.5);
  EXPECT_DOUBLE_EQ(increasing.PositionToRatio(0.5), 1.25);
}

TEST(CVTIOServoTest, ReportsCommandedRatioWithoutSensor) {
  CVTIOServo io{Config(Decreasing())};
  frc::sim::PWMSim pwm{0};
  CVTIOInputs inputs;

  // Nothing commanded yet: the torque end.
  io.UpdateInputs(inputs);
  EXPECT_TRUE(inputs.connected);
  EXPECT_DOUBLE_EQ(inputs.ratio, 2.0);
  EXPECT_DOUBLE_EQ(inputs.actuatorPosition, 0.0);

  io.SetRatio(1.0);
  EXPECT_EQ(pwm.GetPulseMicrosecond(), 1500);
  io.UpdateInputs(inputs);
  EXPECT_DOUBLE_EQ(inputs.ratio, 1.0);
  EXPECT_DOUBLE_EQ(inputs.actuatorPosition, 0.5);

  io.Stop();
  EXPECT_EQ(pwm.GetPulseMicrosecond(), 0);
}

TEST(CVTIOServoTest, ReportsMeasuredRatioWithSensor) {
  auto config = Config(Decreasing());
  config.servo.feedback =
      ServoFeedbackConfig{ServoFeedbackConfig::Type::kAnalog, 0, 0.0, 4.0};
  CVTIOServo io{config};
  frc::sim::AnalogInputSim pot{0};
  CVTIOInputs inputs;

  io.SetRatio(0.5);
  pot.SetVoltage(1.0);  // still on the way: position 0.25
  io.UpdateInputs(inputs);
  EXPECT_TRUE(inputs.connected);
  EXPECT_DOUBLE_EQ(inputs.actuatorPosition, 0.25);
  EXPECT_DOUBLE_EQ(inputs.ratio, 1.5);
  EXPECT_FALSE(io.SupportsActuatorVoltage());
}
