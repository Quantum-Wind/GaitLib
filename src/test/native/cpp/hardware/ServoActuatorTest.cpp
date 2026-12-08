// Copyright (c) 2026 Quantum Wind
// SPDX-License-Identifier: BSD-3-Clause

#include <stdexcept>

#include <frc/simulation/AnalogInputSim.h>
#include <frc/simulation/DutyCycleEncoderSim.h>
#include <frc/simulation/PWMSim.h>
#include <gtest/gtest.h>

#include "gaitlib/hardware/ServoActuator.h"

using namespace gaitlib::hardware;

namespace {
ServoConfig Plain() { return {0, 1000_us, 2000_us}; }

ServoConfig WithAnalog() {
  auto config = Plain();
  // Pot reads 0.5 V at position 0 and 4.5 V at position 1.
  config.feedback =
      ServoFeedbackConfig{ServoFeedbackConfig::Type::kAnalog, 0, 0.5, 4.5};
  return config;
}

ServoConfig WithDutyCycle() {
  auto config = Plain();
  // Encoder reads 0.8 at position 0 and 0.4 at position 1 (reversed).
  config.feedback =
      ServoFeedbackConfig{ServoFeedbackConfig::Type::kDutyCycle, 0, 0.8, 0.4};
  return config;
}
}  // namespace

TEST(ServoActuatorTest, RejectsEmptyRanges) {
  ServoConfig noPulse{0, 1500_us, 1500_us};
  EXPECT_THROW(ServoActuator{noPulse}, std::invalid_argument);

  auto noReading = Plain();
  noReading.feedback =
      ServoFeedbackConfig{ServoFeedbackConfig::Type::kAnalog, 0, 1.0, 1.0};
  EXPECT_THROW(ServoActuator{noReading}, std::invalid_argument);
}

TEST(ServoActuatorTest, CommandsPulseWidthAcrossTravel) {
  ServoActuator servo{Plain()};
  frc::sim::PWMSim pwm{0};
  EXPECT_FALSE(servo.GetCommandedPosition());
  EXPECT_FALSE(servo.GetPosition());

  servo.SetPosition(0.25);
  EXPECT_EQ(pwm.GetPulseMicrosecond(), 1250);
  EXPECT_DOUBLE_EQ(*servo.GetCommandedPosition(), 0.25);

  servo.SetPosition(2.0);  // clamped
  EXPECT_EQ(pwm.GetPulseMicrosecond(), 2000);
  servo.SetPosition(-1.0);
  EXPECT_EQ(pwm.GetPulseMicrosecond(), 1000);
  EXPECT_DOUBLE_EQ(*servo.GetPosition(), 0.0);

  servo.Disable();
  EXPECT_EQ(pwm.GetPulseMicrosecond(), 0);
  // The last command is still the best guess of where it is.
  EXPECT_DOUBLE_EQ(*servo.GetCommandedPosition(), 0.0);
}

TEST(ServoActuatorTest, PulsesAtTheStandardServoRateByDefault) {
  {
    // Every 20.2 ms: the FPGA squelches 3 of every 4 of its 5.05 ms pulses.
    ServoActuator servo{Plain()};
    EXPECT_EQ(frc::sim::PWMSim{0}.GetPeriodScale(), 3);
  }
  auto fast = Plain();
  fast.periodMultiplier = frc::PWM::kPeriodMultiplier_1X;
  ServoActuator servo{fast};
  EXPECT_EQ(frc::sim::PWMSim{0}.GetPeriodScale(), 0);
}

TEST(ServoActuatorTest, WithoutSensorIsAlwaysConnected) {
  ServoActuator servo{Plain()};
  EXPECT_FALSE(servo.HasFeedback());
  EXPECT_FALSE(servo.GetMeasuredPosition());
  EXPECT_TRUE(servo.IsConnected());
}

TEST(ServoActuatorTest, AnalogFeedbackMeasuresPosition) {
  ServoActuator servo{WithAnalog()};
  frc::sim::AnalogInputSim pot{0};
  EXPECT_TRUE(servo.HasFeedback());

  servo.SetPosition(0.9);
  pot.SetVoltage(1.5);
  EXPECT_DOUBLE_EQ(*servo.GetMeasuredPosition(), 0.25);
  EXPECT_DOUBLE_EQ(*servo.GetPosition(), 0.25);  // measured beats commanded
  EXPECT_TRUE(servo.IsConnected());

  // Within 10% of the travel past either end is still a working sensor.
  pot.SetVoltage(4.8);
  EXPECT_TRUE(servo.IsConnected());
  pot.SetVoltage(0.2);
  EXPECT_TRUE(servo.IsConnected());
  // Pinned at a rail: broken wire.
  pot.SetVoltage(5.0);
  EXPECT_FALSE(servo.IsConnected());
  pot.SetVoltage(0.0);
  EXPECT_FALSE(servo.IsConnected());
}

TEST(ServoActuatorTest, DutyCycleFeedbackMeasuresPosition) {
  ServoActuator servo{WithDutyCycle()};
  frc::sim::DutyCycleEncoderSim encoder{0};

  encoder.SetConnected(true);
  encoder.Set(0.5);
  EXPECT_DOUBLE_EQ(*servo.GetMeasuredPosition(), 0.75);
  EXPECT_TRUE(servo.IsConnected());

  encoder.SetConnected(false);
  EXPECT_FALSE(servo.IsConnected());
}
