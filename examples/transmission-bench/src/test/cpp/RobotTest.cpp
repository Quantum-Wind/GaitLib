// Copyright (c) 2026 Quantum Wind
// SPDX-License-Identifier: BSD-3-Clause

// End-to-end: the robot program against the simulated bench (BenchSim, which
// has a known 90% efficiency). Phoenix's simulation runs on wall-clock time,
// so these run in real time. How long anything takes then depends on the
// machine (a cold first start, a parallel build), so each step waits for what
// it needs with a generous deadline instead of sleeping a fixed time.

#include <chrono>
#include <cmath>
#include <cstdio>
#include <fstream>
#include <string>
#include <thread>

#include <frc/simulation/DriverStationSim.h>
#include <frc/simulation/PWMSim.h>
#include <frc/smartdashboard/SmartDashboard.h>
#include <gtest/gtest.h>
#include <networktables/NetworkTableInstance.h>

#include "Robot.h"
#include "TestUtil.h"

using namespace std::chrono_literals;
using bench::test::WaitFor;
using sd = frc::SmartDashboard;

namespace {

bool Near(const char* key, double expected, double tolerance) {
  return std::abs(sd::GetNumber(key, expected + 2 * tolerance + 1) -
                  expected) <= tolerance;
}

void Select(const std::string& chooser, const std::string& option) {
  nt::NetworkTableInstance::GetDefault()
      .GetEntry("/SmartDashboard/" + chooser + "/selected")
      .SetString(option);
}

class RobotTest : public testing::Test {
 protected:
  void SetUp() override {
    frc::sim::DriverStationSim::ResetData();
    // NetworkTables outlives each test: clear what the waits below look at,
    // so a value left by the last test can't satisfy them.
    sd::PutString("Bench/Setpoint/Drive Mode", "");
    sd::PutBoolean("Bench/Load Cell/Connected", false);
    sd::PutNumber("Bench/Live/Efficiency", 0.0);
    sd::PutNumber("Bench/Live/Measured Ratio", 0.0);
    sd::PutNumber("Bench/Sweep/Point", 0.0);
    sd::PutString("Bench/Traction/Phase", "");
    m_thread = std::thread{[this] { m_robot.StartCompetition(); }};
    // Running disabled, with the load cell streaming.
    ASSERT_TRUE(WaitFor(
        [] {
          return sd::GetString("Bench/Setpoint/Drive Mode", "") == "Stopped" &&
                 sd::GetBoolean("Bench/Load Cell/Connected", false);
        },
        15s))
        << "the robot program didn't start";
  }

  void TearDown() override {
    SetEnabled(false);
    m_robot.EndCompetition();
    m_thread.join();
  }

  void SetEnabled(bool enabled) {
    frc::sim::DriverStationSim::SetAutonomous(false);
    frc::sim::DriverStationSim::SetTest(false);
    frc::sim::DriverStationSim::SetEnabled(enabled);
    frc::sim::DriverStationSim::NotifyNewData();
  }

  /** Disables and waits for the bench to stop (which ends any sweep). */
  void Disable() {
    SetEnabled(false);
    EXPECT_TRUE(WaitFor(
        [] {
          return sd::GetString("Bench/Setpoint/Drive Mode", "") == "Stopped";
        },
        5s))
        << "the bench didn't stop";
  }

  /** Picks a chooser option and waits until the robot program has seen it. */
  static void Choose(const std::string& chooser, const std::string& option) {
    Select(chooser, option);
    ASSERT_TRUE(WaitFor(
        [&] {
          return sd::GetString(chooser + "/active", "") == option;
        },
        5s))
        << chooser << " never took " << option;
  }

  /** Tares the (unloaded) load cell while disabled. */
  static void Tare() {
    sd::PutBoolean("Bench/Load Cell/Tare", true);
    // The robot clears the flag once it has tared.
    ASSERT_TRUE(WaitFor(
        [] { return !sd::GetBoolean("Bench/Load Cell/Tare", true); }, 5s))
        << "the load cell wasn't tared";
  }

  void SetManual(double ratio, double rpm, double torque) {
    sd::PutNumber("Bench/Manual/Ratio", ratio);
    sd::PutNumber("Bench/Manual/Input Speed (rpm)", rpm);
    sd::PutNumber("Bench/Manual/Load Torque (ft-lb)", torque);
    SetEnabled(true);
  }

  /** Prints what the bench measured, for the test log. */
  static void PrintLive(const char* name) {
    std::printf("%s: efficiency %.4f, measured ratio %.4f\n", name,
                sd::GetNumber("Bench/Live/Efficiency", 0),
                sd::GetNumber("Bench/Live/Measured Ratio", 0));
  }

  /** Waits for the sweep to finish its first point. */
  void WaitForFirstPoint(std::chrono::seconds timeout) {
    EXPECT_TRUE(WaitFor(
        [this] {
          return m_robot.GetTrip() ||
                 (m_robot.GetReport() != nullptr &&
                  sd::GetNumber("Bench/Sweep/Point", 0) >= 1);
        },
        timeout))
        << "no point finished";
  }

  /** The first two lines of the last sweep's CSV. */
  void ExpectFirstRow(const char* prefix) {
    ASSERT_NE(m_robot.GetReport(), nullptr);
    std::ifstream csv{m_robot.GetReport()->GetPath()};
    ASSERT_TRUE(csv.is_open());
    std::string header;
    std::string first;
    std::getline(csv, header);
    ASSERT_TRUE(std::getline(csv, first)) << "no point finished";
    std::printf("%s\n%s\n%s", header.c_str(), first.c_str(),
                m_robot.GetReport()->FormatTable().c_str());
    EXPECT_EQ(first.rfind(prefix, 0), 0u) << first;
  }

  Robot m_robot;
  std::thread m_thread;
};

TEST_F(RobotTest, CVTMeasuresSimulatedEfficiency) {
  Choose("Bench/Mechanism", "CVT");
  Tare();
  SetManual(4.0, 3000, 0.5);
  // Steady state: the speed and load held, and a live window measured there.
  WaitFor(
      [this] {
        return m_robot.GetTrip() ||
               (Near("Bench/Input Speed (rpm)", 3000, 100) &&
                Near("Bench/Live/Measured Ratio", 4.0, 0.1) &&
                Near("Bench/Live/Efficiency", 0.9, 0.03) &&
                Near("Bench/Output Torque (ft-lb)", 0.5, 0.03));
      },
      30s);
  PrintLive("CVT");

  EXPECT_FALSE(m_robot.GetTrip()) << *m_robot.GetTrip();
  EXPECT_EQ(m_robot.GetMechanism(), Mechanism::kCVT);
  EXPECT_NEAR(sd::GetNumber("Bench/Input Speed (rpm)", 0), 3000, 100);
  EXPECT_NEAR(sd::GetNumber("Bench/Live/Measured Ratio", 0), 4.0, 0.1);
  EXPECT_NEAR(sd::GetNumber("Bench/Live/Efficiency", 0), 0.9, 0.03);
  EXPECT_NEAR(sd::GetNumber("Bench/Output Torque (ft-lb)", 0), 0.5, 0.03);
}

TEST_F(RobotTest, TwoSpeedShiftsAndMeasuresSimulatedEfficiency) {
  Choose("Bench/Mechanism", "Two-speed");
  Tare();
  const auto gears = bench::TwoSpeedConfig().gearRatios;
  // Gear 0 (low) up to speed, then gear 1 (high) under way.
  SetManual(gears[0], 2000, 0.0);
  EXPECT_TRUE(WaitFor(
      [this] {
        return m_robot.GetTrip() || Near("Bench/Input Speed (rpm)", 2000, 100);
      },
      10s))
      << "never reached 2000 rpm in gear 0";
  SetManual(gears[1], 2000, 0.5);
  WaitFor(
      [this, &gears] {
        return m_robot.GetTrip() ||
               (m_robot.GetTransmission().GetShiftState() ==
                    gaitlib::ShiftState::kEngaged &&
                m_robot.GetTransmission().GetEffectiveRatio() == gears[1] &&
                Near("Bench/Live/Measured Ratio", gears[1], 0.03) &&
                Near("Bench/Live/Efficiency", 0.9, 0.03));
      },
      30s);
  PrintLive("Two-speed");

  EXPECT_FALSE(m_robot.GetTrip()) << *m_robot.GetTrip();
  EXPECT_EQ(m_robot.GetMechanism(), Mechanism::kTwoSpeed);
  EXPECT_EQ(m_robot.GetTransmission().GetShiftState(),
            gaitlib::ShiftState::kEngaged);
  EXPECT_DOUBLE_EQ(m_robot.GetTransmission().GetEffectiveRatio(), gears[1]);
  EXPECT_NEAR(sd::GetNumber("Bench/Live/Measured Ratio", 0), gears[1], 0.03);
  EXPECT_NEAR(sd::GetNumber("Bench/Live/Efficiency", 0), 0.9, 0.03);
}

TEST_F(RobotTest, ShiftTestMovesTheServoUpAndBackWithTheInputAlone) {
  Choose("Bench/Auto Routine", "Shift test (two-speed)");
  sd::PutNumber("Bench/Shift Test/Input Voltage (V)", 3.0);
  sd::PutNumber("Bench/Shift Test/Hold Time (s)", 1.0);
  sd::PutNumber("Bench/Shift Test/Torque Cut (s)", 0.3);
  frc::sim::PWMSim pwm{bench::kServoChannel};
  frc::sim::DriverStationSim::SetAutonomous(true);
  frc::sim::DriverStationSim::SetEnabled(true);
  frc::sim::DriverStationSim::NotifyNewData();

  // High gear: the servo 92 deg back from home, toward the start.
  auto high = bench::kServoStartPulse +
              bench::kTwoSpeedHighGearAngle / bench::kServoTravel *
                  (bench::kServoEndPulse - bench::kServoStartPulse);
  EXPECT_TRUE(WaitFor(
      [&] { return std::abs(pwm.GetPulseMicrosecond() - high.value()) < 2; },
      10s))
      << "pulse " << pwm.GetPulseMicrosecond() << " us";
  // Low gear again: the servo back home, the input driving.
  auto low = bench::kServoStartPulse +
             bench::kTwoSpeedLowGearAngle / bench::kServoTravel *
                 (bench::kServoEndPulse - bench::kServoStartPulse);
  EXPECT_TRUE(WaitFor(
      [&] {
        return sd::GetString("Bench/Shift Test/Step", "") == "Low gear again" &&
               std::abs(pwm.GetPulseMicrosecond() - low.value()) < 2 &&
               sd::GetNumber("Bench/Input Speed (rpm)", 0) > 500;
      },
      10s))
      << "pulse " << pwm.GetPulseMicrosecond() << " us";
  EXPECT_TRUE(WaitFor(
      [] { return sd::GetString("Bench/Shift Test/Step", "") == "Done"; },
      10s))
      << sd::GetString("Bench/Shift Test/Step", "");
  Disable();
  EXPECT_FALSE(m_robot.GetTrip()) << *m_robot.GetTrip();
}

TEST_F(RobotTest, SweepWritesMeasuredPoints) {
  Choose("Bench/Mechanism", "CVT");
  Tare();
  frc::sim::DriverStationSim::SetTest(true);
  frc::sim::DriverStationSim::SetEnabled(true);
  frc::sim::DriverStationSim::NotifyNewData();
  WaitForFirstPoint(60s);
  Disable();

  EXPECT_FALSE(m_robot.GetTrip()) << *m_robot.GetTrip();
  // CVT, point 0, measured.
  ExpectFirstRow("CVT,0,true,");
  EXPECT_EQ(m_robot.GetMechanism(), Mechanism::kCVT);
}

TEST_F(RobotTest, SingleRatioAutoRunsWithoutTheServo) {
  Choose("Bench/Auto Routine", "Single-ratio sweep");
  Tare();
  frc::sim::DriverStationSim::SetAutonomous(true);
  frc::sim::DriverStationSim::SetEnabled(true);
  frc::sim::DriverStationSim::NotifyNewData();
  WaitForFirstPoint(40s);
  Disable();

  EXPECT_EQ(m_robot.GetMechanism(), Mechanism::kFixed);
  EXPECT_EQ(m_robot.GetTransmission().GetShiftState(),
            gaitlib::ShiftState::kEngaged);
  EXPECT_FALSE(m_robot.GetTrip()) << *m_robot.GetTrip();
  ExpectFirstRow("single-ratio-sweep,0,true,");
  EXPECT_NEAR(sd::GetNumber("Bench/Sweep/Last Measured Ratio", 0),
              bench::kFixedRatio, 0.03);
  EXPECT_NEAR(sd::GetNumber("Bench/Sweep/Last Efficiency", 0), 0.9, 0.03);

  // Autonomous on "Do nothing" starts no run. (The simulated shafts have no
  // friction, so they're still coasting from the sweep.)
  ASSERT_NE(m_robot.GetReport(), nullptr);
  auto path = m_robot.GetReport()->GetPath();
  Choose("Bench/Auto Routine", "Do nothing");
  frc::sim::DriverStationSim::SetAutonomous(true);
  frc::sim::DriverStationSim::SetEnabled(true);
  frc::sim::DriverStationSim::NotifyNewData();
  // Nothing to wait for: give a run time to start, if one wrongly would.
  std::this_thread::sleep_for(1s);
  ASSERT_NE(m_robot.GetReport(), nullptr);
  EXPECT_EQ(m_robot.GetReport()->GetPath(), path);
}

TEST_F(RobotTest, TractionLimitRampsOnTheChosenMechanism) {
  Choose("Bench/Mechanism", "Fixed-ratio");
  Choose("Bench/Auto Routine", "Traction limit");
  Tare();
  frc::sim::DriverStationSim::SetAutonomous(true);
  frc::sim::DriverStationSim::SetEnabled(true);
  frc::sim::DriverStationSim::NotifyNewData();
  // Spin up, settle 1.5 s and measure the reference for 2 s, then ramp.
  EXPECT_TRUE(WaitFor(
      [this] {
        return m_robot.GetTrip() ||
               (sd::GetString("Bench/Traction/Phase", "") == "Ramp" &&
                sd::GetNumber("Bench/Setpoint/Load Torque (ft-lb)", 0) > 0.0 &&
                sd::GetNumber(
                    "Bench/Motors/Load/Torque Current Setpoint (A)", 0) < 0.0);
      },
      20s))
      << "never started ramping the load";

  EXPECT_FALSE(m_robot.GetTrip()) << *m_robot.GetTrip();
  EXPECT_EQ(m_robot.GetMechanism(), Mechanism::kFixed);
  EXPECT_EQ(sd::GetString("Bench/Traction/Phase", ""), "Ramp");
  // No slip yet: the simulated transmission only slips past 0.6 ft-lb.
  EXPECT_NEAR(sd::GetNumber("Bench/Traction/Slip (%)", 100), 0.0, 3.0);
  EXPECT_GT(sd::GetNumber("Bench/Setpoint/Load Torque (ft-lb)", 0), 0.0);
  // Braking forward rotation takes negative torque current.
  EXPECT_LT(sd::GetNumber("Bench/Motors/Load/Torque Current Setpoint (A)", 0),
            0.0);
  ASSERT_NE(m_robot.GetTractionReport(), nullptr);
  EXPECT_TRUE(m_robot.GetTractionReport()->IsOpen());

  Disable();
  EXPECT_EQ(sd::GetString("Bench/Setpoint/Drive Mode", ""), "Stopped");
}

}  // namespace

TEST_F(RobotTest, ServoRoutinesMoveTheServo) {
  Choose("Bench/Mechanism", "CVT");
  Choose("Bench/Auto Routine", "Servo home");
  frc::sim::PWMSim pwm{bench::kServoChannel};
  frc::sim::DriverStationSim::SetAutonomous(true);
  frc::sim::DriverStationSim::SetEnabled(true);
  frc::sim::DriverStationSim::NotifyNewData();
  auto middle = (bench::kServoStartPulse + bench::kServoEndPulse) / 2;
  EXPECT_TRUE(WaitFor(
      [&] { return pwm.GetPulseMicrosecond() == middle.value(); }, 5s))
      << "pulse " << pwm.GetPulseMicrosecond() << " us";
  // Holds it with the motors stopped.
  std::this_thread::sleep_for(200ms);
  EXPECT_EQ(pwm.GetPulseMicrosecond(), middle.value());
  EXPECT_EQ(sd::GetString("Bench/Setpoint/Drive Mode", ""), "Stopped");
  EXPECT_EQ(m_robot.GetMechanism(), Mechanism::kFixed);
  EXPECT_FALSE(m_robot.GetTrip());
  Disable();

  // Either end of the travel.
  for (auto [routine, pulse] :
       {std::pair{"Servo start (0 deg)", bench::kServoStartPulse},
        std::pair{"Servo end (320 deg)", bench::kServoEndPulse}}) {
    Choose("Bench/Auto Routine", routine);
    frc::sim::DriverStationSim::SetAutonomous(true);
    frc::sim::DriverStationSim::SetEnabled(true);
    frc::sim::DriverStationSim::NotifyNewData();
    EXPECT_TRUE(WaitFor(
        [&] { return pwm.GetPulseMicrosecond() == pulse.value(); }, 5s))
        << routine << ": pulse " << pwm.GetPulseMicrosecond() << " us";
    Disable();
  }

  // Teleop gets the chosen mechanism back, servo and all.
  SetEnabled(true);
  EXPECT_TRUE(WaitFor([&] { return m_robot.GetMechanism() == Mechanism::kCVT; },
                      5s));
}

TEST_F(RobotTest, TeleopLeavesTheServoAloneUntilARatioIsSet) {
  Choose("Bench/Mechanism", "CVT");
  frc::sim::PWMSim pwm{bench::kServoChannel};
  pwm.ResetData();
  SetManual(0.0, 0, 0.0);
  SetEnabled(true);
  ASSERT_TRUE(WaitFor(
      [] { return sd::GetString("Bench/Setpoint/Drive Mode", "") == "Track"; },
      5s));
  std::this_thread::sleep_for(200ms);
  EXPECT_EQ(pwm.GetPulseMicrosecond(), 0) << "the servo was driven";

  // Typing a ratio in moves it.
  sd::PutNumber("Bench/Manual/Ratio", bench::CVTConfig().minRatio);
  EXPECT_TRUE(WaitFor(
      [&] {
        return pwm.GetPulseMicrosecond() == bench::kServoStartPulse.value();
      },
      5s))
      << "pulse " << pwm.GetPulseMicrosecond() << " us";
}

TEST_F(RobotTest, TeleopServoAngleMovesTheCVTServo) {
  Choose("Bench/Mechanism", "CVT");
  frc::sim::PWMSim pwm{bench::kServoChannel};
  SetManual(0.0, 0, 0.0);
  sd::PutNumber("Bench/Manual/Servo Angle (deg)", 80.0);  // a quarter of 320
  SetEnabled(true);
  auto pulse = bench::kServoStartPulse +
               0.25 * (bench::kServoEndPulse - bench::kServoStartPulse);
  EXPECT_TRUE(WaitFor(
      [&] { return pwm.GetPulseMicrosecond() == pulse.value(); }, 5s))
      << "pulse " << pwm.GetPulseMicrosecond() << " us";
  // Past the end clamps to it.
  sd::PutNumber("Bench/Manual/Servo Angle (deg)", 400.0);
  EXPECT_TRUE(WaitFor(
      [&] {
        return pwm.GetPulseMicrosecond() == bench::kServoEndPulse.value();
      },
      5s))
      << "pulse " << pwm.GetPulseMicrosecond() << " us";
  sd::PutNumber("Bench/Manual/Servo Angle (deg)", -1.0);
}
