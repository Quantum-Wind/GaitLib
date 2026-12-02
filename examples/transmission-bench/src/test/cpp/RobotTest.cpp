// Copyright (c) 2026 Quantum Wind
// SPDX-License-Identifier: BSD-3-Clause

// End-to-end: the robot program against the simulated bench (BenchSim, which
// has a known 90% efficiency). Phoenix's simulation runs on wall-clock time,
// so these run in real time.

#include <chrono>
#include <cmath>
#include <cstdio>
#include <fstream>
#include <string>
#include <thread>

#include <frc/simulation/DriverStationSim.h>
#include <frc/smartdashboard/SmartDashboard.h>
#include <gtest/gtest.h>
#include <networktables/NetworkTableInstance.h>

#include "Robot.h"

using namespace std::chrono_literals;
using sd = frc::SmartDashboard;

namespace {

class RobotTest : public testing::Test {
 protected:
  void SetUp() override {
    frc::sim::DriverStationSim::ResetData();
    m_thread = std::thread{[this] { m_robot.StartCompetition(); }};
    std::this_thread::sleep_for(500ms);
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

  /** Tares the (unloaded) load cell while disabled. */
  void Tare() {
    sd::PutBoolean("Bench/Load Cell/Tare", true);
    std::this_thread::sleep_for(200ms);
  }

  void RunManual(double ratio, double rpm, double torque,
                 std::chrono::milliseconds duration) {
    sd::PutNumber("Bench/Manual/Ratio", ratio);
    sd::PutNumber("Bench/Manual/Input Speed (rpm)", rpm);
    sd::PutNumber("Bench/Manual/Load Torque (ft-lb)", torque);
    SetEnabled(true);
    std::this_thread::sleep_for(duration);
  }

  /** Prints what the bench measured, for the test log. */
  static void PrintLive(const char* name) {
    std::printf("%s: efficiency %.4f, measured ratio %.4f\n", name,
                sd::GetNumber("Bench/Live/Efficiency", 0),
                sd::GetNumber("Bench/Live/Measured Ratio", 0));
  }

  Robot m_robot;
  std::thread m_thread;
};

TEST_F(RobotTest, CVTMeasuresSimulatedEfficiency) {
  nt::NetworkTableInstance::GetDefault()
      .GetEntry("/SmartDashboard/Bench/Mechanism/selected")
      .SetString("CVT");
  Tare();
  RunManual(1.5, 3000, 0.5, 10s);
  PrintLive("CVT");

  EXPECT_FALSE(m_robot.GetTrip()) << *m_robot.GetTrip();
  EXPECT_EQ(m_robot.GetMechanism(), Mechanism::kCVT);
  EXPECT_NEAR(sd::GetNumber("Bench/Input Speed (rpm)", 0), 3000, 100);
  EXPECT_NEAR(sd::GetNumber("Bench/Live/Measured Ratio", 0), 1.5, 0.05);
  EXPECT_NEAR(sd::GetNumber("Bench/Live/Efficiency", 0), 0.9, 0.03);
  EXPECT_NEAR(sd::GetNumber("Bench/Output Torque (ft-lb)", 0), 0.5, 0.03);
}

TEST_F(RobotTest, TwoSpeedShiftsAndMeasuresSimulatedEfficiency) {
  nt::NetworkTableInstance::GetDefault()
      .GetEntry("/SmartDashboard/Bench/Mechanism/selected")
      .SetString("Two-speed");
  Tare();
  // Gear 0 (1.6) to gear 1 (0.9) under way.
  RunManual(1.6, 2000, 0.0, 2s);
  RunManual(0.9, 2000, 0.5, 10s);
  PrintLive("Two-speed");

  EXPECT_FALSE(m_robot.GetTrip()) << *m_robot.GetTrip();
  EXPECT_EQ(m_robot.GetMechanism(), Mechanism::kTwoSpeed);
  EXPECT_EQ(m_robot.GetTransmission().GetShiftState(),
            gaitlib::ShiftState::kEngaged);
  EXPECT_DOUBLE_EQ(m_robot.GetTransmission().GetEffectiveRatio(), 0.9);
  EXPECT_NEAR(sd::GetNumber("Bench/Live/Measured Ratio", 0), 0.9, 0.03);
  EXPECT_NEAR(sd::GetNumber("Bench/Live/Efficiency", 0), 0.9, 0.03);
}

TEST_F(RobotTest, SweepWritesMeasuredPoints) {
  // NetworkTables outlives each test: pick the mechanism explicitly.
  nt::NetworkTableInstance::GetDefault()
      .GetEntry("/SmartDashboard/Bench/Mechanism/selected")
      .SetString("CVT");
  Tare();
  frc::sim::DriverStationSim::SetTest(true);
  frc::sim::DriverStationSim::SetEnabled(true);
  frc::sim::DriverStationSim::NotifyNewData();
  std::this_thread::sleep_for(20s);
  SetEnabled(false);
  std::this_thread::sleep_for(200ms);

  ASSERT_NE(m_robot.GetReport(), nullptr);
  EXPECT_FALSE(m_robot.GetTrip()) << *m_robot.GetTrip();
  std::ifstream csv{m_robot.GetReport()->GetPath()};
  ASSERT_TRUE(csv.is_open());
  std::string header;
  std::string first;
  std::getline(csv, header);
  ASSERT_TRUE(std::getline(csv, first)) << "no point finished";
  std::printf("%s\n%s\n%s", header.c_str(), first.c_str(),
              m_robot.GetReport()->FormatTable().c_str());
  // CVT, point 0, measured.
  EXPECT_EQ(first.rfind("CVT,0,true,", 0), 0u);
  EXPECT_EQ(m_robot.GetMechanism(), Mechanism::kCVT);
}

TEST_F(RobotTest, SingleRatioAutoRunsWithoutTheServo) {
  nt::NetworkTableInstance::GetDefault()
      .GetEntry("/SmartDashboard/Bench/Auto Routine/selected")
      .SetString("Single-ratio sweep");
  Tare();
  frc::sim::DriverStationSim::SetAutonomous(true);
  frc::sim::DriverStationSim::SetEnabled(true);
  frc::sim::DriverStationSim::NotifyNewData();
  std::this_thread::sleep_for(12s);
  SetEnabled(false);
  std::this_thread::sleep_for(200ms);

  EXPECT_EQ(m_robot.GetMechanism(), Mechanism::kFixed);
  EXPECT_EQ(m_robot.GetTransmission().GetShiftState(),
            gaitlib::ShiftState::kEngaged);
  ASSERT_NE(m_robot.GetReport(), nullptr);
  EXPECT_FALSE(m_robot.GetTrip()) << *m_robot.GetTrip();
  std::ifstream csv{m_robot.GetReport()->GetPath()};
  ASSERT_TRUE(csv.is_open());
  std::string header;
  std::string first;
  std::getline(csv, header);
  ASSERT_TRUE(std::getline(csv, first)) << "no point finished";
  std::printf("%s\n%s\n%s", header.c_str(), first.c_str(),
              m_robot.GetReport()->FormatTable().c_str());
  EXPECT_EQ(first.rfind("single-ratio-sweep,0,true,", 0), 0u);
  EXPECT_NEAR(sd::GetNumber("Bench/Sweep/Last Measured Ratio", 0),
              bench::kFixedRatio, 0.03);
  EXPECT_NEAR(sd::GetNumber("Bench/Sweep/Last Efficiency", 0), 0.9, 0.03);

  // Autonomous on "Do nothing" starts no run. (The simulated shafts have no
  // friction, so they're still coasting from the sweep.)
  auto path = m_robot.GetReport()->GetPath();
  nt::NetworkTableInstance::GetDefault()
      .GetEntry("/SmartDashboard/Bench/Auto Routine/selected")
      .SetString("Do nothing");
  std::this_thread::sleep_for(200ms);  // the chooser reads it next loop
  frc::sim::DriverStationSim::SetAutonomous(true);
  frc::sim::DriverStationSim::SetEnabled(true);
  frc::sim::DriverStationSim::NotifyNewData();
  std::this_thread::sleep_for(1s);
  ASSERT_NE(m_robot.GetReport(), nullptr);
  EXPECT_EQ(m_robot.GetReport()->GetPath(), path);
}

TEST_F(RobotTest, TractionLimitRampsOnTheChosenMechanism) {
  auto table = nt::NetworkTableInstance::GetDefault();
  table.GetEntry("/SmartDashboard/Bench/Mechanism/selected")
      .SetString("Fixed-ratio");
  table.GetEntry("/SmartDashboard/Bench/Auto Routine/selected")
      .SetString("Traction limit");
  Tare();
  frc::sim::DriverStationSim::SetAutonomous(true);
  frc::sim::DriverStationSim::SetEnabled(true);
  frc::sim::DriverStationSim::NotifyNewData();
  // Spin up, settle 1.5 s and measure the reference for 2 s: ramping by 6 s.
  std::this_thread::sleep_for(6s);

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

  SetEnabled(false);
  std::this_thread::sleep_for(200ms);
  EXPECT_EQ(sd::GetString("Bench/Setpoint/Drive Mode", ""), "Stopped");
}

}  // namespace
