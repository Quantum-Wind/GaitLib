// Copyright (c) 2026 Quantum Wind
// SPDX-License-Identifier: BSD-3-Clause

#include <string>
#include <thread>
#include <vector>

#include <frc/geometry/Pose2d.h>
#include <frc/simulation/DriverStationSim.h>
#include <frc/simulation/SimHooks.h>
#include <gtest/gtest.h>
#include <networktables/NetworkTableInstance.h>
#include <networktables/StructTopic.h>
#include <units/length.h>

#include "Robot.h"

namespace {

/** Runs the robot program on its own thread, under simulated time. */
class RobotTest : public testing::Test {
 protected:
  void SetUp() override {
    frc::sim::PauseTiming();
    frc::sim::DriverStationSim::ResetData();
    m_thread = std::thread{[this] { m_robot.StartCompetition(); }};
    frc::sim::StepTiming(0_ms);
  }

  void TearDown() override {
    m_robot.EndCompetition();
    m_thread.join();
  }

  void SetEnabled(bool enabled, bool autonomous) {
    frc::sim::DriverStationSim::SetAutonomous(autonomous);
    frc::sim::DriverStationSim::SetEnabled(enabled);
    frc::sim::DriverStationSim::NotifyNewData();
  }

  Robot m_robot;
  std::thread m_thread;
};

/** Every combination the robot should be racing, in lane order. */
std::vector<std::string> Prefixes() {
  std::vector<std::string> prefixes;
  for (auto mechanism : {Mechanism::kCVT, Mechanism::kTwoSpeed}) {
    for (const auto& policy : ShiftPolicies(mechanism)) {
      prefixes.push_back(Robot::TopicPrefix(mechanism, policy.name));
    }
  }
  return prefixes;
}

frc::Pose2d Pose(const std::string& prefix) {
  return nt::NetworkTableInstance::GetDefault()
      .GetStructTopic<frc::Pose2d>(prefix + "/Pose")
      .Subscribe({})
      .Get();
}

double Number(const std::string& topic) {
  return nt::NetworkTableInstance::GetDefault().GetEntry(topic).GetDouble(-1.0);
}

std::string String(const std::string& topic) {
  return nt::NetworkTableInstance::GetDefault().GetEntry(topic).GetString("");
}

bool Finished(const std::string& prefix) {
  return nt::NetworkTableInstance::GetDefault()
      .GetEntry(prefix + "/Auto/Finished")
      .GetBoolean(false);
}

}  // namespace

class RobotAutoTest : public RobotTest {
 protected:
  /** Selects `test` on the chooser and runs autonomous for `duration`. */
  void RunAuto(const char* test, units::second_t duration) {
    nt::NetworkTableInstance::GetDefault()
        .GetEntry("/SmartDashboard/Auto Test/selected")
        .SetString(test);
    frc::sim::StepTiming(100_ms);
    SetEnabled(true, true);
    frc::sim::StepTiming(duration);
  }
};

TEST_F(RobotAutoTest, SpeedTestDrivesEveryCombination40Feet) {
  auto prefixes = Prefixes();
  ASSERT_EQ(prefixes.size(), 12u);
  RunAuto(Robot::kAutoTests[0].name, 1_s);
  for (const auto& prefix : prefixes) {
    EXPECT_EQ(String(prefix + "/Mode"), "Speed");
  }

  frc::sim::StepTiming(9_s);
  for (size_t lane = 0; lane < prefixes.size(); ++lane) {
    SCOPED_TRACE(prefixes[lane]);
    const auto& prefix = prefixes[lane];
    ASSERT_TRUE(Finished(prefix));
    // Sprinting ~2.3 s plus braking at 15 ft/s^2 from top speed.
    EXPECT_GT(Number(prefix + "/Auto/Time (s)"), 2.0);
    EXPECT_LT(Number(prefix + "/Auto/Time (s)"), 7.0);
    EXPECT_GT(Number(prefix + "/Auto/Energy (ft-lb)"), 0.0);
    // Each one comes to rest on the line, in its own lane.
    auto start = Robot::LaneStart(lane);
    auto pose = Pose(prefix);
    EXPECT_NEAR(units::foot_t{pose.X() - start.X()}.value(), 40.0, 0.3);
    EXPECT_LT(units::math::abs(pose.Y() - start.Y()), 0.5_ft);
    EXPECT_NEAR(Number(prefix + "/Speed (ft-s)"), 0.0, 0.5);
  }
  SetEnabled(false, true);
  frc::sim::StepTiming(100_ms);
}

TEST_F(RobotAutoTest, EfficiencyTestDrivesEveryCombination10Feet) {
  auto prefixes = Prefixes();
  RunAuto(Robot::kAutoTests[1].name, 1_s);
  for (const auto& prefix : prefixes) {
    EXPECT_EQ(String(prefix + "/Mode"), "Efficiency");
  }

  frc::sim::StepTiming(5_s);
  for (const auto& prefix : prefixes) {
    SCOPED_TRACE(prefix);
    ASSERT_TRUE(Finished(prefix));
    EXPECT_GT(Number(prefix + "/Auto/Time (s)"), 0.5);
    EXPECT_GT(Number(prefix + "/Auto/Energy (ft-lb)"), 0.0);
    EXPECT_NEAR(Number(prefix + "/Auto/Distance (ft)"), 10.0, 0.3);
    EXPECT_NEAR(Number(prefix + "/Speed (ft-s)"), 0.0, 0.5);
  }
  SetEnabled(false, true);
  frc::sim::StepTiming(100_ms);
}

TEST_F(RobotAutoTest, MPCTimingPublishesSolveTimesAndMovesNothing) {
  auto prefixes = Prefixes();
  RunAuto(Robot::kAutoTests[2].name, 3_s);

  const std::string table{Robot::kMPCTimingTable};
  // About one call per 20 ms loop.
  EXPECT_GT(Number(table + "/Calls"), 100.0);
  EXPECT_GT(Number(table + "/Solve Time (ms)"), 0.0);
  EXPECT_GE(Number(table + "/Worst (ms)"), Number(table + "/Average (ms)"));
  EXPECT_GE(Number(table + "/Ratio"), CVTConfig().minRatio);
  EXPECT_LE(Number(table + "/Ratio"), CVTConfig().maxRatio);

  // Nothing was driven.
  for (size_t lane = 0; lane < prefixes.size(); ++lane) {
    SCOPED_TRACE(prefixes[lane]);
    auto start = Robot::LaneStart(lane);
    auto pose = Pose(prefixes[lane]);
    EXPECT_LT(units::math::abs(pose.X() - start.X()), 0.1_ft);
    EXPECT_NEAR(Number(prefixes[lane] + "/Speed (ft-s)"), 0.0, 0.01);
  }
  SetEnabled(false, true);
  frc::sim::StepTiming(100_ms);
}

TEST(RobotMPCTimingTest, ContextScriptsASprint) {
  auto top = ModuleGeometry().maxWheelSpeed;
  auto rising = Robot::MPCTimingContext(1_s, 1.0, 12_V, 20_ms);
  EXPECT_EQ(rising.wheelSpeed, top);
  EXPECT_NEAR(units::feet_per_second_t{rising.measuredWheelSpeed}.value(),
              units::feet_per_second_t{top / 2.0}.value(), 1e-9);
  auto falling = Robot::MPCTimingContext(3_s, 1.0, 12_V, 20_ms);
  EXPECT_EQ(falling.wheelSpeed, 0_fps);
  EXPECT_NEAR(units::feet_per_second_t{falling.measuredWheelSpeed}.value(),
              units::feet_per_second_t{top / 2.0}.value(), 1e-9);
  auto repeated = Robot::MPCTimingContext(5_s, 1.0, 12_V, 20_ms);
  EXPECT_EQ(repeated.measuredWheelSpeed, rising.measuredWheelSpeed);
}

TEST(RobotLanesTest, LanesFitAcrossTheField) {
  for (size_t lane = 1; lane < 12; ++lane) {
    units::foot_t spacing =
        Robot::LaneStart(lane).Y() - Robot::LaneStart(lane - 1).Y();
    EXPECT_NEAR(spacing.value(), 2.2, 1e-9);
  }
  // The field is 26.9 ft wide; a lane's robot is 2 ft.
  EXPECT_LT(units::foot_t{Robot::LaneStart(11).Y()}, 25.9_ft);
}
