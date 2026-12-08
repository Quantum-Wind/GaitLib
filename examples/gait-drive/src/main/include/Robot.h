// Copyright (c) 2026 Quantum Wind
// SPDX-License-Identifier: BSD-3-Clause

#pragma once

#include <array>
#include <memory>
#include <string>
#include <string_view>
#include <vector>

#include <frc/TimedRobot.h>
#include <frc/Timer.h>
#include <frc/XboxController.h>
#include <frc/geometry/Pose2d.h>
#include <frc/kinematics/ChassisSpeeds.h>
#include <frc/smartdashboard/Field2d.h>
#include <frc/smartdashboard/SendableChooser.h>
#include <gaitlib/control/shifting/ShiftPolicy.h>
#include <gaitlib/drive/GaitDrive.h>
#include <networktables/BooleanTopic.h>
#include <networktables/DoubleTopic.h>
#include <networktables/IntegerTopic.h>
#include <units/energy.h>
#include <units/length.h>
#include <units/time.h>

#include "DriveTelemetry.h"
#include "Hardware.h"

/**
 * In simulation, every combination of transmission (CVT, geared) and shift
 * policy runs as its own drivetrain at the same time, each in its own lane
 * down the field, publishing under /Gait/<Mechanism>/<Policy>/ (see
 * advantagescope/GaitDrive.json for a layout). A real robot has one
 * drivetrain: the CVT with ratio search.
 *
 * Autonomous runs the test picked on the "Auto Test" chooser: every
 * drivetrain drives the same distance at full throttle and brakes to rest on
 * the line (all at the same deceleration), so they all cover the same ground
 * and finish in the same place. Time and energy include the braking.
 * - Speed (40 ft), in speed mode: compare the time to cover it.
 * - Efficiency (10 ft), in efficiency mode: compare the energy it took.
 * Each one's distance, time, and energy are published under its Auto/, and
 * a results table is printed when the last one finishes. It's meant for
 * simulation: on a real robot the speed test needs about 45 ft of floor.
 * - MPC timing: commands nothing (every drivetrain stays in neutral) and only
 *   runs the CVT's MPCPolicy once per loop on a scripted sprint, publishing
 *   how long each call takes under /Gait/MPC Timing/. Run it on a roboRIO to
 *   measure MPC on its processor; deploy builds release, which is what counts.
 *
 * Teleop drives every drivetrain with the same stick: left stick drives
 * (field-relative), right stick turns. A selects speed mode, B efficiency
 * mode, X auto mode.
 *
 * Test mode is the bench reliability test: the module drives at a constant
 * speed while the ratio alternates between the ends of its range, logging
 * shifts, faults, and energy. Run it with the module on the test rig.
 */
class Robot : public frc::TimedRobot {
 public:
  /** An autonomous test: drive `distance` at full throttle in `mode`. */
  struct AutoTest {
    const char* name;
    units::foot_t distance;
    gaitlib::GaitMode mode;
    /** Only time MPC; command nothing. */
    bool mpcTiming;
  };

  /** The tests on the "Auto Test" chooser; the first is the default. */
  static constexpr std::array<AutoTest, 3> kAutoTests{{
      {"Speed (40 ft)", 40_ft, gaitlib::GaitMode::kSpeed, false},
      {"Efficiency (10 ft)", 10_ft, gaitlib::GaitMode::kEfficiency, false},
      {"MPC timing (no motion)", 0_ft, gaitlib::GaitMode::kSpeed, true},
  }};

  /** NetworkTables table the MPC timing test publishes to. */
  static constexpr std::string_view kMPCTimingTable = "/Gait/MPC Timing";

  /**
   * Context for one MPC timing call, `time` into the test: a scripted sprint
   * that repeats every 4 s (full speed commanded while the measured wheel
   * speed ramps up, then zero while it ramps down), at `ratio`.
   */
  static gaitlib::ShiftContext MPCTimingContext(units::second_t time,
                                                double ratio,
                                                units::volt_t batteryVoltage,
                                                units::second_t dt);

  /** One drivetrain: a transmission concept shifted by one policy. */
  struct Combo {
    Mechanism mechanism;
    PolicyOption policy;
    std::unique_ptr<gaitlib::GaitDrive> drive;
    DriveTelemetry telemetry;
    frc::Pose2d start;
    frc::ChassisSpeeds commanded;

    // Autonomous test so far; time and energy are final once finished.
    units::energy::foot_pound_t autoStartEnergy = 0_ftlbf;
    units::second_t autoTime = 0_s;
    units::energy::foot_pound_t autoEnergy = 0_ftlbf;
    bool autoFinished = false;
  };

  /**
   * Start pose of lane `index`: 3 ft from the wall, lanes 2.2 ft apart across
   * the field.
   */
  static frc::Pose2d LaneStart(size_t index);

  /** NetworkTables prefix of a combination's topics. */
  static std::string TopicPrefix(Mechanism mechanism, std::string_view policy);

  Robot();

  void RobotPeriodic() override;
  void DisabledInit() override;
  void AutonomousInit() override;
  void AutonomousPeriodic() override;
  void TeleopInit() override;
  void TeleopPeriodic() override;
  void TestInit() override;
  void TestPeriodic() override;

 private:
  // The only drivetrain on a real robot.
  static constexpr Mechanism kHardwareMechanism = Mechanism::kCVT;

  void DriveAll(const frc::ChassisSpeeds& speeds, bool fieldRelative);
  void SetGaitModeAll(gaitlib::GaitMode mode);
  void PrintAutoResults() const;
  void MPCTimingPeriodic();

  std::vector<Combo> m_combos;
  frc::XboxController m_controller{0};
  frc::Field2d m_field;

  // Autonomous test.
  frc::SendableChooser<size_t> m_autoTestChooser;
  AutoTest m_autoTest = kAutoTests[0];
  frc::Timer m_autoTimer;
  bool m_autoResultsPrinted = false;

  // MPC timing test.
  std::unique_ptr<gaitlib::ShiftPolicy> m_mpc;
  double m_mpcRatio = 1.0;
  int m_mpcCalls = 0;
  int m_mpcFailedSolves = 0;
  units::second_t m_mpcTotalTime = 0_s;
  units::second_t m_mpcWorstTime = 0_s;
  nt::DoublePublisher m_mpcSolveTime;
  nt::DoublePublisher m_mpcAverageTime;
  nt::DoublePublisher m_mpcWorstTimePublisher;
  nt::BooleanPublisher m_mpcSucceeded;
  nt::IntegerPublisher m_mpcCallsPublisher;
  nt::IntegerPublisher m_mpcFailedPublisher;
  nt::DoublePublisher m_mpcRatioPublisher;

  // Bench test state.
  frc::Timer m_benchTimer;
  bool m_benchHighRatio = true;
  int m_benchShifts = 0;
};
