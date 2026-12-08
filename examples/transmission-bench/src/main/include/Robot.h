// Copyright (c) 2026 Quantum Wind
// SPDX-License-Identifier: BSD-3-Clause

#pragma once

#include <memory>
#include <optional>
#include <string_view>

#include <frc/TimedRobot.h>
#include <frc/smartdashboard/SendableChooser.h>
#include <gaitlib/hardware/ServoActuator.h>
#include <gaitlib/transmission/Transmission.h>
#include <units/time.h>
#include <units/torque.h>

#include "AutoRoutine.h"
#include "BenchSafety.h"
#include "BenchSim.h"
#include "Dynamometer.h"
#include "EfficiencyMeter.h"
#include "LoadCell.h"
#include "LoadCellCalibrator.h"
#include "LoadCellIOSim.h"
#include "ShiftTestSequencer.h"
#include "SweepReport.h"
#include "SweepSequencer.h"
#include "TractionReport.h"
#include "TractionSequencer.h"

/**
 * Transmission efficiency bench: a Falcon 500 drives the transmission input,
 * a second Falcon 500 loads its output, a load cell measures the output
 * torque, and a servo shifts it through GaitLib's own transmission logic.
 *
 * - Disabled: everything neutral. Tare and calibrate the load cell from the
 *   dashboard (Bench/Load Cell/...), or run the calibration routine
 *   (Bench/Calibration/...).
 * - Teleop: run the operating point set on the dashboard (Bench/Manual/...),
 *   with a live efficiency reading.
 * - Test: the efficiency sweep, open-loop voltage points over the range each
 *   ratio can reach (VoltageSweepGrid()), writing a CSV under
 *   <operating directory>/bench/ and printing a summary when done.
 * - Autonomous: run the routine picked on Bench/Auto Routine (AutoRoutine):
 *   a spin-up check or a single-ratio sweep, both on the fixed-ratio
 *   mechanism, written and summarized like a sweep; or a traction-limit
 *   sweep on the chosen mechanism, which finds the load each ratio and speed
 *   slips at; or the two-speed shift test, the input motor alone at a
 *   dashboard voltage through one upshift and one downshift, open-loop
 *   (Bench/Shift Test/...); or a servo routine, which
 *   moves the servo to the middle or either end of its travel.
 *
 * The mechanism (CVT, two-speed or fixed ratio) is picked on the
 * Bench/Mechanism chooser and takes effect when teleop or test starts. Every enabled mode stops on a
 * safety trip (overspeed, stall, load cell fault, transmission fault) until
 * it's re-enabled.
 */
class Robot : public frc::TimedRobot {
 public:
  Robot();

  void RobotPeriodic() override;
  void DisabledInit() override;
  void DisabledPeriodic() override;
  void AutonomousInit() override;
  void AutonomousPeriodic() override;
  void TeleopInit() override;
  void TeleopPeriodic() override;
  void TestInit() override;
  void TestPeriodic() override;

  /** The mechanism on the bench right now. */
  Mechanism GetMechanism() const { return m_mechanism; }
  /** The running transmission. */
  const gaitlib::Transmission& GetTransmission() const {
    return *m_transmission;
  }
  /** The last sweep's results, if a sweep has run. */
  const SweepReport* GetReport() const {
    return m_report ? &*m_report : nullptr;
  }
  /** The last traction-limit sweep's results, if one has run. */
  const TractionReport* GetTractionReport() const {
    return m_tractionReport ? &*m_tractionReport : nullptr;
  }
  /** Why the bench stopped, if it did. */
  std::optional<std::string_view> GetTrip() const { return m_safety.GetTrip(); }

 private:
  /** Builds the transmission (and simulation) for `mechanism`. */
  void SetMechanism(Mechanism mechanism);
  /** Switches to the chooser's mechanism if it changed. */
  void ApplyMechanismChoice();
  /** Reads every sensor and advances the transmission. Start of every loop. */
  void Sense();
  /**
   * Runs the bench at `setpoint` through the transmission's drive command. A
   * ratio of zero or less requests none, so the actuator isn't moved.
   */
  void Run(const SweepSetpoint& setpoint);
  /** Neutral everything. */
  void StopBench();
  /** One loop's sample for an EfficiencyMeter. */
  EfficiencySample Sample() const;
  /**
   * Starts sweeping `points` (skipping, and printing, any the bench can't
   * reach), with results in a file named `name`.
   */
  void StartSweep(std::string_view name, std::vector<OperatingPoint> points);
  /** Advances the sweep one loop; stops the bench once it's over. */
  void RunSweep();
  /** Prints the sweep summary, once. */
  void FinishSweep(std::string_view why);
  /** Starts the traction-limit sweep on the current mechanism. */
  void StartTraction();
  /** Advances the traction-limit sweep one loop. */
  void RunTraction();
  /** Prints the traction-limit summary, once. */
  void FinishTraction(std::string_view why);
  /** Starts the two-speed shift test with the dashboard's settings. */
  void StartShiftTest();
  /** Advances the shift test one loop. */
  void RunShiftTest();
  /** Prints the shift test's results, once. */
  void FinishShiftTest(std::string_view why);
  /** Starts, advances or cancels the calibration routine from the dashboard. */
  void UpdateCalibration();
  /** Saves, publishes and applies a finished calibration. */
  void FinishCalibration();
  /** Abandons a running calibration. */
  void CancelCalibration(std::string_view why);

  Mechanism m_mechanism = Mechanism::kCVT;
  Dynamometer m_dynamometer;
  /** The simulated load cell's IO in simulation, owned by m_loadCell. */
  LoadCellIOSim* m_loadCellSim = nullptr;
  LoadCell m_loadCell;
  std::unique_ptr<gaitlib::Transmission> m_transmission;
  std::unique_ptr<BenchSim> m_sim;
  BenchSafety m_safety{{bench::kMaxShaftSpeed, bench::kStallFraction,
                        bench::kStallTime, bench::kMaxMotorTemperature}};
  frc::SendableChooser<Mechanism> m_mechanismChooser;
  frc::SendableChooser<AutoRoutine> m_autoChooser;

  // Disabled: the load cell calibration routine, while it runs.
  std::optional<LoadCellCalibrator> m_calibrator;

  // Teleop.
  units::torque::foot_pound_t m_manualLoad = 0_ftlb;
  EfficiencyMeter m_liveMeter;
  EfficiencyResult m_live;

  // Test.
  std::optional<SweepSequencer> m_sweep;
  /**
   * The servo while a servo routine holds it. Owns the servo's PWM
   * channel, so it's released before any transmission is built.
   */
  std::optional<gaitlib::hardware::ServoActuator> m_homeServo;
  std::optional<SweepReport> m_report;
  EfficiencyMeter m_pointMeter;

  // Autonomous traction-limit sweep.
  std::optional<TractionSequencer> m_traction;
  std::optional<TractionReport> m_tractionReport;
  /** Averages over the time the current point has been slipping. */
  EfficiencyMeter m_slipMeter;
  // Autonomous two-speed shift test.
  std::optional<ShiftTestSequencer> m_shiftTest;
  bool m_shiftTestReported = false;
};
