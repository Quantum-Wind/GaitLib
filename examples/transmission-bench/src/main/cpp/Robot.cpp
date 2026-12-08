// Copyright (c) 2026 Quantum Wind
// SPDX-License-Identifier: BSD-3-Clause

#include "Robot.h"

#include <algorithm>
#include <cstdio>
#include <limits>
#include <string>
#include <utility>
#include <vector>

#include <frc/DataLogManager.h>
#include <frc/DriverStation.h>
#include <frc/Filesystem.h>
#include <frc/RobotBase.h>
#include <frc/smartdashboard/SmartDashboard.h>
#include <gaitlib/hardware/CVTIOServo.h>
#include <gaitlib/hardware/DiscreteIOServo.h>
#include <gaitlib/transmission/CVTTransmission.h>
#include <gaitlib/transmission/DiscreteTransmission.h>
#include <gaitlib/transmission/FixedTransmission.h>
#include <fmt/format.h>
#include <units/math.h>

#include "FileTimestamp.h"
#include "LoadCellCalibrationReport.h"
#include "LoadCellIOSerial.h"

using sd = frc::SmartDashboard;

namespace {
constexpr auto kSimPeriod = 5_ms;

// Dashboard keys.
constexpr const char* kManualRatio = "Bench/Manual/Ratio";
constexpr const char* kManualSpeed = "Bench/Manual/Input Speed (rpm)";
constexpr const char* kManualServo = "Bench/Manual/Servo Angle (deg)";
constexpr const char* kManualLoad = "Bench/Manual/Load Torque (ft-lb)";
constexpr const char* kShiftVoltage = "Bench/Shift Test/Input Voltage (V)";
constexpr const char* kShiftHoldTime = "Bench/Shift Test/Hold Time (s)";
constexpr const char* kShiftTorqueCut = "Bench/Shift Test/Torque Cut (s)";
constexpr const char* kShiftStep = "Bench/Shift Test/Step";
constexpr const char* kTare = "Bench/Load Cell/Tare";
constexpr const char* kCalibrate = "Bench/Load Cell/Calibrate";
constexpr const char* kKnownForce = "Bench/Load Cell/Known Force (lbf)";
constexpr const char* kCalWeights = "Bench/Calibration/Weights (lbf)";
constexpr const char* kCalStart = "Bench/Calibration/Start";
constexpr const char* kCalCancel = "Bench/Calibration/Cancel";
constexpr const char* kCalStatus = "Bench/Calibration/Status";
constexpr const char* kCalCode = "Bench/Calibration/Code";
constexpr const char* kCalCodeLine = "Bench/Calibration/Code (one line)";
constexpr const char* kCalPoints = "Bench/Calibration/Points";
constexpr const char* kCalScale = "Bench/Calibration/Scale (lbf per count)";
constexpr const char* kCalFile = "Bench/Calibration/File";

LoadCellCalibratorSettings CalibratorSettings() {
  return {bench::kCalibrationSteadyTime, bench::kCalibrationSteadyBand,
          bench::kCalibrationMinStep};
}

SweepTiming Timing() {
  return {bench::kSettleTime, bench::kMeasureTime, bench::kPhaseTimeout,
          bench::kSpeedTolerance, bench::kLoadRampRate, bench::kSteadyTime};
}

TractionSettings Traction() {
  return {Timing(), bench::kSlipThreshold, bench::kSlipHoldTime,
          bench::kTractionRampRate, bench::kTractionRatioFilterTime,
          bench::kMinRatioEstimationSpeed};
}

BenchLimits Limits() { return SweepLimits(); }

/** Prints the voltage and load range the efficiency sweep covers at each ratio. */
void PrintSweepRanges(const std::vector<double>& ratios) {
  std::printf("Sweep ranges (%d voltages x %d loads per ratio):\n",
              bench::kSweepRatioCount, bench::kSweepRatioCount);
  for (double ratio : ratios) {
    auto range = RangeAtRatio(ratio, Limits());
    if (range.IsEmpty()) {
      std::printf("  ratio %.3f: nothing reachable (needs %.2f V to turn the "
                  "heaviest load, but %.2f V is the most it may have)\n",
                  ratio, range.minVoltage.value(), range.maxVoltage.value());
    } else {
      std::printf("  ratio %.3f: %.2f-%.2f V, up to %.3f ft-lb\n", ratio,
                  range.minVoltage.value(), range.maxVoltage.value(),
                  range.maxLoadTorque.value());
    }
  }
}

/**
 * The Pico on the real bench, or a simulated cell (also stored in `sim`) in
 * simulation.
 */
std::unique_ptr<LoadCellIO> MakeLoadCellIO(LoadCellIOSim*& sim) {
  if (frc::RobotBase::IsSimulation()) {
    auto io = std::make_unique<LoadCellIOSim>();
    sim = io.get();
    return io;
  }
  return std::make_unique<LoadCellIOSerial>(LoadCellIOSerialConfig{
      bench::kLoadCellPort, bench::kLoadCellPortName, bench::kLoadCellBaudRate,
      bench::kLoadCellTimeout, bench::kLoadCellReopenPeriod});
}

std::string_view DriveModeName(gaitlib::DriveMode mode) {
  switch (mode) {
    case gaitlib::DriveMode::kTrack:
      return "Track";
    case gaitlib::DriveMode::kRevMatch:
      return "Rev-match";
    case gaitlib::DriveMode::kNeutral:
      break;
  }
  return "Neutral";
}

/** Both motors' readings under Bench/Motors/, for the log. */
void PublishMotors(const DynamometerReadings& readings,
                   const DynamometerCommands& commands) {
  auto nan = std::numeric_limits<double>::quiet_NaN();
  sd::PutNumber("Bench/Motors/Input/Applied Voltage (V)",
                readings.inputVoltage.value());
  sd::PutNumber("Bench/Motors/Input/Stator Current (A)",
                readings.inputStatorCurrent.value());
  sd::PutNumber("Bench/Motors/Input/Torque Current (A)",
                readings.inputTorqueCurrent.value());
  sd::PutNumber("Bench/Motors/Input/Supply Voltage (V)",
                readings.inputSupplyVoltage.value());
  sd::PutNumber("Bench/Motors/Input/Supply Current (A)",
                readings.inputSupplyCurrent.value());
  sd::PutNumber("Bench/Motors/Input/Temperature (F)",
                readings.inputTemperature.value());
  sd::PutNumber("Bench/Motors/Input/Speed Setpoint (rpm)",
                commands.inputSpeed ? commands.inputSpeed->value() : nan);
  sd::PutNumber("Bench/Motors/Input/Voltage Setpoint (V)",
                commands.inputVoltage ? commands.inputVoltage->value() : nan);
  sd::PutNumber("Bench/Motors/Load/Applied Voltage (V)",
                readings.loadVoltage.value());
  sd::PutNumber("Bench/Motors/Load/Stator Current (A)",
                readings.loadStatorCurrent.value());
  sd::PutNumber("Bench/Motors/Load/Torque Current (A)",
                readings.loadTorqueCurrent.value());
  sd::PutNumber("Bench/Motors/Load/Torque Current Setpoint (A)",
                commands.loadTorqueCurrent.value());
  sd::PutNumber("Bench/Motors/Load/Supply Current (A)",
                readings.loadSupplyCurrent.value());
  sd::PutNumber("Bench/Motors/Load/Temperature (F)",
                readings.loadTemperature.value());
}

void PublishResult(std::string_view prefix, const EfficiencyResult& result) {
  std::string key{prefix};
  auto nan = std::numeric_limits<double>::quiet_NaN();
  sd::PutNumber(key + "Efficiency", result.efficiency.value_or(nan));
  sd::PutNumber(key + "System Efficiency",
                result.systemEfficiency.value_or(nan));
  sd::PutNumber(key + "Measured Ratio", result.measuredRatio.value_or(nan));
  sd::PutNumber(key + "Slip (%)", result.slip ? *result.slip * 100.0 : nan);
  sd::PutNumber(key + "Input Power (hp)", result.inputPower.value());
  sd::PutNumber(key + "Output Power (hp)", result.outputPower.value());
}
}  // namespace

Robot::Robot()
    : m_loadCell{MakeLoadCellIO(m_loadCellSim), bench::kArmLength,
                 bench::kLoadCellScale, bench::kLoadCellFullScale} {
  frc::DataLogManager::Start();
  frc::DriverStation::StartDataLog(frc::DataLogManager::GetLog());

  m_mechanismChooser.SetDefaultOption(std::string{MechanismName(Mechanism::kCVT)},
                                      Mechanism::kCVT);
  m_mechanismChooser.AddOption(std::string{MechanismName(Mechanism::kTwoSpeed)},
                               Mechanism::kTwoSpeed);
  m_mechanismChooser.AddOption(std::string{MechanismName(Mechanism::kFixed)},
                               Mechanism::kFixed);
  sd::PutData("Bench/Mechanism", &m_mechanismChooser);

  // Starts on "Do nothing" every boot, so enabling autonomous never runs a
  // routine nobody picked.
  m_autoChooser.SetDefaultOption(std::string{AutoRoutineName(AutoRoutine::kNone)},
                                 AutoRoutine::kNone);
  for (auto routine : {AutoRoutine::kSpinUpCheck, AutoRoutine::kSingleRatioSweep,
                       AutoRoutine::kTractionLimit, AutoRoutine::kShiftTest,
                       AutoRoutine::kServoHome,
                       AutoRoutine::kServoMin, AutoRoutine::kServoMax}) {
    m_autoChooser.AddOption(std::string{AutoRoutineName(routine)}, routine);
  }
  sd::PutData("Bench/Auto Routine", &m_autoChooser);

  // No ratio until one is typed in, so enabling teleop doesn't move the
  // actuator.
  sd::SetDefaultNumber(kManualRatio, 0.0);
  // Negative: off, Bench/Manual/Ratio sets the ratio.
  sd::SetDefaultNumber(kManualServo, -1.0);
  sd::SetDefaultNumber(kManualSpeed, 0.0);
  sd::SetDefaultNumber(kManualLoad, 0.0);
  sd::SetDefaultNumber(kShiftVoltage, bench::kShiftTestVoltage.value());
  sd::SetDefaultNumber(kShiftHoldTime, bench::kShiftTestHoldTime.value());
  sd::SetDefaultNumber(kShiftTorqueCut, bench::kShiftTestTorqueCutTime.value());
  sd::PutString(kShiftStep, "Idle");
  sd::SetDefaultBoolean(kTare, false);
  sd::SetDefaultBoolean(kCalibrate, false);
  sd::SetDefaultNumber(kKnownForce, 10.0);
  sd::SetDefaultString(kCalWeights, std::string{bench::kCalibrationWeights});
  sd::SetDefaultBoolean(kCalStart, false);
  sd::SetDefaultBoolean(kCalCancel, false);
  sd::PutString(kCalStatus, "Idle: set Start while disabled");

  SetMechanism(Mechanism::kCVT);
  if (frc::RobotBase::IsSimulation()) {
    AddPeriodic([this] { m_sim->Update(kSimPeriod); }, kSimPeriod);
  }
}

void Robot::SetMechanism(Mechanism mechanism) {
  // The old transmission, or a servo routine, owns the servo's PWM
  // channel: free it first.
  m_homeServo.reset();
  m_sim.reset();
  m_transmission.reset();
  m_mechanism = mechanism;
  if (mechanism == Mechanism::kFixed) {
    // No servo: nothing drives PWM, so it can be unplugged.
    m_transmission =
        std::make_unique<gaitlib::FixedTransmission>(bench::kFixedRatio);
  } else if (mechanism == Mechanism::kCVT) {
    m_transmission = std::make_unique<gaitlib::CVTTransmission>(
        bench::CVTConfig(),
        std::make_unique<gaitlib::hardware::CVTIOServo>(bench::CVTServoConfig()));
  } else {
    m_transmission = std::make_unique<gaitlib::DiscreteTransmission>(
        bench::TwoSpeedConfig(),
        std::make_unique<gaitlib::hardware::DiscreteIOServo>(
            bench::TwoSpeedServoConfig()));
  }
  sd::PutData("Bench/Transmission", m_transmission.get());
  if (frc::RobotBase::IsSimulation()) {
    m_sim = std::make_unique<BenchSim>(mechanism, m_dynamometer, *m_loadCellSim);
  }
}

void Robot::ApplyMechanismChoice() {
  Mechanism chosen = m_mechanismChooser.GetSelected();
  if (chosen != m_mechanism) {
    SetMechanism(chosen);
  }
}

void Robot::Sense() {
  m_dynamometer.Refresh();
  m_loadCell.Update();
  m_transmission->Periodic(m_dynamometer.GetContext(GetPeriod()));
}

EfficiencySample Robot::Sample() const {
  const auto& readings = m_dynamometer.GetReadings();
  return {readings.inputSpeed,   readings.inputTorque,
          readings.outputSpeed,  m_loadCell.GetTorque(),
          readings.inputVoltage, readings.inputStatorCurrent,
          GetPeriod()};
}

void Robot::Run(const SweepSetpoint& setpoint) {
  const auto& readings = m_dynamometer.GetReadings();
  auto command = m_transmission->GetDriveCommand();
  bool driving = command.mode == gaitlib::DriveMode::kTrack;
  // On a voltage, the stall check compares against the speed it makes
  // unloaded.
  units::revolutions_per_minute_t expectedSpeed =
      setpoint.inputVoltage
          ? InputSpeedAt(units::math::abs(*setpoint.inputVoltage), 0_ftlb,
                         Limits())
          : setpoint.inputSpeed;
  auto trip = m_safety.Check({readings.inputSpeed, readings.outputSpeed,
                              driving ? expectedSpeed : 0_rpm,
                              m_loadCell.IsConnected(),
                              m_transmission->GetShiftState(), GetPeriod(),
                              readings.inputTemperature,
                              readings.loadTemperature});
  if (trip) {
    StopBench();
    return;
  }

  if (setpoint.ratio > 0.0) {
    m_transmission->RequestRatio(setpoint.ratio);
  }
  command = m_transmission->GetDriveCommand();
  sd::PutNumber("Bench/Setpoint/Ratio", m_transmission->GetRatioSetpoint());
  sd::PutNumber("Bench/Setpoint/Input Speed (rpm)",
                setpoint.inputVoltage ? std::numeric_limits<double>::quiet_NaN()
                                      : setpoint.inputSpeed.value());
  sd::PutNumber("Bench/Setpoint/Input Voltage (V)",
                setpoint.inputVoltage ? setpoint.inputVoltage->value()
                                      : std::numeric_limits<double>::quiet_NaN());
  sd::PutNumber("Bench/Setpoint/Load Torque (ft-lb)",
                setpoint.loadTorque.value());
  sd::PutString("Bench/Setpoint/Drive Mode",
                std::string{DriveModeName(command.mode)});
  switch (command.mode) {
    case gaitlib::DriveMode::kTrack:
      if (setpoint.inputVoltage) {
        m_dynamometer.SetInputVoltage(*setpoint.inputVoltage);
      } else {
        m_dynamometer.SetInputSpeed(setpoint.inputSpeed);
      }
      m_dynamometer.SetLoadTorque(setpoint.loadTorque);
      break;
    case gaitlib::DriveMode::kNeutral:
      // Torque cut: nothing pushes on the transmission while it shifts.
      m_dynamometer.CoastInput();
      m_dynamometer.SetLoadTorque(0_ftlb);
      break;
    case gaitlib::DriveMode::kRevMatch:
      // Spin the input to the output's speed through the next ratio. On a
      // voltage, open-loop: the voltage that speed takes unloaded.
      if (setpoint.inputVoltage) {
        m_dynamometer.SetInputVoltage(bench::kMotor.Voltage(
            0_Nm, readings.outputSpeed * command.ratio * bench::kInputCoupling));
      } else {
        m_dynamometer.SetInputSpeed(readings.outputSpeed * command.ratio);
      }
      m_dynamometer.SetLoadTorque(0_ftlb);
      break;
  }
}

void Robot::StopBench() {
  m_dynamometer.Stop();
  m_transmission->Stop();
  sd::PutNumber("Bench/Setpoint/Ratio", m_transmission->GetRatioSetpoint());
  sd::PutNumber("Bench/Setpoint/Input Speed (rpm)", 0.0);
  sd::PutNumber("Bench/Setpoint/Input Voltage (V)", 0.0);
  sd::PutNumber("Bench/Setpoint/Load Torque (ft-lb)", 0.0);
  sd::PutString("Bench/Setpoint/Drive Mode", "Stopped");
}

void Robot::RobotPeriodic() {
  const auto& readings = m_dynamometer.GetReadings();
  auto estimate = m_dynamometer.GetContext(GetPeriod()).estimatedRatio;
  sd::PutNumber("Bench/Input Speed (rpm)", readings.inputSpeed.value());
  sd::PutNumber("Bench/Output Speed (rpm)", readings.outputSpeed.value());
  sd::PutNumber("Bench/Input Torque (ft-lb)", readings.inputTorque.value());
  sd::PutNumber("Bench/Output Torque (ft-lb)", m_loadCell.GetTorque().value());
  sd::PutNumber("Bench/Estimated Ratio",
                estimate.value_or(std::numeric_limits<double>::quiet_NaN()));
  sd::PutNumber("Bench/Load Cell/Raw Reading", m_loadCell.GetReading());
  sd::PutNumber("Bench/Load Cell/Force (lbf)", m_loadCell.GetForce().value());
  sd::PutNumber("Bench/Load Cell/Scale (lbf per count)",
                m_loadCell.GetScale().value());
  sd::PutBoolean("Bench/Load Cell/Connected", m_loadCell.IsConnected());
  PublishMotors(readings, m_dynamometer.GetCommands());
  sd::PutString("Bench/Mechanism Running",
                std::string{MechanismName(m_mechanism)});
  sd::PutString("Bench/Trip", std::string{GetTrip().value_or("")});
  if (m_calibrator && !IsDisabled()) {
    CancelCalibration("the robot was enabled");
  }
  if (m_sim) {
    sd::PutNumber("Bench/Sim/Engaged Ratio",
                  m_sim->GetEngagedRatio().value_or(
                      std::numeric_limits<double>::quiet_NaN()));
  }
}

void Robot::DisabledInit() {
  StopBench();
  m_homeServo.reset();
  if (m_sweep && !m_sweep->IsDone()) {
    FinishSweep("disabled before the sweep finished");
  }
  if (m_traction && !m_traction->IsDone()) {
    FinishTraction("disabled before the sweep finished");
  }
  if (m_shiftTest && !m_shiftTestReported) {
    FinishShiftTest("disabled before the test finished");
  }
}

void Robot::DisabledPeriodic() {
  Sense();
  StopBench();
  UpdateCalibration();
  if (m_calibrator) {
    // The routine owns the tare and scale while it runs.
    sd::PutBoolean(kTare, false);
    sd::PutBoolean(kCalibrate, false);
    return;
  }
  // The arm must be unloaded to tare, so only while disabled.
  if (sd::GetBoolean(kTare, false)) {
    sd::PutBoolean(kTare, false);
    if (m_loadCell.Tare()) {
      std::printf("Load cell tared at %.1f\n", m_loadCell.GetTare());
    } else {
      std::printf("Load cell not tared: disconnected\n");
    }
  }
  if (sd::GetBoolean(kCalibrate, false)) {
    sd::PutBoolean(kCalibrate, false);
    if (m_loadCell.Calibrate(
            units::force::pound_t{sd::GetNumber(kKnownForce, 0.0)})) {
      std::printf(
          "Load cell scale: %.6g lbf per count (tare %.1f, reading %.1f at "
          "%.3f lbf)\n",
          m_loadCell.GetScale().value(), m_loadCell.GetTare(),
          m_loadCell.GetReading(), sd::GetNumber(kKnownForce, 0.0));
    } else {
      std::printf("Load cell not calibrated: disconnected or unloaded\n");
    }
  }
}

void Robot::AutonomousInit() {
  m_safety.Reset();
  m_pointMeter.Reset();
  AutoRoutine routine = m_autoChooser.GetSelected();
  m_sweep.reset();
  m_traction.reset();
  m_shiftTest.reset();
  if (routine == AutoRoutine::kNone) {
    std::printf("Autonomous: no routine picked on Bench/Auto Routine\n");
    return;
  }
  if (routine == AutoRoutine::kTractionLimit) {
    StartTraction();
    return;
  }
  if (routine == AutoRoutine::kShiftTest) {
    StartShiftTest();
    return;
  }
  if (m_mechanism != Mechanism::kFixed) {
    SetMechanism(Mechanism::kFixed);
  }
  if (auto position = AutoRoutineServoPosition(routine)) {
    m_homeServo.emplace(bench::Servo());
    m_homeServo->SetPosition(*position);
    auto pulse = bench::kServoStartPulse +
                 (bench::kServoEndPulse - bench::kServoStartPulse) * *position;
    std::printf("Autonomous: %s: servo on PWM %d to position %.2f (%.0f us)\n",
                std::string{AutoRoutineName(routine)}.c_str(),
                bench::kServoChannel, *position, pulse.value());
    return;
  }
  std::printf("Autonomous: %s at ratio %.3f\n",
              std::string{AutoRoutineName(routine)}.c_str(),
              bench::kFixedRatio);
  if (routine == AutoRoutine::kSingleRatioSweep) {
    PrintSweepRanges(bench::SweepRatios(Mechanism::kFixed));
  }
  StartSweep(AutoRoutineFileName(routine), AutoRoutinePoints(routine));
}

void Robot::AutonomousPeriodic() {
  // Before the servo routines: the shift test holds the servo too.
  if (m_shiftTest) {
    RunShiftTest();
    return;
  }
  if (m_homeServo) {
    // Hold the servo; the motors stay stopped.
    Sense();
    StopBench();
    return;
  }
  if (m_traction) {
    RunTraction();
  } else {
    RunSweep();
  }
}

void Robot::StartShiftTest() {
  // The test drives the servo itself, so no transmission may hold its PWM
  // channel: the fixed-ratio mechanism has none.
  SetMechanism(Mechanism::kFixed);
  const auto& gears = bench::TwoSpeedConfig().gearRatios;
  const auto& positions = bench::TwoSpeedServoConfig().gearPositions;
  size_t low = std::max_element(gears.begin(), gears.end()) - gears.begin();
  size_t high = std::min_element(gears.begin(), gears.end()) - gears.begin();
  units::volt_t voltage = units::math::min(
      units::math::abs(units::volt_t{sd::GetNumber(kShiftVoltage, 0.0)}),
      bench::kMaxInputVoltage);
  units::second_t hold{sd::GetNumber(kShiftHoldTime, 0.0)};
  if (hold < bench::kShiftTestMinHoldTime) {
    std::printf("Shift test: hold time %.2f s is too short, using %.2f s\n",
                hold.value(), bench::kShiftTestMinHoldTime.value());
    hold = bench::kShiftTestMinHoldTime;
  }
  units::second_t cut{sd::GetNumber(kShiftTorqueCut, 0.0)};
  if (cut <= 0_s) {
    cut = bench::kShiftTestTorqueCutTime;
  }
  std::printf(
      "Autonomous: %s: input alone at %.2f V, %.2f s in each gear, %.2f s "
      "torque cut; servo home %.3f (low, %.2f) -> %.3f (high, %.2f) -> "
      "%.3f\n",
      std::string{AutoRoutineName(AutoRoutine::kShiftTest)}.c_str(),
      voltage.value(), hold.value(), cut.value(), positions[low], gears[low],
      positions[high], gears[high], positions[low]);
  m_homeServo.emplace(bench::Servo());
  m_shiftTest.emplace(ShiftTestConfig{positions[low], positions[high], voltage,
                                      hold, cut, bench::kShiftTestHomeTime});
  m_shiftTestReported = false;
}

void Robot::RunShiftTest() {
  // Only the input motor and the servo: the load motor and load cell aren't
  // on the bench for this test, so neither is read or commanded.
  m_dynamometer.Refresh();
  const auto& readings = m_dynamometer.GetReadings();
  if (m_shiftTest->IsDone()) {
    m_dynamometer.CoastInput();
    return;
  }
  auto command = m_shiftTest->Update(GetPeriod(), readings.inputSpeed,
                                     readings.inputStatorCurrent);
  // Overspeed, stall and temperature on the input; no load cell check.
  units::revolutions_per_minute_t expected =
      command.inputVoltage
          ? InputSpeedAt(units::math::abs(*command.inputVoltage), 0_ftlb,
                         Limits())
          : 0_rpm;
  auto trip = m_safety.Check({readings.inputSpeed, 0_rpm, expected,
                              /*loadCellConnected=*/true,
                              gaitlib::ShiftState::kEngaged, GetPeriod(),
                              readings.inputTemperature, 70_degF});
  sd::PutString(kShiftStep,
                std::string{ShiftTestStepName(m_shiftTest->GetStep())});
  if (trip) {
    m_dynamometer.CoastInput();
    FinishShiftTest(fmt::format("safety trip: {}", *trip));
    return;
  }
  m_homeServo->SetPosition(command.servoPosition);
  if (command.inputVoltage) {
    m_dynamometer.SetInputVoltage(*command.inputVoltage);
  } else {
    m_dynamometer.CoastInput();
  }
  sd::PutNumber("Bench/Setpoint/Input Voltage (V)",
                command.inputVoltage ? command.inputVoltage->value() : 0.0);
  if (m_shiftTest->IsDone()) {
    FinishShiftTest("");
  }
}

void Robot::FinishShiftTest(std::string_view why) {
  if (m_shiftTestReported) {
    return;
  }
  m_shiftTestReported = true;
  std::string summary = m_shiftTest->FormatSummary();
  if (!why.empty()) {
    summary += fmt::format("  stopped early: {}\n", why);
  }
  std::printf("%s", summary.c_str());
  sd::PutString(kShiftStep, why.empty() ? "Done" : "Stopped");
}

void Robot::TeleopInit() {
  ApplyMechanismChoice();
  m_safety.Reset();
  m_manualLoad = 0_ftlb;
  m_liveMeter.Reset();
}

void Robot::TeleopPeriodic() {
  Sense();
  units::torque::foot_pound_t target{
      units::math::abs(units::torque::foot_pound_t{sd::GetNumber(kManualLoad, 0.0)})};
  units::torque::foot_pound_t step = bench::kLoadRampRate * GetPeriod();
  m_manualLoad = units::math::min(
      units::math::max(target, m_manualLoad - step), m_manualLoad + step);

  // A servo angle (0 at kServoStartPulse up to kServoTravel) takes over from
  // the ratio on the CVT: it asks for the ratio the calibration puts there,
  // which puts the servo at exactly that angle, through the transmission and
  // its interlocks.
  double ratio = sd::GetNumber(kManualRatio, 0.0);
  units::degree_t angle{sd::GetNumber(kManualServo, -1.0)};
  if (angle >= 0_deg && m_mechanism == Mechanism::kCVT) {
    ratio = bench::CVTRatioAtServoPosition(angle / bench::kServoTravel);
  }
  Run({ratio,
       units::revolutions_per_minute_t{sd::GetNumber(kManualSpeed, 0.0)},
       m_manualLoad});

  m_liveMeter.Add(Sample());
  if (m_liveMeter.GetElapsed() >= bench::kLiveWindow) {
    m_live = m_liveMeter.GetResult(m_transmission->GetRatioSetpoint());
    m_liveMeter.Reset();
    PublishResult("Bench/Live/", m_live);
  }
}

void Robot::TestInit() {
  ApplyMechanismChoice();
  m_safety.Reset();
  m_pointMeter.Reset();
  auto ratios = bench::SweepRatios(m_mechanism);
  PrintSweepRanges(ratios);
  StartSweep(MechanismName(m_mechanism), EfficiencySweepPoints(ratios));
}

void Robot::TestPeriodic() { RunSweep(); }

void Robot::StartSweep(std::string_view name,
                       std::vector<OperatingPoint> grid) {
  std::vector<OperatingPoint> points;
  for (const auto& point : grid) {
    if (auto why = WhyUnreachable(point, Limits())) {
      std::string input =
          point.inputVoltage
              ? fmt::format("{:.2f} V", point.inputVoltage->value())
              : fmt::format("{:.0f} rpm", point.inputSpeed.value());
      std::printf("Skipping ratio %.3f, %s, %.2f ft-lb: %.*s\n", point.ratio,
                  input.c_str(), point.loadTorque.value(),
                  static_cast<int>(why->size()), why->data());
    } else {
      points.push_back(point);
    }
  }
  m_sweep.emplace(std::move(points), Timing());
  m_report.emplace(name,
                   std::filesystem::path{frc::filesystem::GetOperatingDirectory()} /
                       "bench");
  std::printf("Sweeping %zu points; results in %s\n",
              m_sweep->GetPointCount(), m_report->GetPath().c_str());
}

void Robot::RunSweep() {
  Sense();
  if (!m_sweep || m_sweep->IsDone()) {
    StopBench();
    return;
  }
  m_sweep->Update({m_transmission->GetShiftState(),
                   m_dynamometer.GetReadings().inputSpeed, GetPeriod()});
  Run(m_sweep->GetSetpoint());
  if (auto trip = GetTrip()) {
    FinishSweep(*trip);
    return;
  }

  if (m_sweep->IsMeasuring()) {
    m_pointMeter.Add(Sample());
  }
  if (auto finished = m_sweep->TakeFinished()) {
    // The finished point's ratio: Run() has already asked for the next one.
    auto result = m_pointMeter.GetResult(finished->point.ratio);
    m_report->Add(*finished, result);
    if (finished->measured) {
      PublishResult("Bench/Sweep/Last ", result);
    }
    m_pointMeter.Reset();
  }
  sd::PutNumber("Bench/Sweep/Point", static_cast<double>(m_sweep->GetPointIndex()));
  sd::PutString("Bench/Sweep/Phase", std::string{m_sweep->GetPhaseName()});
  if (m_sweep->IsDone()) {
    FinishSweep("done");
  }
}

void Robot::FinishSweep(std::string_view why) {
  StopBench();
  std::printf("Sweep stopped: %.*s\n%s", static_cast<int>(why.size()),
              why.data(), m_report->FormatTable().c_str());
  m_sweep.reset();
}

void Robot::StartTraction() {
  ApplyMechanismChoice();
  std::vector<double> ratios = bench::SweepRatios(m_mechanism);
  auto points = TractionGrid(ratios, bench::TractionSpeeds(), Limits());
  std::printf("Autonomous: traction limit on %s, %zu points\n",
              std::string{MechanismName(m_mechanism)}.c_str(), points.size());
  m_traction.emplace(std::move(points), Traction());
  m_tractionReport.emplace(
      MechanismName(m_mechanism),
      std::filesystem::path{frc::filesystem::GetOperatingDirectory()} / "bench");
  m_slipMeter.Reset();
  std::printf("Results in %s\n", m_tractionReport->GetPath().c_str());
}

void Robot::RunTraction() {
  Sense();
  if (m_traction->IsDone()) {
    StopBench();
    return;
  }
  const auto& readings = m_dynamometer.GetReadings();
  bool wasSlipping = m_traction->IsSlipping();
  m_traction->Update({m_transmission->GetShiftState(), readings.inputSpeed,
                      readings.outputSpeed, GetPeriod()});
  Run(m_traction->GetSetpoint());
  if (auto trip = GetTrip()) {
    FinishTraction(*trip);
    return;
  }

  // Measure the transmission while it gives way: from when slip first passes
  // the threshold to when the point ends.
  if (m_traction->IsSlipping()) {
    if (!wasSlipping) {
      m_slipMeter.Reset();
    }
    m_slipMeter.Add(Sample());
  }
  if (auto finished = m_traction->TakeFinished()) {
    std::optional<EfficiencyResult> slipping;
    if (finished->outcome == TractionOutcome::kSlipped) {
      slipping = m_slipMeter.GetResult(finished->referenceRatio);
    }
    m_tractionReport->Add(*finished, slipping);
    sd::PutString("Bench/Traction/Last Outcome",
                  std::string{TractionOutcomeName(finished->outcome)});
    sd::PutNumber("Bench/Traction/Last Slip Load (ft-lb)",
                  finished->slipLoad
                      ? finished->slipLoad->value()
                      : std::numeric_limits<double>::quiet_NaN());
    sd::PutNumber("Bench/Traction/Last Peak Load (ft-lb)",
                  finished->peakLoad.value());
    m_slipMeter.Reset();
  }
  auto slip = m_traction->GetSlip();
  sd::PutNumber("Bench/Traction/Slip (%)",
                slip ? *slip * 100.0 : std::numeric_limits<double>::quiet_NaN());
  sd::PutNumber("Bench/Traction/Point",
                static_cast<double>(m_traction->GetPointIndex()));
  sd::PutString("Bench/Traction/Phase", std::string{m_traction->GetPhaseName()});
  if (m_traction->IsDone()) {
    FinishTraction("done");
  }
}

void Robot::FinishTraction(std::string_view why) {
  StopBench();
  std::printf("Traction limit stopped: %.*s\n%s", static_cast<int>(why.size()),
              why.data(), m_tractionReport->FormatTable().c_str());
  m_traction.reset();
}

void Robot::UpdateCalibration() {
  if (sd::GetBoolean(kCalStart, false)) {
    sd::PutBoolean(kCalStart, false);
    auto weights = ParseCalibrationWeights(sd::GetString(
        kCalWeights, std::string{bench::kCalibrationWeights}));
    if (!weights) {
      sd::PutString(kCalStatus,
                    "Not started: Weights must be non-zero numbers in lbf, "
                    "like \"2.212, 4.424\"");
    } else {
      m_calibrator.emplace(std::move(*weights), CalibratorSettings());
      std::printf("Load cell calibration started\n");
    }
  }
  if (sd::GetBoolean(kCalCancel, false)) {
    sd::PutBoolean(kCalCancel, false);
    if (m_calibrator) {
      CancelCalibration("cancelled from the dashboard");
    }
  }
  if (!m_calibrator) {
    return;
  }
  m_calibrator->Update(m_loadCell.GetReading(), m_loadCell.IsConnected(),
                       GetPeriod());
  sd::PutString(kCalStatus, m_calibrator->GetStatus());
  if (m_calibrator->IsDone()) {
    FinishCalibration();
  }
}

void Robot::FinishCalibration() {
  const auto& measurements = m_calibrator->GetMeasurements();
  LoadCellCalibrationReport report{measurements};
  auto path = std::filesystem::path{frc::filesystem::GetOperatingDirectory()} /
              "bench" /
              fmt::format("load-cell-calibration-{}.csv", FileTimestamp());
  bool written = report.Write(path);

  auto code = report.FormatCode();
  std::string oneLine;
  std::vector<std::string> points;
  for (size_t i = 0; i < code.size(); ++i) {
    oneLine += (i == 0 ? "" : " ") + code[i];
    const auto& measurement = measurements[i];
    points.push_back(fmt::format("{:g} lbf: {:.1f} counts (std dev {:.1f})",
                                 measurement.point.force.value(),
                                 measurement.point.reading,
                                 measurement.readingStdDev));
  }
  sd::PutStringArray(kCalCode, code);
  sd::PutString(kCalCodeLine, oneLine);
  sd::PutStringArray(kCalPoints, points);
  sd::PutNumber(kCalScale, report.GetScale().value());
  sd::PutString(kCalFile, written ? path.string() : "not written");

  // Use it now, zeroed at the empty arm, so Force can be checked against the
  // weight still hanging. A restart goes back to kLoadCellCalibration.
  m_loadCell.SetCalibration(measurements.front().point.reading,
                            report.GetScale());
  sd::PutString(kCalStatus,
                fmt::format("Done: {:.6g} lbf per count, in use until restart. "
                            "Copy Code into kLoadCellCalibration.",
                            report.GetScale().value()));

  std::printf("Load cell calibration: %.6g lbf per count\n",
              report.GetScale().value());
  for (const auto& line : points) {
    std::printf("  %s\n", line.c_str());
  }
  std::printf("For kLoadCellCalibration in BenchConstants.h:\n");
  for (const auto& line : code) {
    std::printf("    %s\n", line.c_str());
  }
  std::printf(written ? "Saved to %s\n" : "Could not write %s\n",
              path.c_str());
  m_calibrator.reset();
}

void Robot::CancelCalibration(std::string_view why) {
  m_calibrator.reset();
  sd::PutString(kCalStatus, fmt::format("Cancelled: {}", why));
  std::printf("Load cell calibration cancelled: %.*s\n",
              static_cast<int>(why.size()), why.data());
}

#ifndef RUNNING_FRC_TESTS
int main() { return frc::StartRobot<Robot>(); }
#endif
