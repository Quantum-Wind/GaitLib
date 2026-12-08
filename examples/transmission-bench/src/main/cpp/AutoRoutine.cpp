// Copyright (c) 2026 Quantum Wind
// SPDX-License-Identifier: BSD-3-Clause

#include "AutoRoutine.h"

std::string_view AutoRoutineName(AutoRoutine routine) {
  switch (routine) {
    case AutoRoutine::kSpinUpCheck:
      return "Spin-up check";
    case AutoRoutine::kSingleRatioSweep:
      return "Single-ratio sweep";
    case AutoRoutine::kTractionLimit:
      return "Traction limit";
    case AutoRoutine::kShiftTest:
      return "Shift test (two-speed)";
    case AutoRoutine::kServoHome:
      return "Servo home";
    case AutoRoutine::kServoMin:
      return "Servo start (0 deg)";
    case AutoRoutine::kServoMax:
      return "Servo end (320 deg)";
    case AutoRoutine::kNone:
      break;
  }
  return "Do nothing";
}

std::string_view AutoRoutineFileName(AutoRoutine routine) {
  switch (routine) {
    case AutoRoutine::kSpinUpCheck:
      return "spin-up-check";
    case AutoRoutine::kSingleRatioSweep:
      return "single-ratio-sweep";
    case AutoRoutine::kTractionLimit:
      return "traction-limit";
    case AutoRoutine::kShiftTest:
      return "shift-test";
    case AutoRoutine::kServoHome:
      return "servo-home";
    case AutoRoutine::kServoMin:
      return "servo-min";
    case AutoRoutine::kServoMax:
      return "servo-max";
    case AutoRoutine::kNone:
      break;
  }
  return "none";
}

std::optional<double> AutoRoutineServoPosition(AutoRoutine routine) {
  switch (routine) {
    case AutoRoutine::kServoHome:
      return bench::kServoHomePosition;
    case AutoRoutine::kServoMin:
      return 0.0;
    case AutoRoutine::kServoMax:
      return 1.0;
    default:
      return std::nullopt;
  }
}

BenchLimits SweepLimits() {
  return {bench::kSweepHeadroom * bench::kMaxShaftSpeed,
          bench::kSweepHeadroom * bench::kMaxInputTorque,
          bench::kSweepHeadroom * bench::kMaxLoadTorque,
          bench::kPlannedEfficiency,
          bench::kMotor,
          bench::kInputCoupling,
          bench::kMaxInputVoltage,
          bench::kMinLoadedSpeed};
}

std::vector<OperatingPoint> EfficiencySweepPoints(
    const std::vector<double>& ratios) {
  return VoltageSweepGrid(ratios, bench::kSweepRatioCount, SweepLimits());
}

std::vector<OperatingPoint> AutoRoutinePoints(AutoRoutine routine) {
  auto ratios = bench::SweepRatios(Mechanism::kFixed);
  switch (routine) {
    case AutoRoutine::kSpinUpCheck:
      return SweepGrid(ratios, bench::SpinUpSpeeds(), {0_ftlb});
    case AutoRoutine::kSingleRatioSweep:
      return EfficiencySweepPoints(ratios);
    case AutoRoutine::kTractionLimit:
    case AutoRoutine::kShiftTest:
    case AutoRoutine::kServoHome:
    case AutoRoutine::kServoMin:
    case AutoRoutine::kServoMax:
    case AutoRoutine::kNone:
      break;
  }
  return {};
}
