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
    case AutoRoutine::kNone:
      break;
  }
  return "none";
}

std::vector<OperatingPoint> AutoRoutinePoints(AutoRoutine routine) {
  auto ratios = bench::SweepRatios(Mechanism::kFixed);
  switch (routine) {
    case AutoRoutine::kSpinUpCheck:
      return SweepGrid(ratios, bench::SpinUpSpeeds(), {0_ftlb});
    case AutoRoutine::kSingleRatioSweep:
      return SweepGrid(ratios, bench::SweepInputSpeeds(),
                       bench::SweepLoadTorques());
    case AutoRoutine::kTractionLimit:
    case AutoRoutine::kNone:
      break;
  }
  return {};
}
