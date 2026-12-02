// Copyright (c) 2026 Quantum Wind
// SPDX-License-Identifier: BSD-3-Clause

#pragma once

#include <string_view>
#include <vector>

#include "SweepSequencer.h"

/**
 * Bench tests run from autonomous, picked on the Bench/Auto Routine chooser.
 * The spin-up check and single-ratio sweep run at bench::kFixedRatio on
 * Mechanism::kFixed, so nothing shifts and the servo isn't needed. The
 * traction limit runs on the mechanism picked on Bench/Mechanism.
 */
enum class AutoRoutine {
  /** Autonomous does nothing (the default on every boot). */
  kNone,
  /** Steps the input through SpinUpSpeeds() with no load. */
  kSpinUpCheck,
  /** Every SweepInputSpeeds() x SweepLoadTorques() point at the fixed ratio. */
  kSingleRatioSweep,
  /**
   * At every SweepRatios() x TractionSpeeds() point on the chosen mechanism,
   * the load at which the transmission starts to slip (TractionSequencer).
   */
  kTractionLimit,
};

/** Name on the chooser. */
std::string_view AutoRoutineName(AutoRoutine routine);

/** Name of its results file, before the timestamp. */
std::string_view AutoRoutineFileName(AutoRoutine routine);

/**
 * The operating points it runs, before reachability. None for kNone, and none
 * for kTractionLimit, which runs TractionGrid() points instead.
 */
std::vector<OperatingPoint> AutoRoutinePoints(AutoRoutine routine);
