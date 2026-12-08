// Copyright (c) 2026 Quantum Wind
// SPDX-License-Identifier: BSD-3-Clause

#pragma once

#include <optional>
#include <string_view>
#include <vector>

#include "SweepSequencer.h"

/**
 * Bench tests run from autonomous, picked on the Bench/Auto Routine chooser.
 * The spin-up check and single-ratio sweep run at bench::kFixedRatio on
 * Mechanism::kFixed, so nothing shifts and the servo isn't needed. The
 * traction limit runs on the mechanism picked on Bench/Mechanism. The shift
 * test drives the two-speed's servo itself, open-loop.
 */
enum class AutoRoutine {
  /** Autonomous does nothing (the default on every boot). */
  kNone,
  /** Steps the input through SpinUpSpeeds() with no load. */
  kSpinUpCheck,
  /**
   * The efficiency sweep at the fixed ratio alone: kSweepRatioCount voltages
   * x kSweepRatioCount loads over that ratio's RangeAtRatio().
   */
  kSingleRatioSweep,
  /**
   * At every SweepRatios() x TractionSpeeds() point on the chosen mechanism,
   * the load at which the transmission starts to slip (TractionSequencer).
   */
  kTractionLimit,
  /**
   * The two-speed with only the input motor and the servo (no load motor or
   * load cell): the input open-loop at a dashboard voltage in low gear, one
   * upshift, high gear, one downshift, low gear, each gear held for a
   * dashboard time (ShiftTestSequencer). Each shift is a torque cut while the
   * servo moves; with no output speed there's no rev-match or gear check.
   */
  kShiftTest,
  /**
   * The servo routines move the servo to a position and hold it there, with
   * both motors stopped. They switch to Mechanism::kFixed so the routine owns
   * the servo's PWM channel instead of a transmission.
   *
   * kServoHome: bench::kServoHomePosition, the middle of the travel.
   */
  kServoHome,
  /** Position 0 (0 deg): the start of the travel, bench::kServoStartPulse. */
  kServoMin,
  /** Position 1 (kServoTravel): the end of the travel, bench::kServoEndPulse. */
  kServoMax,
};

/** Name on the chooser. */
std::string_view AutoRoutineName(AutoRoutine routine);

/** Name of its results file, before the timestamp. */
std::string_view AutoRoutineFileName(AutoRoutine routine);

/** Where a servo routine puts the servo (0..1), or nothing for the others. */
std::optional<double> AutoRoutineServoPosition(AutoRoutine routine);

/**
 * What this bench can run (bench:: limits with kSweepHeadroom applied), for
 * planning sweeps.
 */
BenchLimits SweepLimits();

/**
 * The efficiency sweep at `ratios`: open-loop voltage points, kSweepRatioCount
 * voltages x kSweepRatioCount loads at each, over the range each ratio can
 * reach within SweepLimits().
 */
std::vector<OperatingPoint> EfficiencySweepPoints(
    const std::vector<double>& ratios);

/**
 * The operating points it runs, before reachability. None for kNone, and none
 * for kTractionLimit, which runs TractionGrid() points instead.
 */
std::vector<OperatingPoint> AutoRoutinePoints(AutoRoutine routine);
