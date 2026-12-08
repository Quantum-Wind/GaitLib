// Copyright (c) 2026 Quantum Wind
// SPDX-License-Identifier: BSD-3-Clause

#pragma once

#include <vector>

#include <units/current.h>
#include <units/energy.h>
#include <units/length.h>
#include <units/mass.h>
#include <units/moment_of_inertia.h>
#include <units/time.h>
#include <units/velocity.h>

#include "gaitlib/drive/ImperialUnits.h"
#include "gaitlib/drive/GaitModule.h"
#include "gaitlib/drive/GaitModuleConfig.h"

namespace gaitlib::sim {

/** A straight-line sprint from rest. */
struct DriveCycleConfig {
  /** Distance to cover. The proposal's cycle-time test uses 40 ft. */
  units::foot_t distance = 40_ft;

  /** Give up after this long. */
  units::second_t timeout = 10_s;

  /** Modules on the robot; energy is scaled up from the one simulated. */
  int moduleCount = 4;

  /** Keep one DriveCycleSample per loop in DriveCycleResult::trace. */
  bool recordTrace = false;
};

/** One loop of a drive cycle or drive profile. */
struct DriveCycleSample {
  /** Time since the start. */
  units::second_t time;
  /** Distance covered. */
  units::foot_t distance;
  /** Wheel speed. */
  units::feet_per_second_t speed;
  /** Commanded wheel speed. */
  units::feet_per_second_t commandedSpeed;
  /** Transmission ratio in effect. */
  double ratio;
  /** Drive motor stator current. */
  units::ampere_t current;
  /** Whole-robot energy so far. */
  units::energy::foot_pound_t energy;
};

/** Outcome of RunDriveCycle(). */
struct DriveCycleResult {
  /** False if the timeout hit before the distance was covered. */
  bool completed = false;
  /** Time taken (the timeout if not completed). */
  units::second_t time = 0_s;
  /** Whole-robot drive energy. */
  units::energy::foot_pound_t energy = 0_ftlbf;
  /** Per-motor peak stator current. */
  units::ampere_t peakCurrent = 0_A;
  /** Fastest wheel speed reached. */
  units::feet_per_second_t peakSpeed = 0_fps;
  /** Per-loop samples, if DriveCycleConfig::recordTrace. */
  std::vector<DriveCycleSample> trace;
};

/**
 * Runs a full-throttle sprint on a simulated module (built with ModuleIOSim
 * whose wheelInertia models the robot, see RobotInertiaPerWheel()) and
 * reports time, energy, and peak current.
 *
 * Use it for the engineering analysis: compare a Gait module under a
 * ShiftPolicy against fixed ratios and the MK5n baseline (Mk5nR3Config() with
 * a FixedTransmission) over the same distance. The module should be fresh
 * (at rest, zero distance, zero energy).
 */
DriveCycleResult RunDriveCycle(GaitModule& module,
                               const DriveCycleConfig& cycle = {});

/**
 * Robot inertia reflected to one wheel: each of `modules` wheels carries
 * mass / modules at wheelRadius.
 */
pound_square_foot_t RobotInertiaPerWheel(units::pound_t mass, int modules,
                                         units::inch_t wheelRadius);

/**
 * SDS MK5n with R3 gearing, the proposal's baseline: 4" wheel, 5.27:1 drive
 * reduction (as the fixedReduction, to use with FixedTransmission{1.0}).
 *
 * The 5.27:1 figure is from community ratio tables. Check it against SDS's
 * MK5n documentation before quoting results.
 */
GaitModuleConfig Mk5nR3Config();

/**
 * SDS MK5n with R1 gearing: 4" wheel, 7.03:1 drive reduction (as the
 * fixedReduction, to use with FixedTransmission{1.0}). Top speed scales from
 * Mk5nR3Config() by the ratio, at the same motor free speed.
 *
 * The 7.03:1 figure is from community ratio tables. Check it against SDS's
 * MK5n documentation before quoting results.
 */
GaitModuleConfig Mk5nR1Config();

}  // namespace gaitlib::sim
