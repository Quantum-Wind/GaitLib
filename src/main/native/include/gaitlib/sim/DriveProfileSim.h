// Copyright (c) 2026 Quantum Wind
// SPDX-License-Identifier: BSD-3-Clause

#pragma once

#include <vector>

#include <units/current.h>
#include <units/energy.h>
#include <units/length.h>
#include <units/time.h>
#include <units/velocity.h>

#include "gaitlib/drive/GaitModule.h"
#include "gaitlib/sim/DriveCycleSim.h"

namespace gaitlib::sim {

/** Holds one commanded wheel speed for a while. */
struct DriveProfileSegment {
  /** How long the command is held. */
  units::second_t duration;
  /** Commanded wheel speed. Negative drives in reverse. */
  units::feet_per_second_t speed;
};

/** Options for RunDriveProfile(). */
struct DriveProfileConfig {
  /** Modules on the robot; energy is scaled up from the one simulated. */
  int moduleCount = 4;

  /** Keep one DriveCycleSample per loop in DriveProfileResult::trace. */
  bool recordTrace = false;
};

/** Outcome of RunDriveProfile(). */
struct DriveProfileResult {
  /** Length of the profile, rounded to whole loops. */
  units::second_t time = 0_s;
  /** Net distance at the end (reverse travel counts against it). */
  units::foot_t distance = 0_ft;
  /** Whole-robot drive energy. */
  units::energy::foot_pound_t energy = 0_ftlbf;
  /** Per-motor peak stator current. */
  units::ampere_t peakCurrent = 0_A;
  /** Root-mean-square difference between wheel speed and the command. */
  units::feet_per_second_t rmsSpeedError = 0_fps;
  /**
   * Total change in the transmission ratio over the profile, summed loop to
   * loop. Zero for a fixed ratio; higher means the ratio moved more.
   */
  double ratioTravel = 0.0;
  /** Per-loop samples, if DriveProfileConfig::recordTrace. */
  std::vector<DriveCycleSample> trace;
};

/**
 * Drives a simulated module (built with ModuleIOSim whose wheelInertia models
 * the robot, see RobotInertiaPerWheel()) through `profile`, one segment after
 * another, and reports energy, peak current, how closely the wheel followed
 * the command, and how much the ratio moved.
 *
 * Where RunDriveCycle() measures a sprint, this measures driving: braking,
 * reversing, and part-throttle running, where shift policies differ most. The
 * wheel heading stays at 0 degrees, so this models straight-line driving
 * only. The module should be fresh (at rest, zero distance, zero energy).
 */
DriveProfileResult RunDriveProfile(
    GaitModule& module, const std::vector<DriveProfileSegment>& profile,
    const DriveProfileConfig& config = {});

/**
 * A match-like profile scaled to `maxSpeed`, repeated `cycles` times: sprint
 * out at full speed, cruise at 60%, stop, sprint back, creep at 15% (lining
 * up to score), and stop. Each cycle lasts 6 s.
 */
std::vector<DriveProfileSegment> MatchCycleProfile(
    units::feet_per_second_t maxSpeed, int cycles);

}  // namespace gaitlib::sim
