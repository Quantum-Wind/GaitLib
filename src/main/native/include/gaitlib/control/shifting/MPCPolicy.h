// Copyright (c) 2026 Quantum Wind
// SPDX-License-Identifier: BSD-3-Clause

#pragma once

#include <optional>
#include <vector>

#include <units/time.h>

#include "gaitlib/control/shifting/DriveModel.h"
#include "gaitlib/control/shifting/ShiftPolicy.h"

namespace gaitlib {

/** Model, limits, and method settings for MPCPolicy. */
struct MPCPolicyConfig {
  /** Plans with `model` over the ratio range [`minRatio`, `maxRatio`]. */
  MPCPolicyConfig(const DriveModel& model, double minRatio, double maxRatio)
      : model{model}, minRatio{minRatio}, maxRatio{maxRatio} {}

  /** The module being driven. */
  DriveModel model;

  /** Speed end of the ratio range. */
  double minRatio;

  /** Torque end of the ratio range. */
  double maxRatio;

  /**
   * Fastest the commanded ratio may change, per second.
   */
  double maxRatioRate = 4.0;

  /**
   * First-order time constant of the ratio actuator: the ratio the drive
   * actually runs through approaches the command with this lag. A CVT can't
   * jump, and planning around that is what this policy adds over
   * PowerBandPolicy. Zero means the ratio follows the command immediately.
   */
  units::second_t actuatorTimeConstant = 0.15_s;

  /** Steps in the prediction horizon, each one loop period long. */
  int horizon = 10;

  /**
   * Cost per (ratio change)^2, each step, on top of ShiftContext::objective.
   * Smooths the plan; it doesn't change what the ratio is for.
   */
  double ratioRateWeight = 1.08;

  /**
   * Give up on a solve after this long (and hold the current ratio). Keep it
   * inside the loop period; see the drive-cycle tool for measured solve times.
   */
  units::second_t solveTimeout = 15_ms;
};

/**
 * Model predictive ratio selection.
 *
 * Every loop, solves a small nonlinear program (with WPILib's Sleipnir) over
 * a horizon of `horizon` loops. The decision variables are the commanded
 * ratio and the motor voltage at each step. The model is the ratio actuator
 * (a first-order lag from command to actual ratio) and the DC motor turning
 * the wheel through fixedReduction * actual ratio, with the robot's mass per
 * module and rolling resistance. The constraints are the ratio range and
 * command rate limit, battery voltage, and the current limit. The cost is
 * ShiftContext::objective (wheel-speed tracking and electrical energy) summed
 * over the horizon, plus ratioRateWeight on ratio movement. The first planned
 * command is returned.
 *
 * Because it models the actuator lag and sees the current limit, it leads the
 * actuator (commanding past the ratio it wants so the actual ratio gets there
 * in time; the lag compensation problem of Kim & Kim, 2000) and doesn't plan
 * ratios the motor can't drive. For a discrete shifter, the result is the
 * continuous ideal and DiscreteTransmission picks the nearest gear. In the
 * spirit of the model-based approaches in the proposal's review (Lee et al.,
 * 2018; Li & Qin, 2022), it trades speed against energy as the objective's
 * weights say.
 *
 * If a solve fails or times out, the current ratio is held.
 */
class MPCPolicy : public ShiftPolicy {
 public:
  /** @throws std::invalid_argument if horizon < 1. */
  explicit MPCPolicy(const MPCPolicyConfig& config);

  double Calculate(const ShiftContext& context) override;

  /** Whether the last solve succeeded. */
  bool GetLastSolveSucceeded() const { return m_lastSucceeded; }

  /** Wall-clock time the last solve took. */
  units::second_t GetLastSolveTime() const { return m_lastSolveTime; }

  /** Commanded-ratio plan from the last successful solve, one per step. */
  const std::vector<double>& GetPlan() const { return m_plan; }

 private:
  MPCPolicyConfig m_config;
  std::vector<double> m_plan;
  std::optional<double> m_lastCommand;
  bool m_lastSucceeded = false;
  units::second_t m_lastSolveTime = 0_s;
};

}  // namespace gaitlib
