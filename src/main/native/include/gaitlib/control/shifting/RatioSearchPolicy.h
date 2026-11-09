// Copyright (c) 2026 Quantum Wind
// SPDX-License-Identifier: BSD-3-Clause

#pragma once

#include <utility>
#include <vector>

#include <units/current.h>
#include <units/power.h>
#include <units/time.h>
#include <units/velocity.h>
#include <units/voltage.h>

#include "gaitlib/control/shifting/DriveModel.h"
#include "gaitlib/control/shifting/ShiftPolicy.h"

namespace gaitlib {

/** Plant model and candidates for RatioSearchPolicy. */
struct RatioSearchPolicyConfig {
  /** Searches `candidateRatios` using `model`. */
  RatioSearchPolicyConfig(const DriveModel& model,
                          std::vector<double> candidateRatios)
      : model{model}, candidateRatios{std::move(candidateRatios)} {}

  /** The module being driven. */
  DriveModel model;

  /**
   * Ratios to evaluate. Use the gear list for a discrete shifter, or
   * RatioSweep() over a CVT's range.
   */
  std::vector<double> candidateRatios;

  /**
   * Fraction of battery voltage kept in reserve, so the chosen ratio still
   * leaves room to accelerate.
   */
  double voltageHeadroom = 0.2;

  /**
   * Loops each candidate is scored over, held at that ratio. Costs are summed
   * over the horizon as in MPCPolicy, so a ShiftObjective trades speed
   * for energy about the same way in both.
   */
  int horizon = 10;

  /** `count` ratios evenly spaced from `min` to `max` (inclusive). */
  static std::vector<double> RatioSweep(double min, double max, int count);
};

/** What one loop at a candidate ratio would do, per RatioSearchPolicy. */
struct RatioPrediction {
  /** Wheel speed at the end of the loop. */
  units::feet_per_second_t nextSpeed = 0_fps;
  /** Motor voltage applied. */
  units::volt_t voltage = 0_V;
  /** Motor current drawn. */
  units::ampere_t current = 0_A;
  /** Electrical power (negative when regenerating). */
  units::horsepower_t power = 0_hp;
};

/**
 * Model-based ratio selection by search (after Lee et al., 2018).
 *
 * For each candidate ratio, predicts `horizon` loops held at that ratio: each
 * loop the motor tries to reach the commanded speed, limited by the battery
 * voltage (minus headroom) and the current limit. It returns the candidate
 * with the lowest ShiftObjective cost over the horizon, breaking ties by
 * energy. Unlike MPCPolicy it doesn't plan ratio changes or model the
 * actuator, which makes it cheap enough for any loop and any mechanism.
 *
 * With ShiftObjective::Speed() this picks the ratio that accelerates hardest,
 * then the cheapest ratio that holds the speed. With an energy weight it
 * gives up some acceleration for less energy. A sagging battery shrinks what
 * each ratio can do, so the choice adapts as the battery drains.
 */
class RatioSearchPolicy : public ShiftPolicy {
 public:
  /**
   * @throws std::invalid_argument if config.candidateRatios is empty or
   *         config.horizon < 1.
   */
  explicit RatioSearchPolicy(const RatioSearchPolicyConfig& config);

  double Calculate(const ShiftContext& context) override;

  /**
   * One loop of `dt` at `ratio`, from wheel speed `speed` toward `target`,
   * with `available` volts.
   */
  RatioPrediction Predict(double ratio, units::feet_per_second_t speed,
                          units::feet_per_second_t target,
                          units::volt_t available, units::second_t dt) const;

 private:
  RatioSearchPolicyConfig m_config;
};

}  // namespace gaitlib
