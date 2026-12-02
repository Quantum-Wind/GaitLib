// Copyright (c) 2026 Quantum Wind
// SPDX-License-Identifier: BSD-3-Clause

#pragma once

#include <optional>
#include <string_view>
#include <vector>

#include <gaitlib/transmission/RatioEstimateFilter.h>
#include <gaitlib/transmission/Transmission.h>
#include <units/angular_velocity.h>
#include <units/time.h>
#include <units/torque.h>

#include "BenchConstants.h"
#include "SweepSequencer.h"

/** One point of a traction-limit sweep: a ratio and an input speed. */
struct TractionPoint {
  /** Ratio requested from the transmission. */
  double ratio = 1.0;
  /** Transmission input speed. */
  units::revolutions_per_minute_t inputSpeed = 0_rpm;
  /** Most load the ramp goes to before giving up on finding the slip. */
  units::torque::foot_pound_t maxLoad = 0_ftlb;
};

/**
 * Every combination of `ratios` and `inputSpeeds`, each with the most load the
 * bench can put on it within `limits`: the load motor's limit, or the load
 * the input motor can still drive at that ratio at the planned efficiency.
 * Points the bench can't spin up to (WhyUnreachable() at no load) are left
 * out.
 */
std::vector<TractionPoint> TractionGrid(
    const std::vector<double>& ratios,
    const std::vector<units::revolutions_per_minute_t>& inputSpeeds,
    const BenchLimits& limits);

/** How the traction-limit sweep finds the slip. */
struct TractionSettings {
  /** Settle and measure times, phase timeout and speed tolerance. */
  SweepTiming timing;
  /** Slip (see Slip()) that counts as the transmission giving way. */
  double slipThreshold;
  /** Slip has to stay past the threshold this long. */
  units::second_t slipHoldTime;
  /** How fast the load ramps while looking for the slip. */
  foot_pounds_per_second_t rampRate;
  /** Time constant of the filter on the measured ratio. */
  units::second_t ratioFilterTimeConstant;
  /**
   * Below this output speed the ratio isn't measured; an output this slow
   * while the input turns counts as slipping completely.
   */
  units::revolutions_per_minute_t minOutputSpeed;
};

/** What the traction sequencer looks at each loop. */
struct TractionStatus {
  gaitlib::ShiftState shiftState = gaitlib::ShiftState::kEngaged;
  units::revolutions_per_minute_t inputSpeed = 0_rpm;
  units::revolutions_per_minute_t outputSpeed = 0_rpm;
  units::second_t dt = 20_ms;
};

/** How a traction point ended. */
enum class TractionOutcome {
  /** Slip passed the threshold: the load where it did is the limit. */
  kSlipped,
  /** The ramp reached the point's maxLoad without slipping. */
  kHeld,
  /** The input couldn't hold its speed under the load. */
  kInputSlowed,
  /** A phase timed out, or the output never turned to give a reference. */
  kSkipped,
};

/** Name of a TractionOutcome, for the report. */
std::string_view TractionOutcomeName(TractionOutcome outcome);

/** A finished traction point. */
struct TractionResult {
  /** Its index in the sweep. */
  size_t index;
  TractionPoint point;
  TractionOutcome outcome;
  /** Phase that timed out, for kSkipped; empty otherwise. */
  std::string_view failedPhase;
  /** Measured no-load ratio the slip is measured against. */
  std::optional<double> referenceRatio;
  /** Load when slip first passed the threshold (kSlipped only). */
  std::optional<units::torque::foot_pound_t> slipLoad;
  /** Highest load the ramp reached. */
  units::torque::foot_pound_t peakLoad = 0_ftlb;
};

/**
 * Finds how much load a transmission carries before it slips, at each ratio
 * and input speed.
 *
 * At each point it shifts and spins up unloaded, settles for settleTime,
 * measures the no-load ratio over measureTime (the reference), then ramps the
 * load at rampRate while watching the filtered measured ratio. Slip is
 * 1 - reference / measured ratio, so an output that falls behind the input
 * shows up as positive slip. The point ends when slip stays past
 * slipThreshold for slipHoldTime, the load reaches the point's maxLoad, the
 * input falls more than speedTolerance below its setpoint for slipHoldTime,
 * or a phase times out. The load then ramps back to zero before the next
 * point shifts.
 */
class TractionSequencer {
 public:
  TractionSequencer(std::vector<TractionPoint> points,
                    const TractionSettings& settings);

  /** Advances one loop. */
  void Update(const TractionStatus& status);

  /** What the bench should do now. */
  const SweepSetpoint& GetSetpoint() const { return m_setpoint; }

  /**
   * True while slip is past the threshold and its hold time is running: the
   * window to measure the transmission as it gives way.
   */
  bool IsSlipping() const { return m_phase == Phase::kRamp && m_slipTime > 0_s; }

  /** Slip against the reference this loop, while ramping. */
  std::optional<double> GetSlip() const { return m_slip; }

  /** The point finished by the last Update(), once. */
  std::optional<TractionResult> TakeFinished();

  /** True once every point is finished; the setpoint is then all zero. */
  bool IsDone() const { return m_phase == Phase::kDone; }

  /** Index of the current point. */
  size_t GetPointIndex() const { return m_index; }

  /** Number of points. */
  size_t GetPointCount() const { return m_points.size(); }

  /** Name of the current phase, for telemetry. */
  std::string_view GetPhaseName() const;

 private:
  enum class Phase { kShift, kSettle, kReference, kRamp, kDone };

  void Enter(Phase phase);
  void Finish(TractionOutcome outcome);
  void RampLoad(units::torque::foot_pound_t target, units::second_t dt);
  /** Advances kRamp. */
  void UpdateRamp(const TractionStatus& status);

  std::vector<TractionPoint> m_points;
  TractionSettings m_settings;
  size_t m_index = 0;
  Phase m_phase = Phase::kShift;
  units::second_t m_phaseTime = 0_s;
  SweepSetpoint m_setpoint;
  std::optional<TractionResult> m_finished;

  // The current point.
  units::revolutions_per_minute_t m_inputSum = 0_rpm;
  units::revolutions_per_minute_t m_outputSum = 0_rpm;
  std::optional<double> m_reference;
  gaitlib::RatioEstimateFilter m_ratioFilter;
  std::optional<double> m_slip;
  units::second_t m_slipTime = 0_s;
  units::second_t m_slowTime = 0_s;
  units::second_t m_atMaxTime = 0_s;
  std::optional<units::torque::foot_pound_t> m_slipLoad;
};
