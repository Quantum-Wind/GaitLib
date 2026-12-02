// Copyright (c) 2026 Quantum Wind
// SPDX-License-Identifier: BSD-3-Clause

#pragma once

#include <optional>
#include <string_view>
#include <vector>

#include <gaitlib/transmission/Transmission.h>
#include <units/angular_velocity.h>
#include <units/time.h>
#include <units/torque.h>

#include "BenchConstants.h"

/** One operating point of the sweep. */
struct OperatingPoint {
  /** Ratio requested from the transmission. */
  double ratio = 1.0;
  /** Transmission input speed. */
  units::revolutions_per_minute_t inputSpeed = 0_rpm;
  /** Load torque on the transmission output. */
  units::torque::foot_pound_t loadTorque = 0_ftlb;
};

/** Every combination of the given ratios, speeds, and torques, ratio-major. */
std::vector<OperatingPoint> SweepGrid(
    const std::vector<double>& ratios,
    const std::vector<units::revolutions_per_minute_t>& inputSpeeds,
    const std::vector<units::torque::foot_pound_t>& loadTorques);

/** What the bench can physically run, for planning a sweep. */
struct BenchLimits {
  /** Fastest either transmission shaft may turn. */
  units::revolutions_per_minute_t maxShaftSpeed;
  /** Most torque the input motor puts into the transmission input shaft. */
  units::torque::foot_pound_t maxInputTorque;
  /** Most load torque on the transmission output. */
  units::torque::foot_pound_t maxLoadTorque;
  /**
   * Efficiency assumed when working out the input torque a load needs. Lower
   * is more conservative.
   */
  double plannedEfficiency;
};

/**
 * Why the bench can't run `point` within `limits`, or nothing if it can. The
 * output turns at inputSpeed / ratio and the input needs
 * loadTorque / (ratio * plannedEfficiency). A point outside the limits would
 * trip the bench's safety and end the whole sweep.
 */
std::optional<std::string_view> WhyUnreachable(const OperatingPoint& point,
                                               const BenchLimits& limits);

/** Timing of each point. */
struct SweepTiming {
  /** Time at the point, with the load applied, before measuring. */
  units::second_t settleTime;
  /** Measurement window. */
  units::second_t measureTime;
  /** Longest the shift, spin-up, or load ramp may take. */
  units::second_t phaseTimeout;
  /** Input speed within this of its setpoint counts as up to speed. */
  units::revolutions_per_minute_t speedTolerance;
  /** How fast the load torque ramps. */
  foot_pounds_per_second_t loadRampRate;
};

/** What the sweep needs from the bench each loop. */
struct SweepStatus {
  /** The transmission's state. */
  gaitlib::ShiftState shiftState = gaitlib::ShiftState::kEngaged;
  /** Measured transmission input speed. */
  units::revolutions_per_minute_t inputSpeed = 0_rpm;
  /** Time since the last update. */
  units::second_t dt = 20_ms;
};

/** What the bench should do this loop. */
struct SweepSetpoint {
  double ratio = 1.0;
  units::revolutions_per_minute_t inputSpeed = 0_rpm;
  /** Load torque, already ramped. */
  units::torque::foot_pound_t loadTorque = 0_ftlb;
};

/** A point the sweep has finished with. */
struct FinishedPoint {
  /** Its index in the sweep. */
  size_t index;
  OperatingPoint point;
  /** False if a phase timed out before measuring; the point was skipped. */
  bool measured;
  /** The phase that timed out, if one did. */
  std::string_view failedPhase;
};

/**
 * Steps the bench through a list of operating points. At each one:
 *
 *   1. shift: unload, request the ratio, and spin at the point's input speed
 *      until the transmission reports engaged and the speed is reached;
 *   2. load: ramp the load torque up to the point's;
 *   3. settle: hold for settleTime;
 *   4. measure: hold for measureTime while the bench records samples
 *      (IsMeasuring()), then TakeFinished() reports the point.
 *
 * A phase that doesn't finish within phaseTimeout skips the point. Holds no
 * hardware: the robot program feeds it SweepStatus and applies its
 * SweepSetpoint.
 */
class SweepSequencer {
 public:
  SweepSequencer(std::vector<OperatingPoint> points, const SweepTiming& timing);

  /** Advances one loop. */
  void Update(const SweepStatus& status);

  /** What the bench should do now. */
  const SweepSetpoint& GetSetpoint() const { return m_setpoint; }

  /** True while the current point's measurement window is open. */
  bool IsMeasuring() const { return m_phase == Phase::kMeasure; }

  /** The point finished by the last Update(), once. */
  std::optional<FinishedPoint> TakeFinished();

  /** True once every point is finished; the setpoint is then all zero. */
  bool IsDone() const { return m_phase == Phase::kDone; }

  /** Index of the current point. */
  size_t GetPointIndex() const { return m_index; }

  /** Number of points. */
  size_t GetPointCount() const { return m_points.size(); }

  /** Name of the current phase, for telemetry. */
  std::string_view GetPhaseName() const;

 private:
  enum class Phase { kShift, kLoad, kSettle, kMeasure, kDone };

  void Enter(Phase phase);
  void Finish(bool measured);
  void RampLoad(units::torque::foot_pound_t target, units::second_t dt);

  std::vector<OperatingPoint> m_points;
  SweepTiming m_timing;
  size_t m_index = 0;
  Phase m_phase = Phase::kShift;
  units::second_t m_phaseTime = 0_s;
  SweepSetpoint m_setpoint;
  std::optional<FinishedPoint> m_finished;
};
