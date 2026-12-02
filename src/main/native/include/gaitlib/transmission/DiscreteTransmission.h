// Copyright (c) 2026 Quantum Wind
// SPDX-License-Identifier: BSD-3-Clause

#pragma once

#include <memory>
#include <optional>
#include <utility>
#include <vector>

#include <units/time.h>

#include "gaitlib/transmission/DiscreteIO.h"
#include "gaitlib/transmission/RatioEstimateFilter.h"
#include "gaitlib/transmission/ShiftFeedback.h"
#include "gaitlib/transmission/ShiftInterlocks.h"
#include "gaitlib/transmission/Transmission.h"

namespace gaitlib {

/** Gears and shift timing of a discrete shifter. */
struct DiscreteTransmissionConfig {
  /** `gearRatios`, protecting a drive motor limited to `maxMotorSpeed`. */
  DiscreteTransmissionConfig(std::vector<double> gearRatios,
                             units::revolutions_per_minute_t maxMotorSpeed)
      : gearRatios{std::move(gearRatios)}, interlocks{maxMotorSpeed} {}

  /** Ratio of each gear; the index is the gear number DiscreteIO uses. */
  std::vector<double> gearRatios;

  /** Gear the mechanism is assumed to be in at startup. */
  int initialGear = 0;

  /**
   * A requested ratio must be this fraction of the gap between the current
   * gear and the next one past their midpoint before a shift starts, so a
   * ratio near the midpoint doesn't hunt between gears.
   */
  double hysteresis = 0.1;

  /** Minimum time from finishing one shift to starting the next. */
  units::second_t minTimeBetweenShifts = 0.5_s;

  /** Drive torque is cut for this long before the actuator moves. */
  units::second_t torqueCutTime = 40_ms;

  /**
   * A gear that hasn't reported engaged after this long is a failed shift:
   * the transmission faults and goes back to the previous gear.
   */
  units::second_t engagementTimeout = 0.5_s;

  /** After a failed shift, no new shift starts for this long. */
  units::second_t faultLockoutTime = 2_s;

  /** When the shifter refuses to start a shift. */
  ShiftInterlocks interlocks;

  /**
   * Where engagement is confirmed: DiscreteIOInputs::engagedGear (kSensor),
   * or the encoder ratio estimate for an actuator without a gear sensor
   * (kEncoderEstimate). The fields below only apply to kEncoderEstimate.
   */
  ShiftFeedback feedback = ShiftFeedback::kSensor;

  /**
   * kEncoderEstimate: time the actuator gets to reach the new gear while the
   * drive motor is rev-matched to it.
   */
  units::second_t actuatorTravelTime = 0.1_s;

  /**
   * kEncoderEstimate: the drive pushes through the new gear for this long
   * before the estimate is checked. While engaged, the estimate has to
   * disagree with the gear for this long before the gear counts as lost.
   */
  units::second_t verifyTime = 0.1_s;

  /**
   * kEncoderEstimate: the estimate matches a gear when it is within this
   * fraction of that gear's ratio.
   */
  double engagementTolerance = 0.05;

  /**
   * kEncoderEstimate: time constant of the low-pass filter on the estimate
   * before it's compared with a gear (RatioEstimateFilter). Zero uses the raw
   * estimate. The filter restarts at each shift, so it never carries the old
   * gear's ratio into the new one; keep it well under verifyTime.
   */
  units::second_t ratioFilterTimeConstant = 0_s;
};

/**
 * Shifting transmission with a discrete set of ratios (gears).
 *
 * A shift runs as:
 *
 *   1. torque cut: the drive motor coasts so the transmission is unloaded;
 *   2. engaging: the actuator moves to the new gear while the drive motor is
 *      rev-matched to the wheel through the new gear's ratio, so the new
 *      gear engages at matched speed;
 *   3. engaged: once DiscreteIO reports the new gear, the drive tracks the
 *      commanded speed again.
 *
 * With ShiftFeedback::kEncoderEstimate, step 2 can't be confirmed by
 * the encoders: while rev-matched, the motor turns at the new gear's ratio
 * whether or not the gear is in. So the actuator gets actuatorTravelTime,
 * then the drive pushes through the new gear for verifyTime (a fourth
 * "verifying" step, kShifting) and the estimate is checked. A gear that
 * isn't in lets the motor run away from the wheel, which fails the shift. If
 * the wheel is too slow to estimate, the gear is assumed engaged and checked
 * once it moves: while engaged, an estimate that disagrees with the gear for
 * verifyTime counts as having popped out.
 *
 * A requested ratio maps to the nearest gear, with hysteresis. If the new
 * gear doesn't engage within engagementTimeout, the shift is abandoned, the
 * previous gear is re-engaged, and shifting locks out for faultLockoutTime.
 * A lost DiscreteIO also faults and holds the current gear.
 */
class DiscreteTransmission : public Transmission {
 public:
  /**
   * @throws std::invalid_argument if gearRatios is empty or initialGear is
   *         not one of its indices.
   */
  DiscreteTransmission(const DiscreteTransmissionConfig& config,
                       std::unique_ptr<DiscreteIO> io);

  void Periodic(const TransmissionContext& context) override;
  void RequestRatio(double ratio) override;
  double GetEffectiveRatio() const override;
  double GetRatioSetpoint() const override;
  double GetMinRatio() const override { return m_minRatio; }
  double GetMaxRatio() const override { return m_maxRatio; }
  std::vector<double> GetAvailableRatios() const override {
    return m_config.gearRatios;
  }
  /**
   * kFault while the sensor is lost or after a failed shift (until the lockout
   * ends); kNeutral while re-engaging the current gear.
   */
  ShiftState GetShiftState() const override;
  DriveCommand GetDriveCommand() const override;
  void Stop() override;

  /** Gear the drive is running through (last confirmed engaged). */
  int GetGear() const { return m_gear; }

  /** Gear being engaged; equals GetGear() when not shifting. */
  int GetTargetGear() const { return m_target; }

  /** Failed shifts since construction. */
  int GetFaultCount() const { return m_faultCount; }

  /** Gear RequestRatio(ratio) would shift to from the current gear. */
  int SelectGear(double ratio) const;

  /** Latest hardware readings. */
  const DiscreteIOInputs& GetInputs() const { return m_inputs; }
  /** The configuration this shifter was built with. */
  const DiscreteTransmissionConfig& GetConfig() const { return m_config; }

  /**
   * Adds gear, target gear, fault count, and actuator position to the common
   * transmission telemetry.
   */
  void InitSendable(wpi::SendableBuilder& builder) override;

 private:
  enum class Phase { kEngaged, kTorqueCut, kEngaging, kVerifying };

  void BeginEngaging(int gear);
  void FinishShift();
  void FailShift();
  /** Advances the kEngaging step. */
  void AdvanceEngaging();
  /** Whether the engaged gear has been lost (kEngaged only). */
  bool OutOfGear();
  /** Whether the estimate matches `gear`; nothing without an estimate. */
  std::optional<bool> EstimateMatches(int gear) const;

  DiscreteTransmissionConfig m_config;
  std::unique_ptr<DiscreteIO> m_io;
  DiscreteIOInputs m_inputs;
  TransmissionContext m_context;
  double m_minRatio;
  double m_maxRatio;

  Phase m_phase = Phase::kEngaged;
  int m_gear;
  int m_target;
  int m_faultCount = 0;
  units::second_t m_phaseTime = 0_s;
  units::second_t m_sinceShift;
  units::second_t m_lockout = 0_s;
  units::second_t m_mismatchTime = 0_s;
  bool m_initialGearCommanded = false;
  RatioEstimateFilter m_estimateFilter;
  /** This loop's filtered encoder estimate. */
  std::optional<double> m_estimate;
};

}  // namespace gaitlib
