// Copyright (c) 2026 Quantum Wind
// SPDX-License-Identifier: BSD-3-Clause

#pragma once

#include <memory>
#include <utility>
#include <vector>

#include <units/time.h>

#include "gaitlib/transmission/DiscreteIO.h"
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
  enum class Phase { kEngaged, kTorqueCut, kEngaging };

  void BeginEngaging(int gear);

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
};

}  // namespace gaitlib
