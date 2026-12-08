// Copyright (c) 2026 Quantum Wind
// SPDX-License-Identifier: BSD-3-Clause

#pragma once

#include <optional>
#include <string_view>

#include <gaitlib/transmission/Transmission.h>
#include <units/angular_velocity.h>
#include <units/temperature.h>
#include <units/time.h>

/** Limits the bench must stay inside. */
struct SafetyLimits {
  /** Fastest either shaft may turn. */
  units::revolutions_per_minute_t maxShaftSpeed;
  /** Input below this fraction of its setpoint counts as stalled... */
  double stallFraction;
  /** ...once it has been for this long. */
  units::second_t stallTime;
  /** Hottest either motor may get. */
  units::fahrenheit_t maxMotorTemperature;
};

/** What the safety check looks at each loop. */
struct SafetyStatus {
  units::revolutions_per_minute_t inputSpeed = 0_rpm;
  units::revolutions_per_minute_t outputSpeed = 0_rpm;
  /**
   * Input speed the bench is commanding (0 when not driving). With the input
   * on a voltage, the speed that voltage makes unloaded.
   */
  units::revolutions_per_minute_t inputSetpoint = 0_rpm;
  bool loadCellConnected = true;
  gaitlib::ShiftState shiftState = gaitlib::ShiftState::kEngaged;
  units::second_t dt = 20_ms;
  units::fahrenheit_t inputTemperature = 70_degF;
  units::fahrenheit_t loadTemperature = 70_degF;
};

/**
 * Decides when the bench has to stop: a shaft overspeeding, the input stalled
 * against the load, a motor overheating, the load cell lost, or the
 * transmission faulted. Once
 * tripped it stays tripped until Reset().
 */
class BenchSafety {
 public:
  explicit BenchSafety(const SafetyLimits& limits) : m_limits{limits} {}

  /** Checks one loop; returns why the bench must stop, once tripped. */
  std::optional<std::string_view> Check(const SafetyStatus& status);

  /** Why the bench stopped, or nothing while it's fine. */
  std::optional<std::string_view> GetTrip() const { return m_trip; }

  /** Clears a trip and the stall timer. */
  void Reset();

 private:
  SafetyLimits m_limits;
  units::second_t m_stalledFor = 0_s;
  std::optional<std::string_view> m_trip;
};
