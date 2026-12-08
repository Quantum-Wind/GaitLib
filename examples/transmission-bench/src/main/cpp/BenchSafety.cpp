// Copyright (c) 2026 Quantum Wind
// SPDX-License-Identifier: BSD-3-Clause

#include "BenchSafety.h"

#include <units/math.h>

std::optional<std::string_view> BenchSafety::Check(
    const SafetyStatus& status) {
  if (m_trip) {
    return m_trip;
  }
  auto setpoint = units::math::abs(status.inputSetpoint);
  bool stalled = setpoint > 0_rpm && units::math::abs(status.inputSpeed) <
                                         m_limits.stallFraction * setpoint;
  m_stalledFor = stalled ? m_stalledFor + status.dt : 0_s;

  if (units::math::abs(status.inputSpeed) > m_limits.maxShaftSpeed ||
      units::math::abs(status.outputSpeed) > m_limits.maxShaftSpeed) {
    m_trip = "shaft overspeed";
  } else if (m_stalledFor >= m_limits.stallTime - 1e-9_s) {
    m_trip = "input stalled";
  } else if (status.inputTemperature > m_limits.maxMotorTemperature ||
             status.loadTemperature > m_limits.maxMotorTemperature) {
    m_trip = "motor overheated";
  } else if (!status.loadCellConnected) {
    m_trip = "load cell disconnected";
  } else if (status.shiftState == gaitlib::ShiftState::kFault) {
    m_trip = "transmission fault";
  }
  return m_trip;
}

void BenchSafety::Reset() {
  m_trip.reset();
  m_stalledFor = 0_s;
}
