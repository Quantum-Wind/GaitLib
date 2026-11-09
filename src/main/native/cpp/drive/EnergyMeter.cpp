// Copyright (c) 2026 Quantum Wind
// SPDX-License-Identifier: BSD-3-Clause

#include "gaitlib/drive/EnergyMeter.h"

#include <units/math.h>

namespace gaitlib {

void EnergyMeter::Update(units::volt_t appliedVoltage, units::ampere_t current,
                         units::second_t dt) {
  m_power = units::math::abs(appliedVoltage * current);
  m_energy += m_power * dt;
  m_peakPower = units::math::max(m_peakPower, m_power);
  m_peakCurrent = units::math::max(m_peakCurrent, units::math::abs(current));
}

void EnergyMeter::Reset() { *this = EnergyMeter{}; }

}  // namespace gaitlib
