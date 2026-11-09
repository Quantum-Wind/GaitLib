// Copyright (c) 2026 Quantum Wind
// SPDX-License-Identifier: BSD-3-Clause

#pragma once

#include <units/current.h>
#include <units/energy.h>
#include <units/power.h>
#include <units/time.h>
#include <units/voltage.h>

namespace gaitlib {

/**
 * Integrates a motor's electrical energy use.
 *
 * Power is |applied voltage * stator current|, which equals the battery-side
 * power the motor controller draws for that motor (ignoring controller
 * losses). Regenerative braking is counted as consumption, so totals are a
 * conservative upper bound.
 *
 * GaitModule and GaitDrive publish their meters through their Sendables;
 * frc::DataLogManager::Start() records them to the robot's log alongside
 * everything else on NetworkTables.
 */
class EnergyMeter {
 public:
  /** Adds one sample held for `dt`. */
  void Update(units::volt_t appliedVoltage, units::ampere_t current,
              units::second_t dt);

  /** Zeroes energy and peaks. */
  void Reset();

  /** Energy used since construction or Reset(). */
  units::energy::foot_pound_t GetEnergy() const { return m_energy; }
  /** Power in the latest sample. */
  units::horsepower_t GetPower() const { return m_power; }
  /** Highest power seen. */
  units::horsepower_t GetPeakPower() const { return m_peakPower; }
  /** Highest current magnitude seen. */
  units::ampere_t GetPeakCurrent() const { return m_peakCurrent; }

 private:
  units::energy::foot_pound_t m_energy = 0_ftlbf;
  units::horsepower_t m_power = 0_hp;
  units::horsepower_t m_peakPower = 0_hp;
  units::ampere_t m_peakCurrent = 0_A;
};

}  // namespace gaitlib
