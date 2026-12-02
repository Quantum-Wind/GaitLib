// Copyright (c) 2026 Quantum Wind
// SPDX-License-Identifier: BSD-3-Clause

#include "EfficiencyMeter.h"

#include <units/angle.h>
#include <units/math.h>

namespace {
units::horsepower_t Power(units::torque::foot_pound_t torque,
                          units::revolutions_per_minute_t speed) {
  return torque * speed / 1_rad;
}
}  // namespace

std::optional<double> Slip(std::optional<double> measuredRatio,
                           std::optional<double> referenceRatio) {
  if (!measuredRatio || !referenceRatio || *measuredRatio <= 0.0 ||
      *referenceRatio <= 0.0) {
    return std::nullopt;
  }
  return 1.0 - *referenceRatio / *measuredRatio;
}

void EfficiencyMeter::Add(const EfficiencySample& sample) {
  m_samples.push_back(sample);
  m_energy.Update(sample.inputVoltage, sample.inputCurrent, sample.dt);
  m_elapsed += sample.dt;
}

void EfficiencyMeter::Reset() {
  m_samples.clear();
  m_energy.Reset();
  m_elapsed = 0_s;
}

EfficiencyResult EfficiencyMeter::GetResult(
    std::optional<double> referenceRatio) const {
  EfficiencyResult result;
  result.samples = GetSampleCount();
  if (m_samples.empty()) {
    return result;
  }

  for (const auto& sample : m_samples) {
    result.inputSpeed += sample.inputSpeed;
    result.outputSpeed += sample.outputSpeed;
    result.inputTorque += sample.inputTorque;
    result.outputTorque += sample.outputTorque;
    result.inputPower += Power(sample.inputTorque, sample.inputSpeed);
    result.outputPower += Power(sample.outputTorque, sample.outputSpeed);
  }
  double n = result.samples;
  result.inputSpeed /= n;
  result.outputSpeed /= n;
  result.inputTorque /= n;
  result.outputTorque /= n;
  result.inputPower /= n;
  result.outputPower /= n;

  units::unit_t<units::squared<units::horsepower>> variance{0};
  for (const auto& sample : m_samples) {
    auto deviation =
        Power(sample.outputTorque, sample.outputSpeed) - result.outputPower;
    variance += deviation * deviation;
  }
  result.outputPowerStdDev = units::math::sqrt(variance / n);

  result.electricalPower = m_energy.GetEnergy() / m_elapsed;

  if (result.inputPower > 0_hp) {
    result.efficiency = result.outputPower / result.inputPower;
  }
  if (result.electricalPower > 0_hp) {
    result.systemEfficiency = result.outputPower / result.electricalPower;
  }
  if (units::math::abs(result.outputSpeed) > 0_rpm) {
    result.measuredRatio = result.inputSpeed / result.outputSpeed;
  }
  result.slip = Slip(result.measuredRatio, referenceRatio);
  return result;
}
