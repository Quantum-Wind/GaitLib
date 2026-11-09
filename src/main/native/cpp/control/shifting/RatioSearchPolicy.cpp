// Copyright (c) 2026 Quantum Wind
// SPDX-License-Identifier: BSD-3-Clause

#include "gaitlib/control/shifting/RatioSearchPolicy.h"

#include <algorithm>
#include <limits>
#include <stdexcept>

#include <units/acceleration.h>
#include <units/energy.h>
#include <units/force.h>
#include <units/math.h>

namespace gaitlib {

namespace {}  // namespace

std::vector<double> RatioSearchPolicyConfig::RatioSweep(double min, double max,
                                                        int count) {
  if (count < 2) {
    return {min};
  }
  std::vector<double> ratios;
  for (int i = 0; i < count; ++i) {
    ratios.push_back(min + (max - min) * i / (count - 1));
  }
  return ratios;
}

RatioSearchPolicy::RatioSearchPolicy(const RatioSearchPolicyConfig& config)
    : m_config{config} {
  if (m_config.candidateRatios.empty()) {
    throw std::invalid_argument{"RatioSearchPolicy needs candidate ratios"};
  }
  if (m_config.horizon < 1) {
    throw std::invalid_argument{"RatioSearchPolicy horizon must be at least 1"};
  }
}

RatioPrediction RatioSearchPolicy::Predict(double ratio,
                                           units::feet_per_second_t speed,
                                           units::feet_per_second_t target,
                                           units::volt_t available,
                                           units::second_t dt) const {
  const auto& model = m_config.model;
  const auto& motor = model.motor;
  const auto radius = model.module.wheelRadius;
  const auto mass = model.massPerModule;
  const auto limit = model.currentLimit;
  const units::force::pound_t rolling = model.rollingResistance * mass * 1_SG;
  const double reduction = model.module.fixedReduction * ratio;
  const units::volt_t backEmf = speed / radius * reduction * 1_rad / motor.Kv;
  const auto forcePerAmp = motor.Kt * reduction / radius;

  // The current that would reach the target in one loop, within the limits.
  const units::force::pound_t force = mass * (target - speed) / dt + rolling;
  units::ampere_t current =
      std::clamp<units::ampere_t>(force / forcePerAmp, -limit, limit);
  const units::volt_t voltage = std::clamp<units::volt_t>(
      units::volt_t{current * motor.R} + backEmf, -available, available);
  current =
      std::clamp<units::ampere_t>((voltage - backEmf) / motor.R, -limit, limit);

  const units::force::pound_t drive = forcePerAmp * current;
  const units::feet_per_second_squared_t accel = (drive - rolling) / mass;
  return {speed + accel * dt, voltage, current, voltage * current};
}

double RatioSearchPolicy::Calculate(const ShiftContext& context) {
  auto target = units::math::abs(context.wheelSpeed);
  auto speed = units::math::abs(context.measuredWheelSpeed);
  auto available = context.batteryVoltage * (1.0 - m_config.voltageHeadroom);
  const auto& objective = context.objective;

  double best = m_config.candidateRatios.front();
  double bestCost = std::numeric_limits<double>::infinity();
  units::energy::foot_pound_t bestEnergy{
      std::numeric_limits<double>::infinity()};
  for (double ratio : m_config.candidateRatios) {
    double cost = 0.0;
    units::energy::foot_pound_t energy = 0_ftlbf;
    auto predicted = speed;
    for (int k = 0; k < m_config.horizon; ++k) {
      auto step = Predict(ratio, predicted, target, available, context.dt);
      units::feet_per_second_t error = target - step.nextSpeed;
      units::energy::foot_pound_t stepEnergy = step.power * context.dt;
      // ShiftObjective's weights are per (ft/s)^2 and per ft-lbf.
      cost += objective.speedWeight * error.value() * error.value() +
              objective.energyWeight * stepEnergy.value();
      energy += stepEnergy;
      predicted = step.nextSpeed;
    }
    // Costs within rounding of each other are a tie: take the cheaper ratio.
    constexpr double kTie = 1e-12;
    if (cost < bestCost - kTie ||
        (cost <= bestCost + kTie && energy < bestEnergy)) {
      best = ratio;
      bestCost = std::min(cost, bestCost);
      bestEnergy = energy;
    }
  }
  return best;
}

}  // namespace gaitlib
