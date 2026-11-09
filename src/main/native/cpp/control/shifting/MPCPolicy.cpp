// Copyright (c) 2026 Quantum Wind
// SPDX-License-Identifier: BSD-3-Clause

#include "gaitlib/control/shifting/MPCPolicy.h"

#include <algorithm>
#include <chrono>
#include <cmath>
#include <stdexcept>

// wpi::SmallVector (used by Sleipnir) points at its own inline storage while
// constructing, which newer GCCs flag as a use before initialization.
#if defined(__GNUC__) && !defined(__clang__)
#pragma GCC diagnostic push
#pragma GCC diagnostic ignored "-Wmaybe-uninitialized"
#endif
#include <sleipnir/optimization/problem.hpp>
#if defined(__GNUC__) && !defined(__clang__)
#pragma GCC diagnostic pop
#endif
#include <units/acceleration.h>
#include <units/energy.h>
#include <units/force.h>
#include <units/math.h>

namespace gaitlib {

namespace {

const MPCPolicyConfig& Validate(const MPCPolicyConfig& config) {
  if (config.horizon < 1) {
    throw std::invalid_argument{"MPCPolicy horizon must be at least 1"};
  }
  return config;
}
}  // namespace

MPCPolicy::MPCPolicy(const MPCPolicyConfig& config)
    : m_config{Validate(config)} {}

double MPCPolicy::Calculate(const ShiftContext& context) {
  const auto& model = m_config.model;
  const auto& motor = model.motor;
  const auto& objective = context.objective;
  const auto radius = model.module.wheelRadius;
  const auto mass = model.massPerModule;
  const units::force::pound_t rollingForce =
      model.rollingResistance * mass * 1_SG;

  // Sleipnir only takes plain numbers, so the problem is posed in ft/s, volts,
  // amps, and lbf, with these coefficients worked out in units first.
  const double dt = context.dt.value();
  const double rolling = rollingForce.value();
  const double voltsPerSpeed =
      units::volt_t{1_fps / radius * 1_rad / motor.Kv}.value();
  const double ampsPerVolt = units::ampere_t{1_V / motor.R}.value();
  const double forcePerAmp =
      units::force::pound_t{motor.Kt * 1_A / radius}.value();
  const double accelPerForce =
      units::feet_per_second_squared_t{1_lbf / mass}.value();
  const double energyPerVoltAmpSecond =
      units::energy::foot_pound_t{1_V * 1_A * 1_s}.value();
  const double maxStep = m_config.maxRatioRate * dt;
  const double battery = context.batteryVoltage.value();
  const double currentLimit = model.currentLimit.value();
  const double reference = units::math::abs(context.wheelSpeed).value();
  const double held =
      std::clamp(context.currentRatio, m_config.minRatio, m_config.maxRatio);
  // First-order actuator lag, discretized exactly.
  double follow = 1.0;
  if (m_config.actuatorTimeConstant > 0_s) {
    follow = 1.0 - units::math::exp(units::dimensionless::scalar_t{
                       -context.dt / m_config.actuatorTimeConstant});
  }

  // Multiple shooting: speeds are decision variables tied together by the
  // dynamics, which keeps the problem sparse.
  slp::Problem problem;
  std::vector<slp::Variable> ratios;
  slp::Variable cost = 0.0;
  slp::Variable speed = units::math::abs(context.measuredWheelSpeed).value();
  slp::Variable actual = held;  // ratio the drive runs through
  // The rate limit applies to the command, starting from the last one sent.
  slp::Variable previous = m_lastCommand.value_or(held);

  for (int k = 0; k < m_config.horizon; ++k) {
    auto ratio = problem.decision_variable();
    auto voltage = problem.decision_variable();
    auto next = problem.decision_variable();
    // Warm start from the last plan, shifted one step.
    size_t guess = static_cast<size_t>(k) + 1;
    ratio.set_value(guess < m_plan.size() ? m_plan[guess] : held);
    voltage.set_value(0.0);
    next.set_value(speed.value());

    actual = actual + follow * (ratio - actual);
    auto reduction = model.module.fixedReduction * actual;
    auto backEmf = voltsPerSpeed * speed * reduction;
    auto current = ampsPerVolt * (voltage - backEmf);
    auto force = forcePerAmp * current * reduction - rolling;
    problem.subject_to(next == speed + dt * accelPerForce * force);

    cost += objective.speedWeight * (reference - next) * (reference - next) +
            objective.energyWeight * energyPerVoltAmpSecond * voltage *
                current * dt +
            m_config.ratioRateWeight * (ratio - previous) * (ratio - previous);

    problem.subject_to(ratio >= m_config.minRatio);
    problem.subject_to(ratio <= m_config.maxRatio);
    problem.subject_to(ratio - previous <= maxStep);
    problem.subject_to(previous - ratio <= maxStep);
    problem.subject_to(voltage <= battery);
    problem.subject_to(voltage >= -battery);
    problem.subject_to(current <= currentLimit);
    problem.subject_to(current >= -currentLimit);

    ratios.push_back(ratio);
    previous = ratio;
    speed = next;
  }
  problem.minimize(cost);

  slp::Options options;
  options.tolerance = 1e-4;
  options.timeout =
      std::chrono::duration<double>{m_config.solveTimeout.value()};
  auto start = std::chrono::steady_clock::now();
  auto status = problem.solve(options);
  std::chrono::duration<double> elapsed =
      std::chrono::steady_clock::now() - start;
  m_lastSolveTime = units::second_t{elapsed.count()};

  m_lastSucceeded = status == slp::ExitStatus::SUCCESS;
  if (!m_lastSucceeded) {
    m_plan.clear();
    m_lastCommand = held;
    return held;
  }
  m_plan.clear();
  for (auto& ratio : ratios) {
    m_plan.push_back(ratio.value());
  }
  m_lastCommand = m_plan.front();
  return m_plan.front();
}

}  // namespace gaitlib
