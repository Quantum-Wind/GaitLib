// Copyright (c) 2026 Quantum Wind
// SPDX-License-Identifier: BSD-3-Clause

#include "SweepSequencer.h"

#include <utility>

#include <units/math.h>

namespace {
// Times are counted in loop periods, which accumulate floating-point error;
// don't let that cost an extra loop.
bool Reached(units::second_t elapsed, units::second_t duration) {
  return elapsed >= duration - 1e-9_s;
}
}  // namespace

std::vector<OperatingPoint> SweepGrid(
    const std::vector<double>& ratios,
    const std::vector<units::revolutions_per_minute_t>& inputSpeeds,
    const std::vector<units::torque::foot_pound_t>& loadTorques) {
  std::vector<OperatingPoint> points;
  for (double ratio : ratios) {
    for (auto speed : inputSpeeds) {
      for (auto torque : loadTorques) {
        points.push_back({ratio, speed, torque});
      }
    }
  }
  return points;
}

std::optional<std::string_view> WhyUnreachable(const OperatingPoint& point,
                                               const BenchLimits& limits) {
  if (point.ratio <= 0.0) {
    return "ratio not positive";
  }
  auto inputSpeed = units::math::abs(point.inputSpeed);
  auto loadTorque = units::math::abs(point.loadTorque);
  if (inputSpeed > limits.maxShaftSpeed) {
    return "input overspeed";
  }
  if (inputSpeed / point.ratio > limits.maxShaftSpeed) {
    return "output overspeed";
  }
  if (loadTorque > limits.maxLoadTorque) {
    return "load beyond the load motor";
  }
  if (loadTorque / (point.ratio * limits.plannedEfficiency) >
      limits.maxInputTorque) {
    return "load beyond the input motor";
  }
  return std::nullopt;
}

SweepSequencer::SweepSequencer(std::vector<OperatingPoint> points,
                               const SweepTiming& timing)
    : m_points{std::move(points)}, m_timing{timing} {
  if (m_points.empty()) {
    m_phase = Phase::kDone;
  } else {
    m_setpoint = {m_points[0].ratio, m_points[0].inputSpeed, 0_ftlb};
  }
}

void SweepSequencer::Update(const SweepStatus& status) {
  if (m_phase == Phase::kDone) {
    m_setpoint = {};
    return;
  }
  m_phaseTime += status.dt;
  const auto& point = m_points[m_index];
  m_setpoint.ratio = point.ratio;
  m_setpoint.inputSpeed = point.inputSpeed;

  switch (m_phase) {
    case Phase::kShift: {
      RampLoad(0_ftlb, status.dt);
      bool upToSpeed = units::math::abs(status.inputSpeed - point.inputSpeed) <=
                       m_timing.speedTolerance;
      if (status.shiftState == gaitlib::ShiftState::kEngaged && upToSpeed &&
          m_setpoint.loadTorque == 0_ftlb) {
        Enter(Phase::kLoad);
      }
      break;
    }
    case Phase::kLoad:
      RampLoad(point.loadTorque, status.dt);
      if (m_setpoint.loadTorque == point.loadTorque) {
        Enter(Phase::kSettle);
      }
      break;
    case Phase::kSettle:
      if (Reached(m_phaseTime, m_timing.settleTime)) {
        Enter(Phase::kMeasure);
      }
      return;  // no timeout while holding
    case Phase::kMeasure:
      if (Reached(m_phaseTime, m_timing.measureTime)) {
        Finish(true);
      }
      return;
    case Phase::kDone:
      return;
  }
  if (Reached(m_phaseTime, m_timing.phaseTimeout)) {
    Finish(false);
  }
}

void SweepSequencer::RampLoad(units::torque::foot_pound_t target,
                              units::second_t dt) {
  units::torque::foot_pound_t step = m_timing.loadRampRate * dt;
  auto error = target - m_setpoint.loadTorque;
  m_setpoint.loadTorque = units::math::abs(error) <= step
                              ? target
                              : m_setpoint.loadTorque +
                                    (error > 0_ftlb ? step : -step);
}

void SweepSequencer::Enter(Phase phase) {
  m_phase = phase;
  m_phaseTime = 0_s;
}

void SweepSequencer::Finish(bool measured) {
  m_finished = FinishedPoint{m_index, m_points[m_index], measured,
                             measured ? std::string_view{} : GetPhaseName()};
  ++m_index;
  Enter(m_index < m_points.size() ? Phase::kShift : Phase::kDone);
}

std::optional<FinishedPoint> SweepSequencer::TakeFinished() {
  return std::exchange(m_finished, std::nullopt);
}

std::string_view SweepSequencer::GetPhaseName() const {
  switch (m_phase) {
    case Phase::kShift:
      return "Shift";
    case Phase::kLoad:
      return "Load";
    case Phase::kSettle:
      return "Settle";
    case Phase::kMeasure:
      return "Measure";
    case Phase::kDone:
      break;
  }
  return "Done";
}
