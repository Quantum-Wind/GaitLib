// Copyright (c) 2026 Quantum Wind
// SPDX-License-Identifier: BSD-3-Clause

#include "TractionSequencer.h"

#include <utility>

#include <units/math.h>

#include "EfficiencyMeter.h"

namespace {
// Times are counted in loop periods, which accumulate floating-point error;
// don't let that cost an extra loop.
bool Reached(units::second_t elapsed, units::second_t duration) {
  return elapsed >= duration - 1e-9_s;
}
}  // namespace

std::vector<TractionPoint> TractionGrid(
    const std::vector<double>& ratios,
    const std::vector<units::revolutions_per_minute_t>& inputSpeeds,
    const BenchLimits& limits) {
  std::vector<TractionPoint> points;
  for (double ratio : ratios) {
    for (auto speed : inputSpeeds) {
      if (WhyUnreachable({ratio, speed, 0_ftlb}, limits)) {
        continue;
      }
      // The load the input can still drive: torque out = ratio x efficiency
      // x torque in.
      auto inputLimited =
          limits.maxInputTorque * ratio * limits.plannedEfficiency;
      points.push_back(
          {ratio, speed, units::math::min(limits.maxLoadTorque, inputLimited)});
    }
  }
  return points;
}

std::string_view TractionOutcomeName(TractionOutcome outcome) {
  switch (outcome) {
    case TractionOutcome::kSlipped:
      return "slipped";
    case TractionOutcome::kHeld:
      return "held max load";
    case TractionOutcome::kInputSlowed:
      return "input slowed";
    case TractionOutcome::kSkipped:
      break;
  }
  return "skipped";
}

TractionSequencer::TractionSequencer(std::vector<TractionPoint> points,
                                     const TractionSettings& settings)
    : m_points{std::move(points)},
      m_settings{settings},
      m_ratioFilter{settings.ratioFilterTimeConstant} {
  if (m_points.empty()) {
    m_phase = Phase::kDone;
  } else {
    m_setpoint = {m_points[0].ratio, m_points[0].inputSpeed, 0_ftlb};
  }
}

void TractionSequencer::Update(const TractionStatus& status) {
  if (m_phase == Phase::kDone) {
    m_setpoint = {};
    return;
  }
  m_phaseTime += status.dt;
  const auto& point = m_points[m_index];
  const auto& timing = m_settings.timing;

  switch (m_phase) {
    case Phase::kShift: {
      // Unload at the last point's ratio, then move to this one.
      RampLoad(0_ftlb, status.dt);
      if (m_setpoint.loadTorque > 0_ftlb) {
        break;
      }
      m_setpoint.ratio = point.ratio;
      m_setpoint.inputSpeed = point.inputSpeed;
      bool upToSpeed = units::math::abs(status.inputSpeed - point.inputSpeed) <=
                       timing.speedTolerance;
      if (status.shiftState == gaitlib::ShiftState::kEngaged && upToSpeed) {
        Enter(Phase::kSettle);
      }
      break;
    }
    case Phase::kSettle:
      if (Reached(m_phaseTime, timing.settleTime)) {
        Enter(Phase::kReference);
      }
      return;  // no timeout while holding
    case Phase::kReference:
      m_inputSum += status.inputSpeed;
      m_outputSum += status.outputSpeed;
      if (Reached(m_phaseTime, timing.measureTime)) {
        if (units::math::abs(m_outputSum) > 0_rpm &&
            m_inputSum / m_outputSum > 0.0) {
          m_reference = static_cast<double>(m_inputSum / m_outputSum);
          Enter(Phase::kRamp);
        } else {
          Finish(TractionOutcome::kSkipped);
        }
      }
      return;
    case Phase::kRamp:
      UpdateRamp(status);
      return;
    case Phase::kDone:
      return;
  }
  if (Reached(m_phaseTime, timing.phaseTimeout)) {
    Finish(TractionOutcome::kSkipped);
  }
}

void TractionSequencer::UpdateRamp(const TractionStatus& status) {
  const auto& point = m_points[m_index];
  RampLoad(point.maxLoad, status.dt);

  std::optional<double> measured;
  if (units::math::abs(status.outputSpeed) >= m_settings.minOutputSpeed) {
    measured = static_cast<double>(status.inputSpeed / status.outputSpeed);
  }
  auto filtered = m_ratioFilter.Calculate(measured, status.dt);
  // Output (nearly) stopped while the input turns: slipping completely.
  m_slip = filtered ? Slip(filtered, m_reference) : std::optional{1.0};

  if (m_slip && *m_slip > m_settings.slipThreshold) {
    if (m_slipTime == 0_s) {
      m_slipLoad = m_setpoint.loadTorque;
    }
    m_slipTime += status.dt;
    if (Reached(m_slipTime, m_settings.slipHoldTime)) {
      Finish(TractionOutcome::kSlipped);
      return;
    }
  } else {
    m_slipTime = 0_s;
    m_slipLoad.reset();
  }

  if (status.inputSpeed < point.inputSpeed - m_settings.timing.speedTolerance) {
    m_slowTime += status.dt;
    if (Reached(m_slowTime, m_settings.slipHoldTime)) {
      Finish(TractionOutcome::kInputSlowed);
      return;
    }
  } else {
    m_slowTime = 0_s;
  }

  if (m_setpoint.loadTorque >= point.maxLoad) {
    m_atMaxTime += status.dt;
    if (Reached(m_atMaxTime, m_settings.slipHoldTime)) {
      Finish(TractionOutcome::kHeld);
      return;
    }
  }

  // Long enough to ramp all the way and hold, plus the usual timeout.
  auto rampTime = point.maxLoad / m_settings.rampRate;
  if (Reached(m_phaseTime, rampTime + m_settings.timing.phaseTimeout)) {
    Finish(TractionOutcome::kSkipped);
  }
}

void TractionSequencer::RampLoad(units::torque::foot_pound_t target,
                                 units::second_t dt) {
  // Up at the slow search rate, back down at the sweep's.
  auto rate = target > m_setpoint.loadTorque ? m_settings.rampRate
                                             : m_settings.timing.loadRampRate;
  units::torque::foot_pound_t step = rate * dt;
  auto error = target - m_setpoint.loadTorque;
  m_setpoint.loadTorque = units::math::abs(error) <= step
                              ? target
                              : m_setpoint.loadTorque +
                                    (error > 0_ftlb ? step : -step);
}

void TractionSequencer::Enter(Phase phase) {
  m_phase = phase;
  m_phaseTime = 0_s;
}

void TractionSequencer::Finish(TractionOutcome outcome) {
  TractionResult result{m_index, m_points[m_index], outcome, {}, m_reference,
                        {}, m_setpoint.loadTorque};
  if (outcome == TractionOutcome::kSlipped) {
    result.slipLoad = m_slipLoad;
  }
  if (outcome == TractionOutcome::kSkipped) {
    result.failedPhase = GetPhaseName();
  }
  m_finished = result;

  m_inputSum = 0_rpm;
  m_outputSum = 0_rpm;
  m_reference.reset();
  m_ratioFilter.Reset();
  m_slip.reset();
  m_slipTime = 0_s;
  m_slowTime = 0_s;
  m_atMaxTime = 0_s;
  m_slipLoad.reset();
  ++m_index;
  Enter(m_index < m_points.size() ? Phase::kShift : Phase::kDone);
}

std::optional<TractionResult> TractionSequencer::TakeFinished() {
  return std::exchange(m_finished, std::nullopt);
}

std::string_view TractionSequencer::GetPhaseName() const {
  switch (m_phase) {
    case Phase::kShift:
      return "Shift";
    case Phase::kSettle:
      return "Settle";
    case Phase::kReference:
      return "Reference";
    case Phase::kRamp:
      return "Ramp";
    case Phase::kDone:
      break;
  }
  return "Done";
}
