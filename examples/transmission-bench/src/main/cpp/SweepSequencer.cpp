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

// Ranges are planned right up to the limits; don't let rounding put a planned
// point a hair outside one.
constexpr double kSlack = 1e-9;

template <typename T>
bool Exceeds(T value, T limit) {
  return value > limit * (1.0 + kSlack);
}

template <typename T>
bool FallsShort(T value, T limit) {
  return value < limit * (1.0 - kSlack);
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

units::revolutions_per_minute_t InputSpeedAt(
    units::volt_t voltage, units::torque::foot_pound_t inputTorque,
    const BenchLimits& limits) {
  units::newton_meter_t motorTorque = inputTorque / limits.inputCoupling;
  units::revolutions_per_minute_t motorSpeed =
      limits.inputMotor.Speed(motorTorque, voltage);
  return motorSpeed / limits.inputCoupling;
}

std::optional<std::string_view> WhyUnreachable(const OperatingPoint& point,
                                               const BenchLimits& limits) {
  if (point.ratio <= 0.0) {
    return "ratio not positive";
  }
  auto loadTorque = units::math::abs(point.loadTorque);
  units::torque::foot_pound_t inputTorque =
      loadTorque / (point.ratio * limits.plannedEfficiency);
  std::optional<units::volt_t> voltage;
  units::revolutions_per_minute_t inputSpeed = units::math::abs(point.inputSpeed);
  if (point.inputVoltage) {
    voltage = units::math::abs(*point.inputVoltage);
    if (Exceeds(*voltage, limits.maxInputVoltage)) {
      return "voltage beyond the input motor";
    }
    // Unloaded, the fastest the voltage turns it.
    inputSpeed = InputSpeedAt(*voltage, 0_ftlb, limits);
  }
  if (Exceeds(inputSpeed, limits.maxShaftSpeed)) {
    return "input overspeed";
  }
  if (Exceeds(inputSpeed / point.ratio, limits.maxShaftSpeed)) {
    return "output overspeed";
  }
  if (Exceeds(loadTorque, limits.maxLoadTorque)) {
    return "load beyond the load motor";
  }
  if (Exceeds(inputTorque, limits.maxInputTorque)) {
    return "load beyond the input motor";
  }
  if (voltage && FallsShort(InputSpeedAt(*voltage, inputTorque, limits),
                            limits.minLoadedSpeed)) {
    return "input too slow under load";
  }
  return std::nullopt;
}

SweepRange RangeAtRatio(double ratio, const BenchLimits& limits) {
  if (ratio <= 0.0) {
    return {1_V, 0_V, 0_ftlb};
  }
  units::torque::foot_pound_t maxLoad = units::math::min(
      limits.maxLoadTorque,
      ratio * limits.plannedEfficiency * limits.maxInputTorque);
  units::torque::foot_pound_t inputTorque =
      maxLoad / (ratio * limits.plannedEfficiency);
  // Fastest the input may turn without either shaft overspeeding.
  units::revolutions_per_minute_t topSpeed =
      units::math::min(limits.maxShaftSpeed, ratio * limits.maxShaftSpeed);
  units::volt_t maxVoltage = units::math::min(
      limits.maxInputVoltage,
      limits.inputMotor.Voltage(0_Nm, topSpeed * limits.inputCoupling));
  units::volt_t minVoltage = limits.inputMotor.Voltage(
      inputTorque / limits.inputCoupling,
      limits.minLoadedSpeed * limits.inputCoupling);
  return {minVoltage, maxVoltage, maxLoad};
}

std::vector<OperatingPoint> VoltageSweepGrid(const std::vector<double>& ratios,
                                             int steps,
                                             const BenchLimits& limits) {
  std::vector<OperatingPoint> points;
  if (steps < 1) {
    return points;
  }
  for (double ratio : ratios) {
    auto range = RangeAtRatio(ratio, limits);
    if (range.IsEmpty()) {
      continue;
    }
    for (int i = 0; i < steps; ++i) {
      units::volt_t voltage =
          steps == 1 ? range.maxVoltage
                     : range.minVoltage + (range.maxVoltage - range.minVoltage) *
                                              i / (steps - 1);
      for (int k = 1; k <= steps; ++k) {
        OperatingPoint point;
        point.ratio = ratio;
        point.loadTorque = range.maxLoadTorque * k / steps;
        point.inputVoltage = voltage;
        points.push_back(point);
      }
    }
  }
  return points;
}

SweepSequencer::SweepSequencer(std::vector<OperatingPoint> points,
                               const SweepTiming& timing)
    : m_points{std::move(points)}, m_timing{timing} {
  if (m_points.empty()) {
    m_phase = Phase::kDone;
  } else {
    m_setpoint = {m_points[0].ratio, m_points[0].inputSpeed, 0_ftlb,
                  m_points[0].inputVoltage};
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
  m_setpoint.inputVoltage = point.inputVoltage;

  switch (m_phase) {
    case Phase::kShift: {
      RampLoad(0_ftlb, status.dt);
      bool ready = status.shiftState == gaitlib::ShiftState::kEngaged &&
                   m_setpoint.loadTorque == 0_ftlb;
      bool upToSpeed;
      if (point.inputVoltage) {
        // Open loop: there's no speed to reach, so wait for it to stop
        // changing, engaged and unloaded.
        if (!ready || units::math::abs(status.inputSpeed - m_steadySpeed) >
                          m_timing.speedTolerance) {
          m_steadySpeed = status.inputSpeed;
          m_steadyFor = 0_s;
        } else {
          m_steadyFor += status.dt;
        }
        upToSpeed = Reached(m_steadyFor, m_timing.steadyTime);
      } else {
        upToSpeed = units::math::abs(status.inputSpeed - point.inputSpeed) <=
                    m_timing.speedTolerance;
      }
      if (ready && upToSpeed) {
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
  m_steadyFor = 0_s;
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
