// Copyright (c) 2026 Quantum Wind
// SPDX-License-Identifier: BSD-3-Clause

#include "gaitlib/transmission/DiscreteTransmission.h"

#include <algorithm>
#include <cmath>
#include <stdexcept>
#include <utility>

#include <units/math.h>
#include <wpi/sendable/SendableBuilder.h>

namespace gaitlib {

namespace {
const DiscreteTransmissionConfig& Validate(
    const DiscreteTransmissionConfig& config) {
  if (config.gearRatios.empty()) {
    throw std::invalid_argument{"DiscreteTransmission needs at least one gear"};
  }
  if (config.initialGear < 0 ||
      config.initialGear >= static_cast<int>(config.gearRatios.size())) {
    throw std::invalid_argument{
        "DiscreteTransmission initialGear out of range"};
  }
  return config;
}

// Times are counted in loop periods, which accumulate floating-point error;
// don't let that cost an extra loop.
bool Reached(units::second_t elapsed, units::second_t duration) {
  return elapsed >= duration - 1e-9_s;
}
}  // namespace

DiscreteTransmission::DiscreteTransmission(
    const DiscreteTransmissionConfig& config, std::unique_ptr<DiscreteIO> io)
    : m_config{Validate(config)},
      m_io{std::move(io)},
      m_minRatio{*std::min_element(config.gearRatios.begin(),
                                   config.gearRatios.end())},
      m_maxRatio{*std::max_element(config.gearRatios.begin(),
                                   config.gearRatios.end())},
      m_gear{config.initialGear},
      m_target{config.initialGear},
      m_sinceShift{config.minTimeBetweenShifts},
      m_estimateFilter{config.ratioFilterTimeConstant} {}

void DiscreteTransmission::Periodic(const TransmissionContext& context) {
  m_context = context;
  m_io->UpdateInputs(m_inputs);
  m_phaseTime += context.dt;
  m_sinceShift += context.dt;
  m_lockout = units::math::max(m_lockout - context.dt, 0_s);
  m_estimate = m_estimateFilter.Calculate(context.estimatedRatio, context.dt);

  if (!m_inputs.connected) {
    return;  // Hold everything until the sensor comes back.
  }
  if (m_config.feedback == ShiftFeedback::kEncoderEstimate &&
      !m_initialGearCommanded) {
    // Nothing reports the actuator's position, so put it in the assumed gear.
    m_initialGearCommanded = true;
    m_io->SetGear(m_gear);
  }

  if (m_phase == Phase::kEngaged) {
    // Popped out of gear (or the sensor disagrees): drive back into it.
    if (OutOfGear()) {
      BeginEngaging(m_gear);
    }
  } else if (m_phase == Phase::kTorqueCut) {
    if (Reached(m_phaseTime, m_config.torqueCutTime)) {
      BeginEngaging(m_target);
    }
  } else if (m_phase == Phase::kEngaging) {
    AdvanceEngaging();
  } else if (Reached(m_phaseTime, m_config.verifyTime)) {  // kVerifying
    // Too slow to tell: assume it's in, and OutOfGear() checks once moving.
    if (EstimateMatches(m_target).value_or(true)) {
      FinishShift();
    } else {
      FailShift();
    }
  }
}

void DiscreteTransmission::AdvanceEngaging() {
  if (m_config.feedback == ShiftFeedback::kEncoderEstimate) {
    if (Reached(m_phaseTime, m_config.actuatorTravelTime)) {
      m_phase = Phase::kVerifying;
      m_phaseTime = 0_s;
    }
  } else if (m_inputs.engagedGear == m_target) {
    FinishShift();
  } else if (Reached(m_phaseTime, m_config.engagementTimeout)) {
    FailShift();
  }
}

bool DiscreteTransmission::OutOfGear() {
  if (m_config.feedback == ShiftFeedback::kSensor) {
    return m_inputs.engagedGear != m_gear;
  }
  if (EstimateMatches(m_gear).value_or(true)) {
    m_mismatchTime = 0_s;
    return false;
  }
  m_mismatchTime += m_context.dt;
  return Reached(m_mismatchTime, m_config.verifyTime);
}

std::optional<bool> DiscreteTransmission::EstimateMatches(int gear) const {
  if (!m_estimate) {
    return std::nullopt;
  }
  double ratio = m_config.gearRatios[gear];
  return std::abs(*m_estimate - ratio) <=
         m_config.engagementTolerance * ratio;
}

void DiscreteTransmission::FinishShift() {
  m_gear = m_target;
  m_phase = Phase::kEngaged;
  m_sinceShift = 0_s;
  m_mismatchTime = 0_s;
}

void DiscreteTransmission::FailShift() {
  ++m_faultCount;
  m_lockout = m_config.faultLockoutTime;
  BeginEngaging(m_gear);
}

void DiscreteTransmission::BeginEngaging(int gear) {
  m_target = gear;
  m_phase = Phase::kEngaging;
  m_phaseTime = 0_s;
  m_estimateFilter.Reset();
  m_io->SetGear(gear);
}

int DiscreteTransmission::SelectGear(double ratio) const {
  ratio = ClampRatio(ratio);
  const auto& gears = m_config.gearRatios;

  int best = m_gear;
  double bestDistance = std::abs(ratio - gears[m_gear]);
  for (int i = 0; i < static_cast<int>(gears.size()); ++i) {
    double distance = std::abs(ratio - gears[i]);
    if (distance < bestDistance) {
      best = i;
      bestDistance = distance;
    }
  }
  if (best == m_gear) {
    return m_gear;
  }
  double margin = std::abs(ratio - gears[m_gear]) - bestDistance;
  double gap = std::abs(gears[m_gear] - gears[best]);
  return margin > m_config.hysteresis * gap ? best : m_gear;
}

void DiscreteTransmission::RequestRatio(double ratio) {
  if (GetShiftState() != ShiftState::kEngaged ||
      !Reached(m_sinceShift, m_config.minTimeBetweenShifts)) {
    return;
  }
  int gear = SelectGear(ratio);
  if (gear == m_gear) {
    return;
  }
  double ceiling = MaxRatioBeforeOverRev(GetEffectiveRatio(), m_context,
                                         m_config.interlocks);
  if (m_config.gearRatios[gear] > ceiling ||
      !CurrentAllowsShift(m_context, m_config.interlocks)) {
    return;
  }
  m_target = gear;
  m_phase = Phase::kTorqueCut;
  m_phaseTime = 0_s;
}

double DiscreteTransmission::GetEffectiveRatio() const {
  return m_config.gearRatios[m_gear];
}

double DiscreteTransmission::GetRatioSetpoint() const {
  return m_config.gearRatios[m_target];
}

ShiftState DiscreteTransmission::GetShiftState() const {
  if (!m_inputs.connected || m_lockout > 0_s) {
    return ShiftState::kFault;
  }
  if (m_phase == Phase::kEngaged) {
    return ShiftState::kEngaged;
  }
  return m_target == m_gear ? ShiftState::kNeutral : ShiftState::kShifting;
}

DriveCommand DiscreteTransmission::GetDriveCommand() const {
  if (m_phase == Phase::kTorqueCut) {
    return {DriveMode::kNeutral, GetEffectiveRatio()};
  }
  if (m_phase == Phase::kEngaging) {
    return {DriveMode::kRevMatch, GetRatioSetpoint()};
  }
  if (m_phase == Phase::kVerifying) {
    // Drive through the new gear: if it isn't in, the motor runs away.
    return {DriveMode::kTrack, GetRatioSetpoint()};
  }
  return {DriveMode::kTrack, GetEffectiveRatio()};
}

void DiscreteTransmission::Stop() { m_io->Stop(); }

void DiscreteTransmission::InitSendable(wpi::SendableBuilder& builder) {
  Transmission::InitSendable(builder);
  builder.AddIntegerProperty("Gear", [this] { return m_gear; }, nullptr);
  builder.AddIntegerProperty(
      "Target Gear", [this] { return m_target; }, nullptr);
  builder.AddIntegerProperty(
      "Fault Count", [this] { return m_faultCount; }, nullptr);
  builder.AddDoubleProperty(
      "Actuator Position", [this] { return m_inputs.actuatorPosition; },
      nullptr);
}

}  // namespace gaitlib
