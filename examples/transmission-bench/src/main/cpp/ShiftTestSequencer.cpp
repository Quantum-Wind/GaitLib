// Copyright (c) 2026 Quantum Wind
// SPDX-License-Identifier: BSD-3-Clause

#include "ShiftTestSequencer.h"

#include <stdexcept>

#include <fmt/format.h>

namespace {

/** The input is back once it reaches this fraction of its old speed. */
constexpr double kRecoveredFraction = 0.95;

}  // namespace

std::string_view ShiftTestStepName(ShiftTestStep step) {
  switch (step) {
    case ShiftTestStep::kHome:
      return "Homing servo";
    case ShiftTestStep::kLowGear:
      return "Low gear";
    case ShiftTestStep::kUpshift:
      return "Upshift";
    case ShiftTestStep::kHighGear:
      return "High gear";
    case ShiftTestStep::kDownshift:
      return "Downshift";
    case ShiftTestStep::kLowGearAgain:
      return "Low gear again";
    case ShiftTestStep::kDone:
      break;
  }
  return "Done";
}

ShiftTestSequencer::ShiftTestSequencer(const ShiftTestConfig& config)
    : m_config{config} {
  if (config.holdTime <= 0_s || config.torqueCutTime <= 0_s ||
      config.homeTime <= 0_s) {
    throw std::invalid_argument{
        "ShiftTestSequencer: holdTime, torqueCutTime and homeTime must be "
        "> 0"};
  }
}

int ShiftTestSequencer::GearIndex(ShiftTestStep step) {
  switch (step) {
    case ShiftTestStep::kLowGear:
      return 0;
    case ShiftTestStep::kHighGear:
      return 1;
    case ShiftTestStep::kLowGearAgain:
      return 2;
    default:
      return -1;
  }
}

units::second_t ShiftTestSequencer::StepLength(ShiftTestStep step) const {
  if (step == ShiftTestStep::kHome) {
    return m_config.homeTime;
  }
  return GearIndex(step) >= 0 ? m_config.holdTime : m_config.torqueCutTime;
}

double ShiftTestSequencer::PositionFor(ShiftTestStep step) const {
  // The servo heads for the new gear as soon as its torque cut starts.
  return step == ShiftTestStep::kUpshift || step == ShiftTestStep::kHighGear
             ? m_config.highGearPosition
             : m_config.lowGearPosition;
}

ShiftTestCommand ShiftTestSequencer::Update(
    units::second_t dt, units::revolutions_per_minute_t inputSpeed,
    units::ampere_t inputCurrent) {
  if (IsDone()) {
    return {m_config.lowGearPosition, std::nullopt};
  }
  m_stepTime += dt;

  int gear = GearIndex(m_step);
  if (gear >= 0) {
    // Back up to speed after the shift into this gear?
    if (gear > 0 && !m_recovery[gear]) {
      const auto& before = m_means[gear - 1];
      if (before.count > 0 &&
          inputSpeed.value() >= kRecoveredFraction * before.speed) {
        m_recovery[gear] = m_stepTime;
      }
    }
    if (m_stepTime >= m_config.holdTime / 2.0) {
      auto& mean = m_means[gear];
      mean.speed += (inputSpeed.value() - mean.speed) / (mean.count + 1);
      mean.current += (inputCurrent.value() - mean.current) / (mean.count + 1);
      ++mean.count;
    }
  }

  if (m_stepTime >= StepLength(m_step)) {
    m_step = static_cast<ShiftTestStep>(static_cast<int>(m_step) + 1);
    m_stepTime = 0_s;
    if (IsDone()) {
      return {m_config.lowGearPosition, std::nullopt};
    }
  }
  bool driving = GearIndex(m_step) >= 0;
  return {PositionFor(m_step),
          driving ? std::optional{m_config.inputVoltage} : std::nullopt};
}

std::optional<GearReading> ShiftTestSequencer::GetReading(
    ShiftTestStep step) const {
  int gear = GearIndex(step);
  if (gear < 0 || m_means[gear].count == 0) {
    return std::nullopt;
  }
  return GearReading{units::revolutions_per_minute_t{m_means[gear].speed},
                     units::ampere_t{m_means[gear].current}};
}

std::optional<units::second_t> ShiftTestSequencer::GetRecoveryTime(
    ShiftTestStep step) const {
  int gear = GearIndex(step);
  return gear > 0 ? m_recovery[gear] : std::nullopt;
}

std::string ShiftTestSequencer::FormatSummary() const {
  auto gear = [this](ShiftTestStep step) {
    auto reading = GetReading(step);
    std::string line =
        reading ? fmt::format("input {:.0f} rpm, {:.1f} A",
                              reading->speed.value(), reading->current.value())
                : std::string{"no reading"};
    std::string recovery;
    if (GearIndex(step) > 0) {
      auto time = GetRecoveryTime(step);
      recovery = time ? fmt::format(", back to speed {:.2f} s after the shift",
                                    time->value())
                      : std::string{", never back to speed"};
    }
    return fmt::format("  {}: {}{}\n", ShiftTestStepName(step), line,
                       recovery);
  };
  std::string summary = fmt::format(
      "Shift test: {:.2f} V, {:.2f} s in each gear, {:.2f} s torque cut, "
      "{:.2f} s homing\n",
      m_config.inputVoltage.value(), m_config.holdTime.value(),
      m_config.torqueCutTime.value(), m_config.homeTime.value());
  summary += gear(ShiftTestStep::kLowGear);
  summary += gear(ShiftTestStep::kHighGear);
  summary += gear(ShiftTestStep::kLowGearAgain);
  return summary;
}
