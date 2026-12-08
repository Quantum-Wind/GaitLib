// Copyright (c) 2026 Quantum Wind
// SPDX-License-Identifier: BSD-3-Clause

#include "gaitlib/hardware/ServoActuator.h"

#include <algorithm>
#include <stdexcept>

namespace gaitlib::hardware {

namespace {
const ServoConfig& Validate(const ServoConfig& config) {
  if (config.minPulse == config.maxPulse) {
    throw std::invalid_argument{"servo pulse range is empty"};
  }
  if (config.feedback &&
      config.feedback->readingAtMin == config.feedback->readingAtMax) {
    throw std::invalid_argument{"servo feedback reading range is empty"};
  }
  return config;
}
}  // namespace

ServoActuator::ServoActuator(const ServoConfig& config)
    : m_config{Validate(config)}, m_pwm{config.channel} {
  m_pwm.SetPeriodMultiplier(config.periodMultiplier);
  if (config.feedback) {
    int channel = config.feedback->channel;
    if (config.feedback->type == ServoFeedbackConfig::Type::kAnalog) {
      m_analog = std::make_unique<frc::AnalogInput>(channel);
    } else {
      m_dutyCycle = std::make_unique<frc::DutyCycleEncoder>(channel);
    }
  }
}

void ServoActuator::SetPosition(double position) {
  position = std::clamp(position, 0.0, 1.0);
  m_commanded = position;
  m_pwm.SetPulseTime(m_config.minPulse +
                     position * (m_config.maxPulse - m_config.minPulse));
}

void ServoActuator::Disable() { m_pwm.SetDisabled(); }

double ServoActuator::Reading() const {
  return m_analog ? m_analog->GetVoltage() : m_dutyCycle->Get();
}

std::optional<double> ServoActuator::GetMeasuredPosition() const {
  if (!m_config.feedback) {
    return std::nullopt;
  }
  const auto& feedback = *m_config.feedback;
  return (Reading() - feedback.readingAtMin) /
         (feedback.readingAtMax - feedback.readingAtMin);
}

std::optional<double> ServoActuator::GetPosition() const {
  return HasFeedback() ? GetMeasuredPosition() : m_commanded;
}

bool ServoActuator::IsConnected() const {
  if (!m_config.feedback) {
    return true;
  }
  if (m_dutyCycle && !m_dutyCycle->IsConnected()) {
    return false;
  }
  double position = *GetMeasuredPosition();
  double margin = m_config.feedback->outOfRangeMargin;
  return position >= -margin && position <= 1.0 + margin;
}

}  // namespace gaitlib::hardware
