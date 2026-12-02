// Copyright (c) 2026 Quantum Wind
// SPDX-License-Identifier: BSD-3-Clause

#include "gaitlib/hardware/DiscreteIOServo.h"

#include <cmath>
#include <stdexcept>

namespace gaitlib::hardware {

namespace {
const DiscreteIOServoConfig& Validate(const DiscreteIOServoConfig& config) {
  if (config.gearPositions.empty()) {
    throw std::invalid_argument{"DiscreteIOServo needs at least one gear"};
  }
  for (double position : config.gearPositions) {
    if (position < 0.0 || position > 1.0) {
      throw std::invalid_argument{"DiscreteIOServo positions must be in 0..1"};
    }
  }
  if (config.positionTolerance < 0.0) {
    throw std::invalid_argument{"DiscreteIOServo tolerance must be >= 0"};
  }
  return config;
}
}  // namespace

DiscreteIOServo::DiscreteIOServo(const DiscreteIOServoConfig& config)
    : m_gearPositions{Validate(config).gearPositions},
      m_tolerance{config.positionTolerance},
      m_servo{config.servo} {}

std::optional<int> DiscreteIOServo::GearAt(double position) const {
  for (int gear = 0; gear < static_cast<int>(m_gearPositions.size());
       ++gear) {
    if (std::abs(position - m_gearPositions[gear]) <= m_tolerance) {
      return gear;
    }
  }
  return std::nullopt;
}

void DiscreteIOServo::UpdateInputs(DiscreteIOInputs& inputs) {
  inputs.connected = m_servo.IsConnected();
  inputs.actuatorPosition = m_servo.GetPosition().value_or(0.0);
  auto measured = m_servo.GetMeasuredPosition();
  inputs.engagedGear = measured ? GearAt(*measured) : m_commandedGear;
}

void DiscreteIOServo::SetGear(int gear) {
  if (gear < 0 || gear >= static_cast<int>(m_gearPositions.size())) {
    throw std::out_of_range{"DiscreteIOServo has no such gear"};
  }
  m_commandedGear = gear;
  m_servo.SetPosition(m_gearPositions[gear]);
}

void DiscreteIOServo::Stop() { m_servo.Disable(); }

}  // namespace gaitlib::hardware
