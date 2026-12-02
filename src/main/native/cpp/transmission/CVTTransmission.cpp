// Copyright (c) 2026 Quantum Wind
// SPDX-License-Identifier: BSD-3-Clause

#include "gaitlib/transmission/CVTTransmission.h"

#include <algorithm>
#include <cmath>
#include <optional>
#include <stdexcept>
#include <utility>

#include <wpi/sendable/SendableBuilder.h>

namespace gaitlib {

CVTTransmission::CVTTransmission(const CVTTransmissionConfig& config,
                                 std::unique_ptr<CVTIO> io)
    : m_config{config},
      m_io{std::move(io)},
      m_ratio{config.maxRatio},
      m_setpoint{config.maxRatio},
      m_engagedSetpoint{config.maxRatio},
      m_estimateFilter{config.ratioFilterTimeConstant} {}

void CVTTransmission::Periodic(const TransmissionContext& context) {
  m_context = context;
  m_io->UpdateInputs(m_inputs);

  // Kept running with or without the sensor, so it's settled when needed.
  std::optional<double> filtered =
      m_estimateFilter.Calculate(context.estimatedRatio, context.dt);

  if (!m_inputs.connected) {
    m_ratio = ClampRatio(filtered.value_or(m_ratio));
    m_state = ShiftState::kFault;
    m_withinTime = 0_s;
    if (m_actuatorController) {
      m_actuatorController->Reset();
      m_io->Stop();
    }
    return;
  }
  if (m_config.feedback == ShiftFeedback::kSensor) {
    m_ratio = ClampRatio(m_inputs.ratio);
  } else if (filtered) {
    m_ratio = ClampRatio(*filtered);
  }
  UpdateState(context.dt);
  // Here rather than in RequestRatio() so the loop keeps running while an
  // interlock refuses new setpoints.
  if (m_actuatorController && m_actuatorLoopActive) {
    m_io->SetActuatorVoltage(
        m_actuatorController->Calculate(m_setpoint, m_ratio, context));
  }
}

void CVTTransmission::UpdateState(units::second_t dt) {
  double error = std::abs(m_setpoint - m_ratio);
  bool setpointMoved =
      std::abs(m_setpoint - m_engagedSetpoint) > m_config.shiftingTolerance;
  if (m_state == ShiftState::kEngaged && !setpointMoved &&
      error <= std::max(m_config.releaseTolerance, m_config.shiftingTolerance)) {
    return;  // Still engaged: inside the release band, same setpoint.
  }
  if (error > m_config.shiftingTolerance) {
    m_state = ShiftState::kShifting;
    m_withinTime = 0_s;
    return;
  }
  m_withinTime += dt;
  // Loop periods accumulate floating-point error; don't let that cost a loop.
  if (m_withinTime >= m_config.engageTime - 1e-9_s) {
    m_state = ShiftState::kEngaged;
    m_engagedSetpoint = m_setpoint;
  } else {
    m_state = ShiftState::kShifting;
  }
}

void CVTTransmission::RequestRatio(double ratio) {
  if (m_state == ShiftState::kFault ||
      !CurrentAllowsShift(m_context, m_config.interlocks)) {
    return;
  }
  double ceiling =
      MaxRatioBeforeOverRev(m_ratio, m_context, m_config.interlocks);
  m_setpoint = ClampRatio(std::min(ClampRatio(ratio), ceiling));
  m_actuatorLoopActive = true;
  if (!m_actuatorController) {
    m_io->SetRatio(m_setpoint);
  }
}

DriveCommand CVTTransmission::GetDriveCommand() const {
  return {DriveMode::kTrack, m_ratio};
}

void CVTTransmission::Stop() {
  m_actuatorLoopActive = false;
  if (m_actuatorController) {
    m_actuatorController->Reset();
  }
  m_io->Stop();
}

void CVTTransmission::SetActuatorController(
    std::unique_ptr<CVTActuatorController> controller) {
  if (controller && !m_io->SupportsActuatorVoltage()) {
    throw std::invalid_argument{
        "ratio controller outputs voltage, which this CVTIO can't take"};
  }
  m_actuatorController = std::move(controller);
  m_actuatorLoopActive = false;
  m_io->Stop();
}

void CVTTransmission::InitSendable(wpi::SendableBuilder& builder) {
  Transmission::InitSendable(builder);
  builder.AddDoubleProperty(
      "Actuator Position", [this] { return m_inputs.actuatorPosition; },
      nullptr);
}

}  // namespace gaitlib
