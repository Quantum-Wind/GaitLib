// Copyright (c) 2026 Quantum Wind
// SPDX-License-Identifier: BSD-3-Clause

#include "gaitlib/transmission/CVTTransmission.h"

#include <algorithm>
#include <cmath>
#include <stdexcept>
#include <utility>

#include <wpi/sendable/SendableBuilder.h>

namespace gaitlib {

CVTTransmission::CVTTransmission(const CVTTransmissionConfig& config,
                                 std::unique_ptr<CVTIO> io)
    : m_config{config},
      m_io{std::move(io)},
      m_ratio{config.maxRatio},
      m_setpoint{config.maxRatio} {}

void CVTTransmission::Periodic(const TransmissionContext& context) {
  m_context = context;
  m_io->UpdateInputs(m_inputs);

  if (!m_inputs.connected) {
    m_ratio = ClampRatio(context.estimatedRatio.value_or(m_ratio));
    m_state = ShiftState::kFault;
    if (m_actuatorController) {
      m_actuatorController->Reset();
      m_io->Stop();
    }
    return;
  }
  m_ratio = ClampRatio(m_inputs.ratio);
  m_state = std::abs(m_setpoint - m_ratio) > m_config.shiftingTolerance
                ? ShiftState::kShifting
                : ShiftState::kEngaged;
  // Here rather than in RequestRatio() so the loop keeps running while an
  // interlock refuses new setpoints.
  if (m_actuatorController && m_actuatorLoopActive) {
    m_io->SetActuatorVoltage(
        m_actuatorController->Calculate(m_setpoint, m_ratio, context));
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
