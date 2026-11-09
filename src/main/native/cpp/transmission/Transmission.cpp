// Copyright (c) 2026 Quantum Wind
// SPDX-License-Identifier: BSD-3-Clause

#include "gaitlib/transmission/Transmission.h"

#include <algorithm>
#include <string>

#include <wpi/sendable/SendableBuilder.h>

namespace gaitlib {

std::string_view ToString(ShiftState state) {
  switch (state) {
    case ShiftState::kEngaged:
      return "Engaged";
    case ShiftState::kShifting:
      return "Shifting";
    case ShiftState::kNeutral:
      return "Neutral";
    case ShiftState::kFault:
      return "Fault";
  }
  return "Unknown";
}

double Transmission::ClampRatio(double ratio) const {
  return std::clamp(ratio, GetMinRatio(), GetMaxRatio());
}

void Transmission::InitSendable(wpi::SendableBuilder& builder) {
  builder.SetSmartDashboardType("GaitTransmission");
  builder.AddDoubleProperty(
      "Ratio", [this] { return GetEffectiveRatio(); }, nullptr);
  builder.AddDoubleProperty(
      "Ratio Setpoint", [this] { return GetRatioSetpoint(); }, nullptr);
  builder.AddStringProperty(
      "Shift State", [this] { return std::string{ToString(GetShiftState())}; },
      nullptr);
}

}  // namespace gaitlib
