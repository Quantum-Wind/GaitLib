// Copyright (c) 2026 Quantum Wind
// SPDX-License-Identifier: BSD-3-Clause

#include "gaitlib/phoenix6/GyroIOPigeon2.h"

#include <ctre/phoenix6/StatusSignal.hpp>

namespace gaitlib::phoenix6 {

GyroIOPigeon2::GyroIOPigeon2(int deviceId, ctre::phoenix6::CANBus canBus)
    : m_pigeon{deviceId, canBus},
      m_yaw{m_pigeon.GetYaw(false)},
      m_yawVelocity{m_pigeon.GetAngularVelocityZWorld(false)} {}

void GyroIOPigeon2::UpdateInputs(GyroIOInputs& inputs) {
  auto status =
      ctre::phoenix6::BaseStatusSignal::RefreshAll(m_yaw, m_yawVelocity);
  inputs.connected = status.IsOK();
  inputs.yaw = frc::Rotation2d{m_yaw.GetValue()};
  inputs.yawVelocity = m_yawVelocity.GetValue();
}

}  // namespace gaitlib::phoenix6
