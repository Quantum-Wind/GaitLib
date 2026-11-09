// Copyright (c) 2026 Quantum Wind
// SPDX-License-Identifier: BSD-3-Clause

#pragma once

#include <ctre/phoenix6/CANBus.hpp>
#include <ctre/phoenix6/Pigeon2.hpp>

#include "gaitlib/drive/GyroIO.h"

namespace gaitlib::phoenix6 {

/** GyroIO for a CTRE Pigeon 2 mounted flat (yaw about the field's Z axis). */
class GyroIOPigeon2 : public GyroIO {
 public:
  /** The Pigeon 2 with CAN ID `deviceId` on `canBus`. */
  explicit GyroIOPigeon2(int deviceId, ctre::phoenix6::CANBus canBus = {});

  void UpdateInputs(GyroIOInputs& inputs) override;

  /** The device, for extra configuration or simulation. */
  ctre::phoenix6::hardware::Pigeon2& GetPigeon() { return m_pigeon; }

 private:
  ctre::phoenix6::hardware::Pigeon2 m_pigeon;
  ctre::phoenix6::StatusSignal<units::degree_t>& m_yaw;
  ctre::phoenix6::StatusSignal<units::degrees_per_second_t>& m_yawVelocity;
};

}  // namespace gaitlib::phoenix6
