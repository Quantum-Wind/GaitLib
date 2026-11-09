// Copyright (c) 2026 Quantum Wind
// SPDX-License-Identifier: BSD-3-Clause

#pragma once

#include <frc/system/plant/DCMotor.h>
#include <units/current.h>
#include <units/mass.h>

#include "gaitlib/drive/GaitModuleConfig.h"

namespace gaitlib {

/**
 * The plant model-based policies plan with: one module's drive motor turning
 * the wheel through fixedReduction * ratio, pushing its share of the robot.
 */
struct DriveModel {
  /** A model of the robot's own hardware. */
  DriveModel(const GaitModuleConfig& module, const frc::DCMotor& motor,
             units::pound_t massPerModule, units::ampere_t currentLimit)
      : module{module},
        motor{motor},
        massPerModule{massPerModule},
        currentLimit{currentLimit} {}

  /** Module geometry. */
  GaitModuleConfig module;

  /** Drive motor model. */
  frc::DCMotor motor;

  /** Robot mass carried by one module. */
  units::pound_t massPerModule;

  /** Rolling resistance coefficient of the wheel on carpet. */
  double rollingResistance = 0.015;

  /** Drive stator current limit. */
  units::ampere_t currentLimit;
};

}  // namespace gaitlib
