// Copyright (c) 2026 Quantum Wind
// SPDX-License-Identifier: BSD-3-Clause

#pragma once

#include <frc/geometry/Rotation2d.h>
#include <units/angular_velocity.h>

namespace gaitlib {

/** Everything GaitDrive reads from its gyro each loop. */
struct GyroIOInputs {
  /** False when the gyro is not responding. */
  bool connected = false;
  /** Robot heading, CCW positive. */
  frc::Rotation2d yaw;
  /** Yaw rate, CCW positive. */
  units::degrees_per_second_t yawVelocity = 0_deg_per_s;
};

/**
 * Gyro hardware for GaitDrive. The robot project implements this for its IMU
 * (gaitlib-phoenix6 ships a Pigeon 2 implementation).
 *
 * GaitDrive also runs without a gyro (pass nullptr, or report disconnected):
 * it then integrates heading from the module kinematics. That is what
 * simulation uses.
 */
class GyroIO {
 public:
  virtual ~GyroIO() = default;

  /** Refreshes the inputs from hardware. Called once per loop. */
  virtual void UpdateInputs(GyroIOInputs& inputs) = 0;
};

}  // namespace gaitlib
