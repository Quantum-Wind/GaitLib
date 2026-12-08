// Copyright (c) 2026 Quantum Wind
// SPDX-License-Identifier: BSD-3-Clause

#include "gaitlib/sim/DriveCycleSim.h"

#include <cmath>

#include <units/math.h>

namespace gaitlib::sim {

DriveCycleResult RunDriveCycle(GaitModule& module,
                               const DriveCycleConfig& cycle) {
  const auto dt = module.GetConfig().loopPeriod;
  const frc::SwerveModuleState fullThrottle{module.GetConfig().maxWheelSpeed,
                                            frc::Rotation2d{}};
  DriveCycleResult result;

  // Count loops rather than summing dt, which drifts.
  const double loops = cycle.timeout / dt;
  const int maxLoops = static_cast<int>(std::round(loops));

  module.Periodic();
  for (int loop = 1; loop <= maxLoops; ++loop) {
    module.SetDesiredState(fullThrottle);
    module.Periodic();
    result.time = dt * loop;

    const auto& meter = module.GetEnergyMeter();
    auto speed = module.GetState().speed;
    auto distance = module.GetPosition().distance;
    result.energy = meter.GetEnergy() * cycle.moduleCount;
    result.peakCurrent = meter.GetPeakCurrent();
    result.peakSpeed = units::math::max(result.peakSpeed, speed);
    if (cycle.recordTrace) {
      result.trace.push_back({result.time, distance, speed, fullThrottle.speed,
                              module.GetRatio(),
                              module.GetInputs().driveCurrent, result.energy});
    }
    result.completed = distance >= cycle.distance;
    if (result.completed) {
      break;
    }
  }
  module.Stop();
  return result;
  // `result` is returned in place, so the only code on the closing brace is
  // exception-unwinding cleanup (excluded like throw branches in gcovr.cfg).
}  // GCOVR_EXCL_LINE

pound_square_foot_t RobotInertiaPerWheel(units::pound_t mass, int modules,
                                         units::inch_t wheelRadius) {
  return mass / modules * wheelRadius * wheelRadius;
}

GaitModuleConfig Mk5nR3Config() {
  GaitModuleConfig config;
  config.wheelRadius = 2_in;
  config.fixedReduction = 5.27;
  config.maxWheelSpeed = 19.69_fps;
  return config;
}

GaitModuleConfig Mk5nR1Config() {
  GaitModuleConfig config = Mk5nR3Config();
  config.fixedReduction = 7.03;
  config.maxWheelSpeed = Mk5nR3Config().maxWheelSpeed * 5.27 / 7.03;
  return config;
}

}  // namespace gaitlib::sim
