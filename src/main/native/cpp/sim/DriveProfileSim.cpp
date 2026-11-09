// Copyright (c) 2026 Quantum Wind
// SPDX-License-Identifier: BSD-3-Clause

#include "gaitlib/sim/DriveProfileSim.h"

#include <cmath>

#include <units/math.h>

namespace gaitlib::sim {

DriveProfileResult RunDriveProfile(
    GaitModule& module, const std::vector<DriveProfileSegment>& profile,
    const DriveProfileConfig& config) {
  const auto dt = module.GetConfig().loopPeriod;
  DriveProfileResult result;
  decltype(units::math::pow<2>(0_fps)) squaredErrorSum{0};

  module.Periodic();
  double lastRatio = module.GetRatio();
  int loop = 0;
  for (const auto& segment : profile) {
    const frc::SwerveModuleState command{segment.speed, frc::Rotation2d{}};
    // Count loops rather than summing dt, which drifts.
    const double loops = segment.duration / dt;
    const int segmentLoops = static_cast<int>(std::round(loops));
    for (int i = 0; i < segmentLoops; ++i) {
      module.SetDesiredState(command);
      module.Periodic();
      ++loop;

      auto speed = module.GetState().speed;
      squaredErrorSum += units::math::pow<2>(speed - segment.speed);
      double ratio = module.GetRatio();
      result.ratioTravel += std::abs(ratio - lastRatio);
      lastRatio = ratio;

      const auto& meter = module.GetEnergyMeter();
      result.energy = meter.GetEnergy() * config.moduleCount;
      result.peakCurrent = meter.GetPeakCurrent();
      result.distance = module.GetPosition().distance;
      if (config.recordTrace) {
        result.trace.push_back({dt * loop, result.distance, speed,
                                segment.speed, ratio,
                                module.GetInputs().driveCurrent,
                                result.energy});
      }
    }
  }
  result.time = dt * loop;
  if (loop > 0) {
    result.rmsSpeedError = units::math::sqrt(squaredErrorSum / loop);
  }
  module.Stop();
  return result;
  // `result` is returned in place, so the only code on the closing brace is
  // exception-unwinding cleanup (excluded like throw branches in gcovr.cfg).
}  // GCOVR_EXCL_LINE

std::vector<DriveProfileSegment> MatchCycleProfile(
    units::feet_per_second_t maxSpeed, int cycles) {
  const std::vector<DriveProfileSegment> cycle{
      {1.5_s, maxSpeed},          // sprint out
      {1_s, 0.6 * maxSpeed},      // cruise
      {0.5_s, 0_fps},             // stop
      {1.5_s, -maxSpeed},         // sprint back
      {1_s, -0.15 * maxSpeed},    // creep in to score
      {0.5_s, 0_fps},             // stop
  };
  std::vector<DriveProfileSegment> profile;
  for (int i = 0; i < cycles; ++i) {
    profile.insert(profile.end(), cycle.begin(), cycle.end());
  }
  return profile;
}

}  // namespace gaitlib::sim
