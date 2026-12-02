// Copyright (c) 2026 Quantum Wind
// SPDX-License-Identifier: BSD-3-Clause

#include "BenchConstants.h"

using namespace gaitlib;

std::string_view MechanismName(Mechanism mechanism) {
  switch (mechanism) {
    case Mechanism::kCVT:
      return "CVT";
    case Mechanism::kTwoSpeed:
      return "Two-speed";
    case Mechanism::kFixed:
      break;
  }
  return "Fixed-ratio";
}

namespace bench {

namespace {
/** Input motor limit the shift interlocks protect. */
constexpr units::revolutions_per_minute_t kMaxInputMotorSpeed = 6000_rpm;
}  // namespace

hardware::ServoConfig Servo() {
  return {kServoChannel, kServoMinPulse, kServoMaxPulse};
}

CVTTransmissionConfig CVTConfig() {
  CVTTransmissionConfig config{/*minRatio=*/0.5, /*maxRatio=*/2.0,
                               kMaxInputMotorSpeed};
  // The servo has no ratio sensor: the two motors' encoders measure it.
  config.feedback = ShiftFeedback::kEncoderEstimate;
  // The estimate swung by about 0.4 either side on 2026-12-01, which flipped
  // the shift state about 20 times a second. Smooth it, and give the state
  // hysteresis.
  config.ratioFilterTimeConstant = 0.15_s;
  config.shiftingTolerance = 0.05;
  config.releaseTolerance = 0.15;
  config.engageTime = 0.25_s;
  return config;
}

hardware::CVTIOServoConfig CVTServoConfig() {
  // Ratio measured at servo positions across the travel.
  return {Servo(), {{0.0, 2.0}, {0.5, 1.1}, {1.0, 0.5}}};
}

DiscreteTransmissionConfig TwoSpeedConfig() {
  DiscreteTransmissionConfig config{/*gearRatios=*/{1.6, 0.9},
                                    kMaxInputMotorSpeed};
  config.feedback = ShiftFeedback::kEncoderEstimate;
  config.actuatorTravelTime = 0.2_s;
  config.verifyTime = 0.1_s;
  // Well under verifyTime, so the new gear is still checked in time.
  config.ratioFilterTimeConstant = 0.03_s;
  return config;
}

hardware::DiscreteIOServoConfig TwoSpeedServoConfig() {
  return {Servo(), /*gearPositions=*/{0.2, 0.8}, /*positionTolerance=*/0.05};
}

GaitModuleConfig EstimationConfig() {
  GaitModuleConfig config;
  config.fixedReduction = kInputCoupling;
  config.minRatioEstimationSpeed = kMinRatioEstimationSpeed;
  return config;
}

std::vector<double> SweepRatios(Mechanism mechanism) {
  if (mechanism == Mechanism::kFixed) {
    return {kFixedRatio};
  }
  if (mechanism == Mechanism::kTwoSpeed) {
    return TwoSpeedConfig().gearRatios;
  }
  auto config = CVTConfig();
  constexpr int kSteps = 4;
  std::vector<double> ratios;
  for (int i = 0; i <= kSteps; ++i) {
    ratios.push_back(config.maxRatio -
                     i * (config.maxRatio - config.minRatio) / kSteps);
  }
  return ratios;
}

std::vector<units::revolutions_per_minute_t> SweepInputSpeeds() {
  return {1500_rpm, 3000_rpm, 4500_rpm};
}

std::vector<units::torque::foot_pound_t> SweepLoadTorques() {
  // Within kMaxLoadTorque: a directly coupled Falcon holds about 0.85 ft-lb.
  // Points the input can't drive at a ratio are skipped (WhyUnreachable).
  return {0.25_ftlb, 0.5_ftlb, 0.75_ftlb};
}

std::vector<units::revolutions_per_minute_t> TractionSpeeds() {
  return {500_rpm, 800_rpm, 1100_rpm};
}

std::vector<units::revolutions_per_minute_t> SpinUpSpeeds() {
  return {300_rpm, 1500_rpm, 3000_rpm, 4500_rpm};
}

}  // namespace bench
