// Copyright (c) 2026 Quantum Wind
// SPDX-License-Identifier: BSD-3-Clause

#include "BenchConstants.h"

#include <algorithm>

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
  return {kServoChannel, kServoStartPulse, kServoEndPulse};
}

CVTTransmissionConfig CVTConfig() {
  CVTTransmissionConfig config{/*minRatio=*/2.56, /*maxRatio=*/7.3,
                               kMaxInputMotorSpeed};
  // The servo has no ratio sensor: the two motors' encoders measure it.
  config.feedback = ShiftFeedback::kEncoderEstimate;
  // The estimate swung by about 0.4 either side on 2026-12-01, which flipped
  // the shift state about 20 times a second. Smooth it, and give the state
  // hysteresis. That noise is output speed ripple, so it grows with the
  // ratio: the tolerances were 0.05 and 0.15 when the bench assumed a 0.5-2.0
  // range, scaled here by the ratio at the middle of the range (1.25 then,
  // 4.93 now). Retune them from the CVT's own estimate.
  config.ratioFilterTimeConstant = 0.15_s;
  config.shiftingTolerance = 0.2;
  config.releaseTolerance = 0.6;
  config.engageTime = 0.25_s;
  return config;
}

hardware::CVTIOServoConfig CVTServoConfig() {
  // Ratio at servo positions across the travel: the lowest ratio at the
  // start (position 0, 0 deg), the highest at the end (position 1,
  // kServoTravel). Linear in between is a placeholder: measure the ratio at more
  // positions (the servo start / home / end autos, turning the input
  // by hand) and add them here.
  auto config = CVTConfig();
  return {Servo(), {{0.0, config.minRatio}, {1.0, config.maxRatio}}};
}

DiscreteTransmissionConfig TwoSpeedConfig() {
  // Low gear 6.24:1 (servo at kTwoSpeedLowGearAngle), high gear 3.6:1
  // (kTwoSpeedHighGearAngle).
  DiscreteTransmissionConfig config{/*gearRatios=*/{6.24, 3.6},
                                    kMaxInputMotorSpeed};
  config.feedback = ShiftFeedback::kEncoderEstimate;
  config.actuatorTravelTime = 0.2_s;
  config.verifyTime = 0.1_s;
  // Well under verifyTime, so the new gear is still checked in time.
  config.ratioFilterTimeConstant = 0.03_s;
  return config;
}

hardware::DiscreteIOServoConfig TwoSpeedServoConfig() {
  double low = kTwoSpeedLowGearAngle / kServoTravel;
  double high = kTwoSpeedHighGearAngle / kServoTravel;
  return {Servo(), /*gearPositions=*/{low, high}, /*positionTolerance=*/0.05};
}

double CVTRatioAtServoPosition(double position) {
  auto calibration = bench::CVTServoConfig().calibration;
  for (size_t i = 1; i < calibration.size(); ++i) {
    if (position <= calibration[i].position || i + 1 == calibration.size()) {
      const auto& a = calibration[i - 1];
      const auto& b = calibration[i];
      double t = std::clamp((position - a.position) / (b.position - a.position),
                            0.0, 1.0);
      return a.ratio + t * (b.ratio - a.ratio);
    }
  }
  return calibration.back().ratio;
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
  static_assert(kSweepRatioCount >= 2);
  std::vector<double> ratios;
  for (int i = 0; i < kSweepRatioCount; ++i) {
    ratios.push_back(config.maxRatio - i * (config.maxRatio - config.minRatio) /
                                           (kSweepRatioCount - 1));
  }
  return ratios;
}

std::vector<units::revolutions_per_minute_t> TractionSpeeds() {
  return {500_rpm, 800_rpm, 1100_rpm};
}

std::vector<units::revolutions_per_minute_t> SpinUpSpeeds() {
  return {300_rpm, 1500_rpm, 3000_rpm, 4500_rpm};
}

}  // namespace bench
