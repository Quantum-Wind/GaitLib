// Copyright (c) 2026 Quantum Wind
// SPDX-License-Identifier: BSD-3-Clause

#include "gaitlib/hardware/CVTIOServo.h"

#include <algorithm>
#include <stdexcept>

namespace gaitlib::hardware {

namespace {
const std::vector<RatioCalibrationPoint>& Validate(
    const std::vector<RatioCalibrationPoint>& points) {
  if (points.size() < 2) {
    throw std::invalid_argument{"CVT calibration needs at least two points"};
  }
  if (points.front().position < 0.0 || points.back().position > 1.0) {
    throw std::invalid_argument{"CVT calibration positions must be in 0..1"};
  }
  bool increasing = points[1].ratio > points[0].ratio;
  for (size_t i = 1; i < points.size(); ++i) {
    bool positionUp = points[i].position > points[i - 1].position;
    bool ratioUp = points[i].ratio > points[i - 1].ratio;
    bool ratioDown = points[i].ratio < points[i - 1].ratio;
    if (!positionUp || !(increasing ? ratioUp : ratioDown)) {
      throw std::invalid_argument{
          "CVT calibration must be strictly monotonic in position and ratio"};
    }
  }
  return points;
}

/**
 * Linear interpolation of `ys` at `x` over `xs`, clamped to the ends. `xs`
 * must be strictly monotonic (either direction) and as long as `ys`.
 */
double Interpolate(const std::vector<double>& xs, const std::vector<double>& ys,
                   double x) {
  bool increasing = xs.back() > xs.front();
  size_t i = 1;
  while (i + 1 < xs.size() && (increasing ? x > xs[i] : x < xs[i])) {
    ++i;
  }
  double t = std::clamp((x - xs[i - 1]) / (xs[i] - xs[i - 1]), 0.0, 1.0);
  return ys[i - 1] + t * (ys[i] - ys[i - 1]);
}
}  // namespace

CVTIOServo::CVTIOServo(const CVTIOServoConfig& config)
    : m_servo{config.servo} {
  for (const auto& point : Validate(config.calibration)) {
    m_positions.push_back(point.position);
    m_ratios.push_back(point.ratio);
  }
}

double CVTIOServo::PositionToRatio(double position) const {
  return Interpolate(m_positions, m_ratios, position);
}

double CVTIOServo::RatioToPosition(double ratio) const {
  return Interpolate(m_ratios, m_positions, ratio);
}

void CVTIOServo::UpdateInputs(CVTIOInputs& inputs) {
  inputs.connected = m_servo.IsConnected();
  auto position = m_servo.GetPosition();
  if (position) {
    inputs.actuatorPosition = *position;
    inputs.ratio = PositionToRatio(*position);
  } else {
    double highest = std::max(m_ratios.front(), m_ratios.back());
    inputs.actuatorPosition = RatioToPosition(highest);
    inputs.ratio = highest;
  }
}

void CVTIOServo::SetRatio(double ratio) {
  m_servo.SetPosition(RatioToPosition(ratio));
}

void CVTIOServo::Stop() { m_servo.Disable(); }

}  // namespace gaitlib::hardware
