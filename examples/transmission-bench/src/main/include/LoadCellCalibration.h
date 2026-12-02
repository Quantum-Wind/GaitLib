// Copyright (c) 2026 Quantum Wind
// SPDX-License-Identifier: BSD-3-Clause

#pragma once

#include <span>
#include <stdexcept>

#include <units/force.h>

/**
 * Load cell calibration: pounds of force per raw count from the load cell's
 * microcontroller. Counts are dimensionless, so this is a force.
 */
using pounds_per_count_t = units::force::pound_t;

/** One calibration measurement: a known force on the cell and its reading. */
struct LoadCellCalibrationPoint {
  /** Force on the cell (0 for the empty arm). */
  units::force::pound_t force;
  /** Raw reading averaged with that force on, in counts. */
  double reading;
};

/**
 * Force per count that best fits `points`: the least-squares slope of force
 * against reading. The intercept is dropped, because the load cell is tared
 * at run time. Needs at least two points at different readings; in a
 * constant expression, a table that breaks that fails to compile.
 */
constexpr pounds_per_count_t FitLoadCellScale(
    std::span<const LoadCellCalibrationPoint> points) {
  if (points.size() < 2) {
    throw std::invalid_argument{"load cell calibration needs two points"};
  }
  double meanReading = 0.0;
  units::force::pound_t meanForce = 0_lbf;
  for (const auto& point : points) {
    meanReading += point.reading;
    meanForce += point.force;
  }
  meanReading /= static_cast<double>(points.size());
  meanForce /= static_cast<double>(points.size());

  units::force::pound_t covariance = 0_lbf;
  double variance = 0.0;
  for (const auto& point : points) {
    double dx = point.reading - meanReading;
    covariance += dx * (point.force - meanForce);
    variance += dx * dx;
  }
  if (variance == 0.0) {
    throw std::invalid_argument{
        "load cell calibration readings must not all be equal"};
  }
  return covariance / variance;
}
