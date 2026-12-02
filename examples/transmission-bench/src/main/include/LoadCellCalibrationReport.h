// Copyright (c) 2026 Quantum Wind
// SPDX-License-Identifier: BSD-3-Clause

#pragma once

#include <filesystem>
#include <span>
#include <string>
#include <vector>

#include "LoadCellCalibrator.h"

/**
 * The finished calibration in three forms: a CSV file, the
 * kLoadCellCalibration entries to paste into BenchConstants.h, and the
 * fitted scale. Needs at least two points at different readings.
 */
class LoadCellCalibrationReport {
 public:
  explicit LoadCellCalibrationReport(
      std::span<const LoadCellCalibrationMeasurement> measurements);

  /** Least-squares force per count over every point. */
  pounds_per_count_t GetScale() const { return m_scale; }

  /**
   * One kLoadCellCalibration entry per point:
   * "LoadCellCalibrationPoint{2.212_lbf, 198724.1},".
   */
  std::vector<std::string> FormatCode() const;

  /**
   * Writes the CSV (force, reading, its std dev, samples, the point's fit
   * error, the scale). Returns false if the file can't be written.
   */
  bool Write(const std::filesystem::path& path) const;

 private:
  std::vector<LoadCellCalibrationMeasurement> m_measurements;
  pounds_per_count_t m_scale;
  double m_meanReading = 0.0;
  units::force::pound_t m_meanForce = 0_lbf;
};
