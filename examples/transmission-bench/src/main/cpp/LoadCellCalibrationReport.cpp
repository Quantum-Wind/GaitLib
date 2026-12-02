// Copyright (c) 2026 Quantum Wind
// SPDX-License-Identifier: BSD-3-Clause

#include "LoadCellCalibrationReport.h"

#include <cmath>
#include <fstream>
#include <system_error>

#include <fmt/format.h>

namespace {
std::vector<LoadCellCalibrationPoint> Points(
    std::span<const LoadCellCalibrationMeasurement> measurements) {
  std::vector<LoadCellCalibrationPoint> points;
  for (const auto& measurement : measurements) {
    points.push_back(measurement.point);
  }
  return points;
}
}  // namespace

LoadCellCalibrationReport::LoadCellCalibrationReport(
    std::span<const LoadCellCalibrationMeasurement> measurements)
    : m_measurements{measurements.begin(), measurements.end()},
      m_scale{FitLoadCellScale(Points(measurements))} {
  for (const auto& measurement : m_measurements) {
    m_meanReading += measurement.point.reading;
    m_meanForce += measurement.point.force;
  }
  m_meanReading /= static_cast<double>(m_measurements.size());
  m_meanForce /= static_cast<double>(m_measurements.size());
}

std::vector<std::string> LoadCellCalibrationReport::FormatCode() const {
  std::vector<std::string> lines;
  for (const auto& measurement : m_measurements) {
    lines.push_back(fmt::format("LoadCellCalibrationPoint{{{:g}_lbf, {:.1f}}},",
                                measurement.point.force.value(),
                                measurement.point.reading));
  }
  return lines;
}

bool LoadCellCalibrationReport::Write(const std::filesystem::path& path) const {
  std::error_code error;
  std::filesystem::create_directories(path.parent_path(), error);
  std::ofstream file{path};
  if (!file) {
    return false;
  }
  file << "force (lbf),reading (counts),reading std dev (counts),samples,"
          "fit error (lbf),scale (lbf per count)\n";
  for (const auto& measurement : m_measurements) {
    // How far the fitted line misses this point: a sign of non-linearity.
    units::force::pound_t fitted =
        m_meanForce + (measurement.point.reading - m_meanReading) * m_scale;
    // Rounded to the printed precision, so a rounding error isn't "-0.00000".
    double error =
        std::round((fitted - measurement.point.force).value() * 1e5) / 1e5 +
        0.0;
    file << fmt::format("{:g},{:.1f},{:.1f},{},{:.5f},{:.6g}\n",
                        measurement.point.force.value(),
                        measurement.point.reading, measurement.readingStdDev,
                        measurement.samples,
                        error,
                        m_scale.value());
  }
  return static_cast<bool>(file);
}
