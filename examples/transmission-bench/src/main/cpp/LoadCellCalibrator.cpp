// Copyright (c) 2026 Quantum Wind
// SPDX-License-Identifier: BSD-3-Clause

#include "LoadCellCalibrator.h"

#include <algorithm>
#include <charconv>
#include <cmath>
#include <utility>

#include <fmt/format.h>

LoadCellCalibrator::LoadCellCalibrator(
    std::vector<units::force::pound_t> weights,
    const LoadCellCalibratorSettings& settings)
    : m_settings{settings} {
  m_forces.push_back(0_lbf);
  m_forces.insert(m_forces.end(), weights.begin(), weights.end());
}

void LoadCellCalibrator::Update(double reading, bool connected,
                                units::second_t dt) {
  m_connected = connected;
  if (IsDone()) {
    return;
  }
  if (!connected) {
    // A gap would hide a change: start the window again.
    m_window.clear();
    m_windowTime = 0_s;
    return;
  }
  m_window.push_back({reading, dt});
  m_windowTime += dt;
  // Keep just enough samples to span steadyTime.
  while (m_window.size() > 1 &&
         m_windowTime - m_window.front().dt >= m_settings.steadyTime) {
    m_windowTime -= m_window.front().dt;
    m_window.pop_front();
  }

  auto stats = GetWindowStats();
  if (!stats || stats->range > m_settings.steadyBand) {
    return;
  }
  if (!m_measurements.empty() &&
      std::abs(stats->mean - m_measurements.back().point.reading) <
          m_settings.minStep) {
    return;  // still the previous weight
  }
  m_measurements.push_back({{m_forces[m_measurements.size()], stats->mean},
                            stats->stdDev,
                            static_cast<int>(m_window.size())});
  m_window.clear();
  m_windowTime = 0_s;
}

std::optional<LoadCellCalibrator::WindowStats>
LoadCellCalibrator::GetWindowStats() const {
  if (m_window.empty() || m_windowTime < m_settings.steadyTime - 1e-9_s) {
    return std::nullopt;
  }
  double sum = 0.0;
  double low = m_window.front().reading;
  double high = low;
  for (const auto& sample : m_window) {
    sum += sample.reading;
    low = std::min(low, sample.reading);
    high = std::max(high, sample.reading);
  }
  double mean = sum / static_cast<double>(m_window.size());
  double squares = 0.0;
  for (const auto& sample : m_window) {
    squares += (sample.reading - mean) * (sample.reading - mean);
  }
  return WindowStats{mean,
                     std::sqrt(squares / static_cast<double>(m_window.size())),
                     high - low};
}

std::vector<LoadCellCalibrationPoint> LoadCellCalibrator::GetPoints() const {
  std::vector<LoadCellCalibrationPoint> points;
  for (const auto& measurement : m_measurements) {
    points.push_back(measurement.point);
  }
  return points;
}

std::string LoadCellCalibrator::GetStatus() const {
  if (IsDone()) {
    return fmt::format("Done: {} points recorded", m_measurements.size());
  }
  if (!m_connected) {
    return "Load cell disconnected: waiting for it";
  }
  size_t index = m_measurements.size();
  std::string step =
      index == 0 ? "leave the arm empty"
                 : fmt::format("hang {:g} lbf", m_forces[index].value());
  std::string prefix =
      fmt::format("Point {} of {}: {}", index + 1, m_forces.size(), step);
  auto stats = GetWindowStats();
  if (stats && stats->range > m_settings.steadyBand) {
    return fmt::format("{} (settling, moving {:.0f} counts)", prefix,
                       stats->range);
  }
  return prefix;
}

std::optional<std::vector<units::force::pound_t>> ParseCalibrationWeights(
    std::string_view text) {
  std::vector<units::force::pound_t> weights;
  size_t i = 0;
  while (i < text.size()) {
    if (text[i] == ',' || text[i] == ' ' || text[i] == '\t') {
      ++i;
      continue;
    }
    size_t end = text.find_first_of(", \t", i);
    std::string_view token = text.substr(i, end - i);
    double value = 0.0;
    auto [ptr, error] =
        std::from_chars(token.data(), token.data() + token.size(), value);
    if (error != std::errc{} || ptr != token.data() + token.size() ||
        value == 0.0 || !std::isfinite(value)) {
      return std::nullopt;
    }
    weights.push_back(units::force::pound_t{value});
    i = end == std::string_view::npos ? text.size() : end;
  }
  if (weights.empty()) {
    return std::nullopt;
  }
  return weights;
}
