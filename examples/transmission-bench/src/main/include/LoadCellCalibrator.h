// Copyright (c) 2026 Quantum Wind
// SPDX-License-Identifier: BSD-3-Clause

#pragma once

#include <deque>
#include <optional>
#include <string>
#include <string_view>
#include <vector>

#include <units/force.h>
#include <units/time.h>

#include "LoadCellCalibration.h"

/** When the calibrator counts the reading as settled on a new weight. */
struct LoadCellCalibratorSettings {
  /** The reading must stay inside steadyBand for this long... */
  units::second_t steadyTime;
  /** ...varying by no more than this, in counts (max - min). */
  double steadyBand;
  /**
   * A settled reading counts as the next weight only once it is this far, in
   * counts, from the last recorded one. That ignores a weight that hasn't
   * been hung yet.
   */
  double minStep;
};

/** One recorded calibration point and how steady its reading was. */
struct LoadCellCalibrationMeasurement {
  LoadCellCalibrationPoint point;
  /** Standard deviation of the reading over the window, in counts. */
  double readingStdDev;
  /** Loops averaged. */
  int samples;
};

/**
 * Finds calibration points without anyone pressing a button per weight. The
 * empty arm comes first, then each weight in order. For each one it waits
 * for the reading to settle (steadyTime inside steadyBand). For a weight, the
 * settled reading must also have moved at least minStep from the previous
 * point. Then it records the window's average. Hanging, swinging and the
 * hand that hangs the weight never settle, so they're skipped.
 */
class LoadCellCalibrator {
 public:
  /** Calibrates against `weights` (the forces after the empty arm). */
  LoadCellCalibrator(std::vector<units::force::pound_t> weights,
                     const LoadCellCalibratorSettings& settings);

  /** Advances one loop with the cell's latest reading. */
  void Update(double reading, bool connected, units::second_t dt);

  /** Whether every point is recorded. */
  bool IsDone() const { return m_measurements.size() == m_forces.size(); }

  /** Points recorded so far, the empty arm first. */
  const std::vector<LoadCellCalibrationMeasurement>& GetMeasurements() const {
    return m_measurements;
  }

  /** The recorded points without their statistics, for FitLoadCellScale(). */
  std::vector<LoadCellCalibrationPoint> GetPoints() const;

  /** What the operator should do now, for the dashboard. */
  std::string GetStatus() const;

 private:
  struct Sample {
    double reading;
    units::second_t dt;
  };

  /** Mean, std dev and range of the window, if it spans steadyTime. */
  struct WindowStats {
    double mean;
    double stdDev;
    double range;
  };
  std::optional<WindowStats> GetWindowStats() const;

  /** Empty arm (0 lbf) then each weight. */
  std::vector<units::force::pound_t> m_forces;
  LoadCellCalibratorSettings m_settings;
  std::deque<Sample> m_window;
  units::second_t m_windowTime = 0_s;
  std::vector<LoadCellCalibrationMeasurement> m_measurements;
  bool m_connected = true;
};

/**
 * The weights typed on the dashboard: numbers in lbf, separated by commas or
 * spaces ("2.212, 4.424"). Nothing for an empty list, text that isn't a
 * number, or a 0 (the empty arm is always the first point).
 */
std::optional<std::vector<units::force::pound_t>> ParseCalibrationWeights(
    std::string_view text);
