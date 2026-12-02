// Copyright (c) 2026 Quantum Wind
// SPDX-License-Identifier: BSD-3-Clause

#pragma once

#include <filesystem>
#include <fstream>
#include <string>
#include <string_view>
#include <vector>

#include "EfficiencyMeter.h"
#include "SweepSequencer.h"

/**
 * Results of one sweep: a CSV file with a row per point, and a summary table
 * for the console.
 */
class SweepReport {
 public:
  /**
   * Starts `directory`/<mechanism>-<timestamp>.csv. If the file can't be
   * opened, rows are still kept for the summary.
   */
  SweepReport(std::string_view mechanism,
              const std::filesystem::path& directory);

  /** Records a finished point and, if it was measured, its averages. */
  void Add(const FinishedPoint& point, const EfficiencyResult& result);

  /** The summary table: one line per point. */
  std::string FormatTable() const;

  /** Where the CSV is written. */
  const std::filesystem::path& GetPath() const { return m_path; }

  /** Whether the CSV file is open. */
  bool IsOpen() const { return m_file.is_open(); }

 private:
  std::string m_mechanism;
  std::filesystem::path m_path;
  std::ofstream m_file;
  std::vector<std::string> m_lines;
};
