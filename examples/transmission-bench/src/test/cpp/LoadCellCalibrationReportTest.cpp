// Copyright (c) 2026 Quantum Wind
// SPDX-License-Identifier: BSD-3-Clause

#include <filesystem>
#include <fstream>
#include <string>
#include <vector>

#include <gtest/gtest.h>

#include "LoadCellCalibrationReport.h"

namespace {
std::vector<LoadCellCalibrationMeasurement> Linear() {
  return {{{0_lbf, 1000.0}, 1.5, 50},
          {{2_lbf, 600.0}, 2.0, 50},
          {{4.5_lbf, 100.0}, 2.5, 50}};
}

std::vector<std::string> ReadLines(const std::filesystem::path& path) {
  std::ifstream file{path};
  std::vector<std::string> lines;
  for (std::string line; std::getline(file, line);) {
    lines.push_back(line);
  }
  return lines;
}
}  // namespace

TEST(LoadCellCalibrationReportTest, FitsAndFormatsTheTableEntries) {
  LoadCellCalibrationReport report{Linear()};
  EXPECT_NEAR(report.GetScale().value(), -0.005, 1e-12);
  EXPECT_EQ(report.FormatCode(),
            (std::vector<std::string>{
                "LoadCellCalibrationPoint{0_lbf, 1000.0},",
                "LoadCellCalibrationPoint{2_lbf, 600.0},",
                "LoadCellCalibrationPoint{4.5_lbf, 100.0},"}));
}

TEST(LoadCellCalibrationReportTest, WritesACsvRowPerPoint) {
  auto directory = std::filesystem::temp_directory_path() /
                   "gaitlib-bench-calibration-test";
  std::filesystem::remove_all(directory);
  auto path = directory / "nested" / "calibration.csv";

  ASSERT_TRUE(LoadCellCalibrationReport{Linear()}.Write(path));
  auto lines = ReadLines(path);
  ASSERT_EQ(lines.size(), 4u);
  EXPECT_EQ(lines[0],
            "force (lbf),reading (counts),reading std dev (counts),samples,"
            "fit error (lbf),scale (lbf per count)");
  EXPECT_EQ(lines[2], "2,600.0,2.0,50,0.00000,-0.005");
  std::filesystem::remove_all(directory);
}

TEST(LoadCellCalibrationReportTest, ReportsAFileItCantWrite) {
  auto blocker = std::filesystem::temp_directory_path() /
                 "gaitlib-bench-calibration-blocker";
  std::ofstream{blocker} << "a file, not a directory";
  EXPECT_FALSE(LoadCellCalibrationReport{Linear()}.Write(blocker / "x.csv"));
  std::filesystem::remove(blocker);
}
