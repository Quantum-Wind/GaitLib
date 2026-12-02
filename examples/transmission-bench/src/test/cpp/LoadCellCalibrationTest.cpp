// Copyright (c) 2026 Quantum Wind
// SPDX-License-Identifier: BSD-3-Clause

#include <array>
#include <stdexcept>
#include <vector>

#include <gtest/gtest.h>

#include "BenchConstants.h"
#include "LoadCellCalibration.h"

TEST(LoadCellCalibrationTest, TwoPointsGiveTheirSlope) {
  std::array points{LoadCellCalibrationPoint{0_lbf, 100.0},
                    LoadCellCalibrationPoint{5_lbf, 600.0}};
  EXPECT_DOUBLE_EQ(FitLoadCellScale(points).value(), 0.01);
}

TEST(LoadCellCalibrationTest, IgnoresTheOffset) {
  std::array points{LoadCellCalibrationPoint{0_lbf, 1e6},
                    LoadCellCalibrationPoint{2_lbf, 1e6 - 400.0}};
  EXPECT_DOUBLE_EQ(FitLoadCellScale(points).value(), -0.005);
}

TEST(LoadCellCalibrationTest, FitsTheLeastSquaresSlope) {
  // Readings 0, 100, 200 at 0, 1.1, 1.9 lbf: slope = 1.9 / 200.
  std::vector<LoadCellCalibrationPoint> points{
      {0_lbf, 0.0}, {1.1_lbf, 100.0}, {1.9_lbf, 200.0}};
  EXPECT_NEAR(FitLoadCellScale(points).value(), 0.0095, 1e-12);
}

TEST(LoadCellCalibrationTest, RejectsTablesWithoutASlope) {
  std::vector<LoadCellCalibrationPoint> one{{0_lbf, 10.0}};
  EXPECT_THROW(FitLoadCellScale(one), std::invalid_argument);
  std::vector<LoadCellCalibrationPoint> flat{{0_lbf, 10.0}, {1_lbf, 10.0}};
  EXPECT_THROW(FitLoadCellScale(flat), std::invalid_argument);
}

TEST(LoadCellCalibrationTest, BenchTableReadsTheLoadAsPositive) {
  // The bench's own table: 2.212 lbf moved the reading down from the average
  // of the empty arm before and after (308668.0) to 249787.1.
  static_assert(bench::kLoadCellScale.value() < 0.0);
  EXPECT_NEAR(bench::kLoadCellScale.value() * (249787.1 - 308667.95), 2.212,
              0.001);
}
