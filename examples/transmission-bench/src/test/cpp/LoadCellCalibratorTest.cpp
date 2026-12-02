// Copyright (c) 2026 Quantum Wind
// SPDX-License-Identifier: BSD-3-Clause

#include <string>
#include <vector>

#include <gtest/gtest.h>

#include "LoadCellCalibrator.h"

namespace {
constexpr units::second_t kDt = 20_ms;

class LoadCellCalibratorTest : public testing::Test {
 protected:
  /** Feeds `seconds` of loops, alternating reading +/- `noise`. */
  void Feed(double reading, double seconds, double noise = 0.0,
            bool connected = true) {
    int loops = static_cast<int>(seconds / kDt.value() + 0.5);
    for (int i = 0; i < loops; ++i) {
      m_calibrator.Update(reading + (i % 2 == 0 ? noise : -noise), connected,
                          kDt);
    }
  }

  // 1 s inside 100 counts, and 1000 counts from the last point.
  LoadCellCalibrator m_calibrator{{2_lbf, 4_lbf}, {1_s, 100.0, 1000.0}};
};
}  // namespace

TEST_F(LoadCellCalibratorTest, RecordsTheEmptyArmThenEachWeight) {
  EXPECT_EQ(m_calibrator.GetStatus(), "Point 1 of 3: leave the arm empty");
  Feed(10000, 1.0, 10);
  ASSERT_EQ(m_calibrator.GetMeasurements().size(), 1u);
  EXPECT_DOUBLE_EQ(m_calibrator.GetMeasurements()[0].point.reading, 10000);
  EXPECT_DOUBLE_EQ(m_calibrator.GetMeasurements()[0].readingStdDev, 10);
  EXPECT_EQ(m_calibrator.GetMeasurements()[0].samples, 50);
  EXPECT_EQ(m_calibrator.GetStatus(), "Point 2 of 3: hang 2 lbf");

  Feed(7000, 1.0);
  Feed(3000, 1.0);
  ASSERT_TRUE(m_calibrator.IsDone());
  auto points = m_calibrator.GetPoints();
  ASSERT_EQ(points.size(), 3u);
  EXPECT_EQ(points[1].force, 2_lbf);
  EXPECT_DOUBLE_EQ(points[1].reading, 7000);
  EXPECT_EQ(points[2].force, 4_lbf);
  EXPECT_DOUBLE_EQ(points[2].reading, 3000);
  EXPECT_EQ(m_calibrator.GetStatus(), "Done: 3 points recorded");

  // Nothing changes once done.
  Feed(0, 2.0);
  EXPECT_EQ(m_calibrator.GetMeasurements().size(), 3u);
}

TEST_F(LoadCellCalibratorTest, WaitsForTheWeightToBeHung) {
  Feed(10000, 1.0);
  // Settled, but too close to the empty arm: not hung yet.
  Feed(10500, 2.0);
  EXPECT_EQ(m_calibrator.GetMeasurements().size(), 1u);
}

TEST_F(LoadCellCalibratorTest, WaitsForASwingingWeightToSettle) {
  Feed(10000, 1.0);
  Feed(7000, 2.0, 400);
  EXPECT_EQ(m_calibrator.GetMeasurements().size(), 1u);
  EXPECT_EQ(m_calibrator.GetStatus(),
            "Point 2 of 3: hang 2 lbf (settling, moving 800 counts)");
  // The swing has to leave the window before it counts as settled.
  Feed(7000, 0.5);
  EXPECT_EQ(m_calibrator.GetMeasurements().size(), 1u);
  Feed(7000, 0.5);
  ASSERT_EQ(m_calibrator.GetMeasurements().size(), 2u);
  EXPECT_DOUBLE_EQ(m_calibrator.GetMeasurements()[1].point.reading, 7000);
}

TEST_F(LoadCellCalibratorTest, RestartsTheWindowAfterADropout) {
  Feed(10000, 0.6);
  Feed(10000, 0.02, 0, false);
  EXPECT_EQ(m_calibrator.GetStatus(), "Load cell disconnected: waiting for it");
  Feed(10000, 0.6);
  EXPECT_TRUE(m_calibrator.GetMeasurements().empty());
  Feed(10000, 0.4);
  EXPECT_EQ(m_calibrator.GetMeasurements().size(), 1u);
}

TEST(ParseCalibrationWeightsTest, ReadsCommaOrSpaceSeparatedPounds) {
  auto weights = ParseCalibrationWeights("2.212, 4.424");
  ASSERT_TRUE(weights);
  ASSERT_EQ(weights->size(), 2u);
  EXPECT_DOUBLE_EQ((*weights)[0].value(), 2.212);
  EXPECT_DOUBLE_EQ((*weights)[1].value(), 4.424);
  auto spaced = ParseCalibrationWeights(" 1 -2\t3,");
  ASSERT_TRUE(spaced);
  EXPECT_EQ(spaced->size(), 3u);
  EXPECT_DOUBLE_EQ((*spaced)[1].value(), -2.0);
}

TEST(ParseCalibrationWeightsTest, RejectsEmptyZeroAndText) {
  for (std::string text : {"", " , ", "abc", "2.2x", "0", "1, 0", "inf"}) {
    EXPECT_FALSE(ParseCalibrationWeights(text)) << text;
  }
}
