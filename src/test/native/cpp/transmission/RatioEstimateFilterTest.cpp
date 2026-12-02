// Copyright (c) 2026 Quantum Wind
// SPDX-License-Identifier: BSD-3-Clause

#include <algorithm>
#include <cmath>
#include <optional>

#include <gtest/gtest.h>

#include "gaitlib/transmission/RatioEstimateFilter.h"

using namespace gaitlib;

TEST(RatioEstimateFilterTest, ZeroTimeConstantPassesThrough) {
  RatioEstimateFilter filter{0_s};
  EXPECT_DOUBLE_EQ(*filter.Calculate(2.0, 20_ms), 2.0);
  EXPECT_DOUBLE_EQ(*filter.Calculate(3.0, 20_ms), 3.0);
}

TEST(RatioEstimateFilterTest, FirstEstimateIsTakenAsItIs) {
  RatioEstimateFilter filter{0.1_s};
  EXPECT_DOUBLE_EQ(*filter.Calculate(2.0, 20_ms), 2.0);
}

TEST(RatioEstimateFilterTest, StepFollowsFirstOrderResponse) {
  RatioEstimateFilter filter{0.1_s};
  filter.Calculate(1.0, 20_ms);
  double value = 1.0;
  for (int i = 0; i < 5; ++i) {
    value = *filter.Calculate(2.0, 20_ms);
  }
  // 100 ms = one time constant: 63% of the way.
  EXPECT_NEAR(value, 2.0 - std::exp(-1.0), 1e-9);
}

TEST(RatioEstimateFilterTest, MissingEstimateRestartsTheFilter) {
  RatioEstimateFilter filter{0.1_s};
  filter.Calculate(1.0, 20_ms);
  EXPECT_FALSE(filter.Calculate(std::nullopt, 20_ms));
  EXPECT_DOUBLE_EQ(*filter.Calculate(3.0, 20_ms), 3.0);

  filter.Calculate(1.0, 20_ms);
  filter.Reset();
  EXPECT_DOUBLE_EQ(*filter.Calculate(2.5, 20_ms), 2.5);
}

TEST(RatioEstimateFilterTest, SmoothsNoise) {
  RatioEstimateFilter filter{0.2_s};
  filter.Calculate(3.0, 20_ms);
  double worst = 0.0;
  for (int i = 0; i < 200; ++i) {
    double noisy = 3.0 + (i % 2 == 0 ? 0.4 : -0.4);
    worst = std::max(worst, std::abs(*filter.Calculate(noisy, 20_ms) - 3.0));
  }
  EXPECT_LT(worst, 0.1);
}
