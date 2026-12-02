// Copyright (c) 2026 Quantum Wind
// SPDX-License-Identifier: BSD-3-Clause

#include <gtest/gtest.h>

#include "EfficiencyMeter.h"

namespace {
/** Input at 3000 rpm and 2 ft-lb through a 2:1 reduction at `efficiency`. */
EfficiencySample Sample(double efficiency, units::volt_t volts = 6_V,
                        units::ampere_t amps = 50_A) {
  return {3000_rpm, 2_ftlb,   1500_rpm, 4_ftlb * efficiency,
          volts,    amps,     20_ms};
}
}  // namespace

TEST(EfficiencyMeterTest, EmptyWindowHasNothing) {
  EfficiencyMeter meter;
  auto result = meter.GetResult();
  EXPECT_EQ(result.samples, 0);
  EXPECT_FALSE(result.efficiency);
  EXPECT_FALSE(result.measuredRatio);
  EXPECT_FALSE(result.systemEfficiency);
}

TEST(EfficiencyMeterTest, AveragesPowersAndRatio) {
  EfficiencyMeter meter;
  for (int i = 0; i < 50; ++i) {
    meter.Add(Sample(0.9));
  }
  auto result = meter.GetResult();
  EXPECT_EQ(result.samples, 50);
  EXPECT_DOUBLE_EQ(meter.GetElapsed().value(), 1.0);
  ASSERT_TRUE(result.efficiency);
  EXPECT_NEAR(*result.efficiency, 0.9, 1e-9);
  ASSERT_TRUE(result.measuredRatio);
  EXPECT_NEAR(*result.measuredRatio, 2.0, 1e-9);
  // 2 ft-lb at 3000 rpm is 1.142 hp.
  EXPECT_NEAR(result.inputPower.value(), 1.1424, 1e-3);
  EXPECT_NEAR(result.outputPowerStdDev.value(), 0.0, 1e-9);
  // 300 W electrical.
  EXPECT_NEAR(result.electricalPower.value(), 0.40231, 1e-4);
  ASSERT_TRUE(result.systemEfficiency);
  EXPECT_NEAR(*result.systemEfficiency,
              result.outputPower.value() / 0.40231, 1e-3);
}

TEST(EfficiencyMeterTest, RatioOfMeansNotMeanOfRatios) {
  EfficiencyMeter meter;
  // One sample with almost no input power would dominate a mean of ratios.
  meter.Add({3000_rpm, 2_ftlb, 1500_rpm, 3.6_ftlb, 0_V, 0_A, 20_ms});
  meter.Add({3000_rpm, 0.001_ftlb, 1500_rpm, 0.5_ftlb, 0_V, 0_A, 20_ms});
  auto result = meter.GetResult();
  EXPECT_NEAR(*result.efficiency, (3.6 + 0.5) / 2 / ((2 + 0.001) / 2 * 2),
              1e-9);
  EXPECT_GT(result.outputPowerStdDev.value(), 0.0);
  EXPECT_FALSE(result.systemEfficiency);  // no electrical power
}

TEST(EfficiencyMeterTest, NothingWhileStopped) {
  EfficiencyMeter meter;
  meter.Add({0_rpm, 0_ftlb, 0_rpm, 0_ftlb, 0_V, 0_A, 20_ms});
  auto result = meter.GetResult();
  EXPECT_FALSE(result.efficiency);
  EXPECT_FALSE(result.measuredRatio);
}

TEST(EfficiencyMeterTest, ResetClearsTheWindow) {
  EfficiencyMeter meter;
  meter.Add(Sample(0.5));
  meter.Reset();
  meter.Add(Sample(0.8));
  EXPECT_EQ(meter.GetSampleCount(), 1);
  EXPECT_NEAR(*meter.GetResult().efficiency, 0.8, 1e-9);
}

TEST(EfficiencyMeterTest, SlipAgainstTheReferenceRatio) {
  EfficiencyMeter meter;
  // Input 1000 rpm, output 200 rpm: measured ratio 5 against a reference 4.
  meter.Add({1000_rpm, 1_ftlb, 200_rpm, 3_ftlb, 12_V, 10_A, 20_ms});
  EXPECT_FALSE(meter.GetResult().slip);
  EXPECT_NEAR(*meter.GetResult(4.0).slip, 0.2, 1e-9);

  EXPECT_FALSE(Slip(std::nullopt, 4.0));
  EXPECT_FALSE(Slip(5.0, std::nullopt));
  EXPECT_FALSE(Slip(0.0, 4.0));
  EXPECT_FALSE(Slip(5.0, -1.0));
  // An output running ahead of the reference is negative slip.
  EXPECT_NEAR(*Slip(4.0, 5.0), -0.25, 1e-9);
}
