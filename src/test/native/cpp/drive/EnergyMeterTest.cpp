// Copyright (c) 2026 Quantum Wind
// SPDX-License-Identifier: BSD-3-Clause

#include <gtest/gtest.h>

#include "gaitlib/drive/EnergyMeter.h"

using namespace gaitlib;

TEST(EnergyMeterTest, IntegratesPower) {
  EnergyMeter meter;
  meter.Update(10_V, 5_A, 1_s);
  meter.Update(12_V, 2_A, 0.5_s);

  // Volt-amp-seconds and volt-amps, converted to ft-lbf and hp.
  EXPECT_NEAR(meter.GetEnergy().value(), 45.7289, 1e-3);
  EXPECT_NEAR(meter.GetPower().value(), 0.032185, 1e-5);
  EXPECT_NEAR(meter.GetPeakPower().value(), 0.067051, 1e-5);
  EXPECT_DOUBLE_EQ(meter.GetPeakCurrent().value(), 5.0);
}

TEST(EnergyMeterTest, RegenCountsAsConsumption) {
  EnergyMeter meter;
  meter.Update(-6_V, 4_A, 1_s);
  meter.Update(6_V, -8_A, 1_s);
  EXPECT_NEAR(meter.GetEnergy().value(), 53.1045, 1e-3);
  EXPECT_DOUBLE_EQ(meter.GetPeakCurrent().value(), 8.0);
}

TEST(EnergyMeterTest, ResetZeroes) {
  EnergyMeter meter;
  meter.Update(10_V, 5_A, 1_s);
  meter.Reset();
  EXPECT_DOUBLE_EQ(meter.GetEnergy().value(), 0.0);
  EXPECT_DOUBLE_EQ(meter.GetPower().value(), 0.0);
  EXPECT_DOUBLE_EQ(meter.GetPeakPower().value(), 0.0);
  EXPECT_DOUBLE_EQ(meter.GetPeakCurrent().value(), 0.0);
}
