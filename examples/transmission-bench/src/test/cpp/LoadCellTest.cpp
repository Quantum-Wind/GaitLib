// Copyright (c) 2026 Quantum Wind
// SPDX-License-Identifier: BSD-3-Clause

#include <memory>

#include <gtest/gtest.h>

#include "LoadCell.h"
#include "LoadCellIOSim.h"

namespace {
class LoadCellTest : public testing::Test {
 protected:
  LoadCellTest() {
    auto io = std::make_unique<LoadCellIOSim>();
    m_io = io.get();
    m_cell = std::make_unique<LoadCell>(std::move(io), 6_in,
                                        pounds_per_count_t{0.01}, 1000.0);
  }

  void Read(double reading, bool connected = true) {
    m_io->SetReading(reading);
    m_io->SetConnected(connected);
    m_cell->Update();
  }

  LoadCellIOSim* m_io;
  std::unique_ptr<LoadCell> m_cell;
};
}  // namespace

TEST_F(LoadCellTest, TaresScalesAndConvertsToTorque) {
  Read(200);
  ASSERT_TRUE(m_cell->Tare());
  EXPECT_EQ(m_cell->GetTare(), 200.0);
  Read(400);
  EXPECT_DOUBLE_EQ(m_cell->GetForce().value(), 2.0);
  // 2 lbf on a 6 in arm.
  EXPECT_DOUBLE_EQ(m_cell->GetTorque().value(), 1.0);
}

TEST_F(LoadCellTest, CalibratesToAKnownForce) {
  Read(100);
  m_cell->Tare();
  EXPECT_FALSE(m_cell->Calibrate(5_lbf));
  Read(600);
  ASSERT_TRUE(m_cell->Calibrate(5_lbf));
  EXPECT_DOUBLE_EQ(m_cell->GetScale().value(), 0.01);
  EXPECT_DOUBLE_EQ(m_cell->GetForce().value(), 5.0);
}

TEST_F(LoadCellTest, TakesACalibrationFromARoutine) {
  m_cell->SetCalibration(1000, pounds_per_count_t{-0.005});
  Read(600);
  EXPECT_DOUBLE_EQ(m_cell->GetForce().value(), 2.0);
  EXPECT_EQ(m_cell->GetTare(), 1000.0);
}

TEST_F(LoadCellTest, DisconnectedWithoutReadingsOrAtFullScale) {
  Read(0);
  EXPECT_TRUE(m_cell->IsConnected());
  Read(1000);
  EXPECT_FALSE(m_cell->IsConnected());
  Read(-1000);
  EXPECT_FALSE(m_cell->IsConnected());
  Read(10, false);
  EXPECT_FALSE(m_cell->IsConnected());
  EXPECT_FALSE(m_cell->Tare());
  EXPECT_FALSE(m_cell->Calibrate(1_lbf));
}
