// Copyright (c) 2026 Quantum Wind
// SPDX-License-Identifier: BSD-3-Clause

#include <filesystem>
#include <fstream>
#include <string>

#include <gtest/gtest.h>

#include "TractionReport.h"

namespace {
std::filesystem::path TempDirectory() {
  auto directory = std::filesystem::temp_directory_path() / "traction-report-test";
  std::filesystem::remove_all(directory);
  return directory;
}
}  // namespace

TEST(TractionReportTest, WritesARowPerPoint) {
  auto directory = TempDirectory();
  TractionReport report{"CVT", directory};
  ASSERT_TRUE(report.IsOpen());
  EXPECT_EQ(report.GetPath().parent_path(), directory);
  EXPECT_EQ(report.GetPath().filename().string().rfind("traction-limit-CVT-", 0),
            0u);

  EfficiencyResult slipping;
  slipping.measuredRatio = 4.6;
  slipping.slip = 0.15;
  slipping.efficiency = 0.2;
  slipping.inputPower = 0.04_hp;
  slipping.outputPower = 0.008_hp;
  report.Add({0, {3.0, 800_rpm, 0.75_ftlb}, TractionOutcome::kSlipped, {}, 3.9,
              0.21_ftlb, 0.24_ftlb},
             slipping);
  report.Add({1, {3.0, 1100_rpm, 0.75_ftlb}, TractionOutcome::kHeld, {}, 3.9,
              std::nullopt, 0.75_ftlb},
             std::nullopt);
  report.Add({2, {0.5, 500_rpm, 0.3_ftlb}, TractionOutcome::kInputSlowed, {},
              0.6, std::nullopt, 0.12_ftlb},
             std::nullopt);
  report.Add({3, {0.5, 800_rpm, 0.3_ftlb}, TractionOutcome::kSkipped, "Shift",
              std::nullopt, std::nullopt, 0_ftlb},
             std::nullopt);

  std::ifstream csv{report.GetPath()};
  std::string header;
  std::string slipped;
  std::string held;
  std::getline(csv, header);
  std::getline(csv, slipped);
  std::getline(csv, held);
  EXPECT_EQ(header.rfind("mechanism,point,outcome,", 0), 0u);
  EXPECT_EQ(slipped,
            "CVT,0,slipped,,3.0000,800.0,3.9000,0.2100,0.2400,0.7500,4.6000,"
            "0.1500,0.04000,0.00800,0.2000");
  EXPECT_EQ(held,
            "CVT,1,held max load,,3.0000,1100.0,3.9000,-,0.7500,0.7500,-,-,-,"
            "-,-");

  auto table = report.FormatTable();
  EXPECT_NE(table.find("CVT traction limit"), std::string::npos);
  EXPECT_NE(table.find("slipped at 0.210 ft-lb (efficiency 0.200)"),
            std::string::npos);
  EXPECT_NE(table.find("held 0.750 ft-lb without slipping"), std::string::npos);
  EXPECT_NE(table.find("input slowed at 0.120 ft-lb"), std::string::npos);
  EXPECT_NE(table.find("skipped: Shift timed out"), std::string::npos);
  std::filesystem::remove_all(directory);
}
