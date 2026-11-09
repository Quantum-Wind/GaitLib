// Copyright (c) 2026 Quantum Wind
// SPDX-License-Identifier: BSD-3-Clause

#include <memory>

#include <frc/smartdashboard/SendableBuilderImpl.h>
#include <gtest/gtest.h>
#include <networktables/NetworkTableInstance.h>
#include <wpi/sendable/SendableRegistry.h>

#include "gaitlib/transmission/FixedTransmission.h"
#include "gaitlib/transmission/Transmission.h"

using namespace gaitlib;

TEST(TransmissionTest, ShiftStateNames) {
  EXPECT_EQ(ToString(ShiftState::kEngaged), "Engaged");
  EXPECT_EQ(ToString(ShiftState::kShifting), "Shifting");
  EXPECT_EQ(ToString(ShiftState::kNeutral), "Neutral");
  EXPECT_EQ(ToString(ShiftState::kFault), "Fault");
  EXPECT_EQ(ToString(static_cast<ShiftState>(99)), "Unknown");
}

TEST(TransmissionTest, FixedTransmissionNeverShifts) {
  FixedTransmission transmission{1.5};
  transmission.Periodic({});
  transmission.RequestRatio(0.2);
  transmission.Stop();

  EXPECT_DOUBLE_EQ(transmission.GetEffectiveRatio(), 1.5);
  EXPECT_DOUBLE_EQ(transmission.GetRatioSetpoint(), 1.5);
  EXPECT_DOUBLE_EQ(transmission.GetMinRatio(), 1.5);
  EXPECT_DOUBLE_EQ(transmission.GetMaxRatio(), 1.5);
  EXPECT_EQ(transmission.GetAvailableRatios(), std::vector<double>{1.5});
  EXPECT_EQ(transmission.GetShiftState(), ShiftState::kEngaged);

  auto command = transmission.GetDriveCommand();
  EXPECT_EQ(command.mode, DriveMode::kTrack);
  EXPECT_DOUBLE_EQ(command.ratio, 1.5);
}

TEST(TransmissionTest, ClampRatioUsesRange) {
  FixedTransmission transmission;
  EXPECT_DOUBLE_EQ(transmission.ClampRatio(5.0), 1.0);
  EXPECT_DOUBLE_EQ(transmission.ClampRatio(0.1), 1.0);
}

TEST(TransmissionTest, SendablePublishesCommonTelemetry) {
  FixedTransmission transmission{1.25};

  auto inst = nt::NetworkTableInstance::Create();
  auto table = inst.GetTable("transmission");
  frc::SendableBuilderImpl builder;
  builder.SetTable(table);
  transmission.InitSendable(builder);
  builder.Update();

  EXPECT_DOUBLE_EQ(table->GetNumber("Ratio", -1), 1.25);
  EXPECT_DOUBLE_EQ(table->GetNumber("Ratio Setpoint", -1), 1.25);
  EXPECT_EQ(table->GetString("Shift State", ""), "Engaged");

  nt::NetworkTableInstance::Destroy(inst);
}

TEST(TransmissionTest, LeavesTheSendableRegistryWhenDestroyed) {
  auto transmission = std::make_unique<FixedTransmission>(1.0);
  const wpi::Sendable* sendable = transmission.get();
  wpi::SendableRegistry::Add(transmission.get(), "TransmissionTest");
  EXPECT_TRUE(wpi::SendableRegistry::Contains(sendable));
  transmission.reset();
  EXPECT_FALSE(wpi::SendableRegistry::Contains(sendable));
}
