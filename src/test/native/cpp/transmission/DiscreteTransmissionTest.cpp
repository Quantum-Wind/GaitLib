// Copyright (c) 2026 Quantum Wind
// SPDX-License-Identifier: BSD-3-Clause

#include <limits>
#include <memory>
#include <stdexcept>
#include <vector>

#include <frc/smartdashboard/SendableBuilderImpl.h>
#include <gtest/gtest.h>
#include <networktables/NetworkTableInstance.h>

#include "TestModules.h"
#include "gaitlib/transmission/DiscreteTransmission.h"

using namespace gaitlib;

namespace {

struct FakeDiscreteIO : DiscreteIO {
  void UpdateInputs(DiscreteIOInputs& inputs) override { inputs = next; }
  void SetGear(int gear) override { commanded.push_back(gear); }
  void Stop() override { stopped = true; }

  DiscreteIOInputs next{true, 0, 0.0};
  std::vector<int> commanded;
  bool stopped = false;
};

struct Rig {
  explicit Rig(
      const DiscreteTransmissionConfig& config = test::TestDiscreteConfig()) {
    auto owned = std::make_unique<FakeDiscreteIO>();
    io = owned.get();
    io->next.engagedGear = config.initialGear;
    transmission =
        std::make_unique<DiscreteTransmission>(config, std::move(owned));
  }

  void Loops(int count, const TransmissionContext& context = {}) {
    for (int i = 0; i < count; ++i) {
      transmission->Periodic(context);
    }
  }

  FakeDiscreteIO* io;
  std::unique_ptr<DiscreteTransmission> transmission;
};

}  // namespace

TEST(DiscreteTransmissionTest, RejectsBadConfig) {
  auto empty = test::TestDiscreteConfig();
  empty.gearRatios.clear();
  EXPECT_THROW(
      (DiscreteTransmission{empty, std::make_unique<FakeDiscreteIO>()}),
      std::invalid_argument);

  auto negative = test::TestDiscreteConfig();
  negative.initialGear = -1;
  EXPECT_THROW(
      (DiscreteTransmission{negative, std::make_unique<FakeDiscreteIO>()}),
      std::invalid_argument);

  auto tooHigh = test::TestDiscreteConfig();
  tooHigh.initialGear = 2;
  EXPECT_THROW(
      (DiscreteTransmission{tooHigh, std::make_unique<FakeDiscreteIO>()}),
      std::invalid_argument);
}

TEST(DiscreteTransmissionTest, StartsInInitialGear) {
  Rig rig;
  auto& shifter = *rig.transmission;

  // Unknown until the sensor has been read.
  EXPECT_EQ(shifter.GetShiftState(), ShiftState::kFault);
  rig.Loops(1);
  EXPECT_EQ(shifter.GetShiftState(), ShiftState::kEngaged);

  EXPECT_EQ(shifter.GetGear(), 0);
  EXPECT_EQ(shifter.GetTargetGear(), 0);
  EXPECT_DOUBLE_EQ(shifter.GetEffectiveRatio(), 2.0);
  EXPECT_DOUBLE_EQ(shifter.GetRatioSetpoint(), 2.0);
  EXPECT_DOUBLE_EQ(shifter.GetMinRatio(), 1.0);
  EXPECT_DOUBLE_EQ(shifter.GetMaxRatio(), 2.0);
  EXPECT_EQ(shifter.GetAvailableRatios(), (std::vector<double>{2.0, 1.0}));
  EXPECT_EQ(shifter.GetDriveCommand().mode, DriveMode::kTrack);
  EXPECT_EQ(shifter.GetInputs().engagedGear, 0);
  EXPECT_EQ(shifter.GetConfig().gearRatios.size(), 2u);
}

TEST(DiscreteTransmissionTest, SelectsGearWithHysteresis) {
  Rig rig;
  auto& shifter = *rig.transmission;
  // From gear 0 (2.0) toward gear 1 (1.0); the midpoint is 1.5.
  EXPECT_EQ(shifter.SelectGear(1.6), 0);   // nearer the current gear
  EXPECT_EQ(shifter.SelectGear(1.47), 0);  // past the midpoint, inside the band
  EXPECT_EQ(shifter.SelectGear(1.3), 1);
  EXPECT_EQ(shifter.SelectGear(0.0), 1);  // clamped
  EXPECT_EQ(shifter.SelectGear(std::numeric_limits<double>::infinity()), 0);
}

TEST(DiscreteTransmissionTest, SelectsAcrossSeveralGears) {
  auto config = test::TestDiscreteConfig();
  config.gearRatios = {3.0, 2.0, 1.0};
  Rig rig{config};
  EXPECT_EQ(rig.transmission->SelectGear(1.0), 2);
  EXPECT_EQ(rig.transmission->SelectGear(2.1), 1);
}

TEST(DiscreteTransmissionTest, ShiftCutsTorqueRevMatchesThenEngages) {
  Rig rig;
  auto& shifter = *rig.transmission;
  rig.Loops(1);

  shifter.RequestRatio(1.0);
  EXPECT_EQ(shifter.GetShiftState(), ShiftState::kShifting);
  EXPECT_EQ(shifter.GetTargetGear(), 1);
  EXPECT_DOUBLE_EQ(shifter.GetRatioSetpoint(), 1.0);
  auto cut = shifter.GetDriveCommand();
  EXPECT_EQ(cut.mode, DriveMode::kNeutral);
  EXPECT_DOUBLE_EQ(cut.ratio, 2.0);
  EXPECT_TRUE(rig.io->commanded.empty());

  // Torque cut lasts 40 ms: two 20 ms loops.
  rig.Loops(1);
  EXPECT_EQ(shifter.GetDriveCommand().mode, DriveMode::kNeutral);
  rig.Loops(1);
  EXPECT_EQ(rig.io->commanded, std::vector<int>{1});
  auto match = shifter.GetDriveCommand();
  EXPECT_EQ(match.mode, DriveMode::kRevMatch);
  EXPECT_DOUBLE_EQ(match.ratio, 1.0);
  EXPECT_DOUBLE_EQ(shifter.GetEffectiveRatio(), 2.0);

  // Still reporting the old gear: keep waiting.
  rig.Loops(1);
  EXPECT_EQ(shifter.GetShiftState(), ShiftState::kShifting);

  rig.io->next.engagedGear = 1;
  rig.Loops(1);
  EXPECT_EQ(shifter.GetShiftState(), ShiftState::kEngaged);
  EXPECT_EQ(shifter.GetGear(), 1);
  auto track = shifter.GetDriveCommand();
  EXPECT_EQ(track.mode, DriveMode::kTrack);
  EXPECT_DOUBLE_EQ(track.ratio, 1.0);
}

TEST(DiscreteTransmissionTest, WaitsBetweenShifts) {
  Rig rig;
  auto& shifter = *rig.transmission;
  rig.Loops(1);
  shifter.RequestRatio(1.0);
  rig.Loops(2);
  rig.io->next.engagedGear = 1;
  rig.Loops(1);
  ASSERT_EQ(shifter.GetGear(), 1);

  // 0.5 s minimum between shifts.
  rig.Loops(24);
  shifter.RequestRatio(2.0);
  EXPECT_EQ(shifter.GetShiftState(), ShiftState::kEngaged);
  rig.Loops(1);
  shifter.RequestRatio(2.0);
  EXPECT_EQ(shifter.GetShiftState(), ShiftState::kShifting);
  EXPECT_EQ(shifter.GetTargetGear(), 0);
}

TEST(DiscreteTransmissionTest, SameGearRequestDoesNothing) {
  Rig rig;
  rig.Loops(1);
  rig.transmission->RequestRatio(1.9);
  EXPECT_EQ(rig.transmission->GetShiftState(), ShiftState::kEngaged);
  EXPECT_EQ(rig.transmission->GetTargetGear(), 0);
}

TEST(DiscreteTransmissionTest, FailedShiftFaultsAndReturnsToPreviousGear) {
  Rig rig;
  auto& shifter = *rig.transmission;
  rig.Loops(1);
  shifter.RequestRatio(1.0);
  rig.Loops(2);  // torque cut, then engaging gear 1

  // Gear 1 never engages; 0.5 s timeout.
  rig.io->next.engagedGear.reset();
  rig.Loops(25);
  EXPECT_EQ(shifter.GetFaultCount(), 1);
  EXPECT_EQ(shifter.GetShiftState(), ShiftState::kFault);
  EXPECT_EQ(rig.io->commanded, (std::vector<int>{1, 0}));
  EXPECT_EQ(shifter.GetTargetGear(), 0);
  EXPECT_EQ(shifter.GetDriveCommand().mode, DriveMode::kRevMatch);

  // The old gear comes back, but shifting stays locked out for 2 s.
  rig.io->next.engagedGear = 0;
  rig.Loops(1);
  EXPECT_EQ(shifter.GetGear(), 0);
  EXPECT_EQ(shifter.GetShiftState(), ShiftState::kFault);
  shifter.RequestRatio(1.0);
  EXPECT_EQ(shifter.GetTargetGear(), 0);

  rig.Loops(100);
  EXPECT_EQ(shifter.GetShiftState(), ShiftState::kEngaged);
}

TEST(DiscreteTransmissionTest, ReengagesWhenPoppedOut) {
  Rig rig;
  auto& shifter = *rig.transmission;
  rig.Loops(1);

  rig.io->next.engagedGear.reset();
  rig.Loops(1);
  EXPECT_EQ(shifter.GetShiftState(), ShiftState::kNeutral);
  EXPECT_EQ(rig.io->commanded, std::vector<int>{0});
  EXPECT_EQ(shifter.GetDriveCommand().mode, DriveMode::kRevMatch);

  rig.io->next.engagedGear = 0;
  rig.Loops(1);
  EXPECT_EQ(shifter.GetShiftState(), ShiftState::kEngaged);
}

TEST(DiscreteTransmissionTest, SensorLossHoldsGear) {
  Rig rig;
  auto& shifter = *rig.transmission;
  rig.Loops(1);

  rig.io->next.connected = false;
  rig.io->next.engagedGear.reset();
  rig.Loops(5);
  EXPECT_EQ(shifter.GetShiftState(), ShiftState::kFault);
  EXPECT_TRUE(rig.io->commanded.empty());
  shifter.RequestRatio(1.0);
  EXPECT_EQ(shifter.GetTargetGear(), 0);
  EXPECT_EQ(shifter.GetDriveCommand().mode, DriveMode::kTrack);
}

TEST(DiscreteTransmissionTest, OverRevInterlockBlocksDownshift) {
  auto config = test::TestDiscreteConfig();
  config.initialGear = 1;
  config.interlocks.maxMotorSpeed = 4774.6_rpm;
  Rig rig{config};
  TransmissionContext context;
  context.driveMotorVelocity = 3819.7_rpm;
  rig.Loops(1, context);

  // Gear 0 would double motor speed to 7639 RPM.
  rig.transmission->RequestRatio(2.0);
  EXPECT_EQ(rig.transmission->GetShiftState(), ShiftState::kEngaged);

  context.driveMotorVelocity = 1909.9_rpm;
  rig.Loops(1, context);
  rig.transmission->RequestRatio(2.0);
  EXPECT_EQ(rig.transmission->GetShiftState(), ShiftState::kShifting);
}

TEST(DiscreteTransmissionTest, CurrentInterlockBlocksShift) {
  auto config = test::TestDiscreteConfig();
  config.interlocks.maxShiftCurrent = 50_A;
  Rig rig{config};
  TransmissionContext context;
  context.driveCurrent = 80_A;
  rig.Loops(1, context);

  rig.transmission->RequestRatio(1.0);
  EXPECT_EQ(rig.transmission->GetShiftState(), ShiftState::kEngaged);
}

TEST(DiscreteTransmissionTest, StopNeutralsActuator) {
  Rig rig;
  rig.transmission->Stop();
  EXPECT_TRUE(rig.io->stopped);
}

TEST(DiscreteTransmissionTest, SendablePublishesGearTelemetry) {
  Rig rig;
  rig.io->next.actuatorPosition = 0.25;
  rig.Loops(1);
  rig.transmission->RequestRatio(1.0);

  auto inst = nt::NetworkTableInstance::Create();
  auto table = inst.GetTable("shifter");
  frc::SendableBuilderImpl builder;
  builder.SetTable(table);
  rig.transmission->InitSendable(builder);
  builder.Update();

  EXPECT_EQ(table->GetEntry("Gear").GetInteger(-1), 0);
  EXPECT_EQ(table->GetEntry("Target Gear").GetInteger(-1), 1);
  EXPECT_EQ(table->GetEntry("Fault Count").GetInteger(-1), 0);
  EXPECT_DOUBLE_EQ(table->GetNumber("Actuator Position", -1), 0.25);
  EXPECT_EQ(table->GetString("Shift State", ""), "Shifting");

  nt::NetworkTableInstance::Destroy(inst);
}

namespace {
DiscreteTransmissionConfig EstimateConfig() {
  auto config = test::TestDiscreteConfig();
  config.feedback = ShiftFeedback::kEncoderEstimate;
  config.actuatorTravelTime = 60_ms;
  config.verifyTime = 40_ms;
  config.engagementTolerance = 0.05;
  return config;
}

TransmissionContext Estimate(double ratio) {
  TransmissionContext context;
  context.estimatedRatio = ratio;
  return context;
}
}  // namespace

TEST(DiscreteTransmissionTest, EncoderEstimateCommandsInitialGearOnce) {
  Rig rig{EstimateConfig()};
  rig.io->next.engagedGear.reset();  // ignored with the estimate
  rig.Loops(3);
  EXPECT_EQ(rig.io->commanded, std::vector<int>{0});
  EXPECT_EQ(rig.transmission->GetShiftState(), ShiftState::kEngaged);
}

TEST(DiscreteTransmissionTest, EncoderEstimateVerifiesUnderDrive) {
  Rig rig{EstimateConfig()};
  auto& shifter = *rig.transmission;
  rig.Loops(1, Estimate(2.0));
  rig.io->commanded.clear();

  shifter.RequestRatio(1.0);
  rig.Loops(2, Estimate(2.0));  // torque cut
  EXPECT_EQ(rig.io->commanded, std::vector<int>{1});
  EXPECT_EQ(shifter.GetDriveCommand().mode, DriveMode::kRevMatch);

  // Rev-matched, so the estimate already reads the new gear: not trusted.
  rig.Loops(2, Estimate(1.0));
  EXPECT_EQ(shifter.GetDriveCommand().mode, DriveMode::kRevMatch);
  rig.Loops(1, Estimate(1.0));  // 60 ms of travel: now verifying

  auto verify = shifter.GetDriveCommand();
  EXPECT_EQ(verify.mode, DriveMode::kTrack);
  EXPECT_DOUBLE_EQ(verify.ratio, 1.0);
  EXPECT_EQ(shifter.GetShiftState(), ShiftState::kShifting);
  EXPECT_EQ(shifter.GetGear(), 0);

  rig.Loops(1, Estimate(1.02));
  EXPECT_EQ(shifter.GetShiftState(), ShiftState::kShifting);
  rig.Loops(1, Estimate(1.02));  // 40 ms of drive: within 5%
  EXPECT_EQ(shifter.GetShiftState(), ShiftState::kEngaged);
  EXPECT_EQ(shifter.GetGear(), 1);
  EXPECT_DOUBLE_EQ(shifter.GetDriveCommand().ratio, 1.0);
}

TEST(DiscreteTransmissionTest, EncoderEstimateFailsWhenMotorRunsAway) {
  Rig rig{EstimateConfig()};
  auto& shifter = *rig.transmission;
  rig.Loops(1, Estimate(2.0));
  shifter.RequestRatio(1.0);
  rig.Loops(5, Estimate(1.0));  // torque cut + travel

  // Not in gear: under drive the motor spins up past the wheel.
  rig.Loops(2, Estimate(1.6));
  EXPECT_EQ(shifter.GetFaultCount(), 1);
  EXPECT_EQ(shifter.GetShiftState(), ShiftState::kFault);
  EXPECT_EQ(shifter.GetTargetGear(), 0);
  EXPECT_EQ(shifter.GetGear(), 0);
  EXPECT_EQ(rig.io->commanded.back(), 0);
}

TEST(DiscreteTransmissionTest, EncoderEstimateAssumesEngagedWhenTooSlow) {
  Rig rig{EstimateConfig()};
  auto& shifter = *rig.transmission;
  rig.Loops(1);
  shifter.RequestRatio(1.0);
  rig.Loops(7);  // torque cut, travel, verify: no estimate at all
  EXPECT_EQ(shifter.GetShiftState(), ShiftState::kEngaged);
  EXPECT_EQ(shifter.GetGear(), 1);
}

TEST(DiscreteTransmissionTest, EncoderEstimateDetectsLostGear) {
  Rig rig{EstimateConfig()};
  auto& shifter = *rig.transmission;
  rig.Loops(1, Estimate(2.0));
  rig.io->commanded.clear();

  // A one-loop glitch is ignored, and so is losing the estimate.
  rig.Loops(1, Estimate(1.5));
  rig.Loops(1, Estimate(2.0));
  rig.Loops(1, Estimate(1.5));
  rig.Loops(1);
  EXPECT_EQ(shifter.GetShiftState(), ShiftState::kEngaged);
  EXPECT_TRUE(rig.io->commanded.empty());

  // Disagreeing for 40 ms: out of gear, drive it back in.
  rig.Loops(2, Estimate(1.5));
  EXPECT_EQ(shifter.GetShiftState(), ShiftState::kNeutral);
  EXPECT_EQ(rig.io->commanded, std::vector<int>{0});
}

TEST(DiscreteTransmissionTest, EncoderEstimateFilterRidesThroughNoise) {
  auto config = EstimateConfig();
  config.ratioFilterTimeConstant = 0.2_s;
  Rig rig{config};
  auto& shifter = *rig.transmission;
  rig.Loops(1, Estimate(2.0));
  rig.io->commanded.clear();

  // Each swing outlasts verifyTime, which would read as a lost gear unfiltered.
  for (int i = 0; i < 10; ++i) {
    rig.Loops(2, Estimate(2.3));
    rig.Loops(2, Estimate(1.7));
  }
  EXPECT_EQ(shifter.GetShiftState(), ShiftState::kEngaged);
  EXPECT_TRUE(rig.io->commanded.empty());

  // The filter restarts with the shift, so the new gear still verifies.
  shifter.RequestRatio(1.0);
  rig.Loops(2, Estimate(2.0));  // torque cut
  rig.Loops(3, Estimate(1.0));  // travel
  rig.Loops(2, Estimate(1.02));  // verify
  EXPECT_EQ(shifter.GetShiftState(), ShiftState::kEngaged);
  EXPECT_EQ(shifter.GetGear(), 1);
}
