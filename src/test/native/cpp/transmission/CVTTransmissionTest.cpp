// Copyright (c) 2026 Quantum Wind
// SPDX-License-Identifier: BSD-3-Clause

#include <memory>
#include <stdexcept>
#include <utility>
#include <vector>

#include <frc/smartdashboard/SendableBuilderImpl.h>
#include <gtest/gtest.h>
#include <networktables/NetworkTableInstance.h>

#include "TestModules.h"
#include "gaitlib/transmission/CVTTransmission.h"

using namespace gaitlib;

namespace {

struct FakeCVTIO : CVTIO {
  void UpdateInputs(CVTIOInputs& inputs) override { inputs = next; }
  void SetRatio(double ratio) override {
    lastSetpoint = ratio;
    ++setCount;
  }
  void Stop() override { stopped = true; }

  CVTIOInputs next{true, 2.0, 0.0};
  double lastSetpoint = -1.0;
  int setCount = 0;
  bool stopped = false;
};

struct Rig {
  explicit Rig(const CVTTransmissionConfig& config = test::TestCVTConfig()) {
    auto owned = std::make_unique<FakeCVTIO>();
    io = owned.get();
    transmission = std::make_unique<CVTTransmission>(config, std::move(owned));
  }

  FakeCVTIO* io;
  std::unique_ptr<CVTTransmission> transmission;
};

struct VoltageCVTIO : FakeCVTIO {
  bool SupportsActuatorVoltage() const override { return true; }
  void SetActuatorVoltage(units::volt_t voltage) override {
    lastVoltage = voltage;
    ++voltageCount;
  }

  units::volt_t lastVoltage = 0_V;
  int voltageCount = 0;
};

struct FakeActuatorController : CVTActuatorController {
  units::volt_t Calculate(double setpoint, double measured,
                          const TransmissionContext& context) override {
    lastSetpoint = setpoint;
    lastMeasured = measured;
    lastCurrent = context.driveCurrent;
    return 3_V;
  }
  void Reset() override { ++resetCount; }

  double lastSetpoint = -1.0;
  double lastMeasured = -1.0;
  units::ampere_t lastCurrent = 0_A;
  int resetCount = 0;
};

struct ControllerRig {
  explicit ControllerRig(
      const CVTTransmissionConfig& config = test::TestCVTConfig()) {
    auto ownedIO = std::make_unique<VoltageCVTIO>();
    io = ownedIO.get();
    transmission =
        std::make_unique<CVTTransmission>(config, std::move(ownedIO));
    auto ownedController = std::make_unique<FakeActuatorController>();
    controller = ownedController.get();
    transmission->SetActuatorController(std::move(ownedController));
    io->stopped = false;
  }

  VoltageCVTIO* io;
  FakeActuatorController* controller;
  std::unique_ptr<CVTTransmission> transmission;
};

}  // namespace

TEST(CVTTransmissionTest, StartsAtTorqueEnd) {
  Rig rig;
  auto& cvt = *rig.transmission;
  EXPECT_DOUBLE_EQ(cvt.GetEffectiveRatio(), 2.0);
  EXPECT_DOUBLE_EQ(cvt.GetRatioSetpoint(), 2.0);
  EXPECT_DOUBLE_EQ(cvt.GetMinRatio(), 0.5);
  EXPECT_DOUBLE_EQ(cvt.GetMaxRatio(), 2.0);
  EXPECT_TRUE(cvt.GetAvailableRatios().empty());
  EXPECT_EQ(cvt.GetShiftState(), ShiftState::kEngaged);
  EXPECT_DOUBLE_EQ(cvt.GetConfig().minRatio, 0.5);
}

TEST(CVTTransmissionTest, DrivesThroughMeasuredRatio) {
  Rig rig;
  rig.io->next.ratio = 1.2;
  rig.transmission->Periodic({});

  EXPECT_DOUBLE_EQ(rig.transmission->GetEffectiveRatio(), 1.2);
  EXPECT_DOUBLE_EQ(rig.transmission->GetInputs().ratio, 1.2);
  auto command = rig.transmission->GetDriveCommand();
  EXPECT_EQ(command.mode, DriveMode::kTrack);
  EXPECT_DOUBLE_EQ(command.ratio, 1.2);
  // Setpoint is still the torque end, so it's mid-shift.
  EXPECT_EQ(rig.transmission->GetShiftState(), ShiftState::kShifting);
}

TEST(CVTTransmissionTest, EngagedWithinTolerance) {
  Rig rig;
  rig.io->next.ratio = 1.99;
  rig.transmission->Periodic({});
  EXPECT_EQ(rig.transmission->GetShiftState(), ShiftState::kEngaged);
}

TEST(CVTTransmissionTest, MeasuredRatioIsClamped) {
  Rig rig;
  rig.io->next.ratio = 0.1;
  rig.transmission->Periodic({});
  EXPECT_DOUBLE_EQ(rig.transmission->GetEffectiveRatio(), 0.5);
}

TEST(CVTTransmissionTest, RequestIsClampedAndForwarded) {
  Rig rig;
  rig.transmission->Periodic({});

  rig.transmission->RequestRatio(1.0);
  EXPECT_DOUBLE_EQ(rig.io->lastSetpoint, 1.0);
  EXPECT_DOUBLE_EQ(rig.transmission->GetRatioSetpoint(), 1.0);

  rig.transmission->RequestRatio(-3.0);
  EXPECT_DOUBLE_EQ(rig.io->lastSetpoint, 0.5);
}

TEST(CVTTransmissionTest, SensorLossFallsBackToEstimate) {
  Rig rig;
  rig.io->next.connected = false;
  TransmissionContext context;
  context.estimatedRatio = 1.4;
  rig.transmission->Periodic(context);

  EXPECT_EQ(rig.transmission->GetShiftState(), ShiftState::kFault);
  EXPECT_DOUBLE_EQ(rig.transmission->GetEffectiveRatio(), 1.4);

  // Without an estimate the last ratio holds.
  rig.transmission->Periodic({});
  EXPECT_DOUBLE_EQ(rig.transmission->GetEffectiveRatio(), 1.4);

  // And the actuator isn't moved.
  rig.transmission->RequestRatio(0.7);
  EXPECT_EQ(rig.io->setCount, 0);
}

TEST(CVTTransmissionTest, CurrentInterlockHoldsRatio) {
  auto config = test::TestCVTConfig();
  config.interlocks.maxShiftCurrent = 50_A;
  Rig rig{config};
  TransmissionContext context;
  context.driveCurrent = 60_A;
  rig.transmission->Periodic(context);

  rig.transmission->RequestRatio(1.0);
  EXPECT_EQ(rig.io->setCount, 0);
  EXPECT_DOUBLE_EQ(rig.transmission->GetRatioSetpoint(), 2.0);
}

TEST(CVTTransmissionTest, OverRevInterlockCapsRatio) {
  auto config = test::TestCVTConfig();
  config.interlocks.maxMotorSpeed = 5000_rpm;
  Rig rig{config};
  rig.io->next.ratio = 1.0;
  TransmissionContext context;
  context.driveMotorVelocity = 4000_rpm;
  rig.transmission->Periodic(context);

  // 1.0 * 5000 / 4000: going to the torque end would over-rev.
  rig.transmission->RequestRatio(2.0);
  EXPECT_DOUBLE_EQ(rig.io->lastSetpoint, 1.25);
}

TEST(CVTTransmissionTest, StopNeutralsActuator) {
  Rig rig;
  rig.transmission->Stop();
  EXPECT_TRUE(rig.io->stopped);
}

TEST(CVTTransmissionTest, SendablePublishesActuator) {
  Rig rig;
  rig.io->next.actuatorPosition = 0.42;
  rig.transmission->Periodic({});

  auto inst = nt::NetworkTableInstance::Create();
  auto table = inst.GetTable("cvt");
  frc::SendableBuilderImpl builder;
  builder.SetTable(table);
  rig.transmission->InitSendable(builder);
  builder.Update();

  EXPECT_DOUBLE_EQ(table->GetNumber("Actuator Position", -1), 0.42);
  EXPECT_DOUBLE_EQ(table->GetNumber("Ratio", -1), 2.0);

  nt::NetworkTableInstance::Destroy(inst);
}

TEST(CVTTransmissionTest, ActuatorVoltageIsOptOutByDefault) {
  FakeCVTIO io;
  EXPECT_FALSE(io.SupportsActuatorVoltage());
  EXPECT_THROW(io.SetActuatorVoltage(1_V), std::logic_error);
}

TEST(CVTTransmissionTest, ActuatorControllerNeedsActuatorVoltage) {
  Rig rig;
  EXPECT_THROW(rig.transmission->SetActuatorController(
                   std::make_unique<FakeActuatorController>()),
               std::invalid_argument);
  EXPECT_NO_THROW(rig.transmission->SetActuatorController(nullptr));
}

TEST(CVTTransmissionTest, ActuatorControllerRunsTheLoop) {
  ControllerRig rig;
  rig.io->next.ratio = 1.5;

  // The actuator stays idle until a ratio is requested.
  rig.transmission->Periodic({});
  EXPECT_EQ(rig.io->voltageCount, 0);

  rig.transmission->RequestRatio(1.0);
  EXPECT_EQ(rig.io->setCount, 0);

  TransmissionContext context;
  context.driveCurrent = 40_A;
  rig.transmission->Periodic(context);
  EXPECT_EQ(rig.io->voltageCount, 1);
  EXPECT_DOUBLE_EQ(rig.io->lastVoltage.value(), 3.0);
  EXPECT_DOUBLE_EQ(rig.controller->lastSetpoint, 1.0);
  EXPECT_DOUBLE_EQ(rig.controller->lastMeasured, 1.5);
  EXPECT_DOUBLE_EQ(rig.controller->lastCurrent.value(), 40.0);
}

TEST(CVTTransmissionTest, ActuatorLoopKeepsRunningThroughAnInterlock) {
  auto config = test::TestCVTConfig();
  config.interlocks.maxShiftCurrent = 50_A;
  ControllerRig rig{config};
  rig.transmission->Periodic({});
  rig.transmission->RequestRatio(1.0);

  TransmissionContext context;
  context.driveCurrent = 60_A;
  rig.transmission->Periodic(context);
  rig.transmission->RequestRatio(0.7);  // refused
  rig.transmission->Periodic(context);

  EXPECT_EQ(rig.io->voltageCount, 2);
  EXPECT_DOUBLE_EQ(rig.controller->lastSetpoint, 1.0);
}

TEST(CVTTransmissionTest, RatioSensorLossStopsTheActuatorLoop) {
  ControllerRig rig;
  rig.transmission->Periodic({});
  rig.transmission->RequestRatio(1.0);

  rig.io->next.connected = false;
  rig.transmission->Periodic({});
  EXPECT_EQ(rig.io->voltageCount, 0);
  EXPECT_TRUE(rig.io->stopped);
  EXPECT_EQ(rig.controller->resetCount, 1);

  // It picks back up when the sensor returns.
  rig.io->next.connected = true;
  rig.transmission->Periodic({});
  EXPECT_EQ(rig.io->voltageCount, 1);
}

TEST(CVTTransmissionTest, StopEndsTheActuatorLoopUntilTheNextRequest) {
  ControllerRig rig;
  rig.transmission->Periodic({});
  rig.transmission->RequestRatio(1.0);

  rig.transmission->Stop();
  EXPECT_TRUE(rig.io->stopped);
  EXPECT_EQ(rig.controller->resetCount, 1);
  rig.transmission->Periodic({});
  EXPECT_EQ(rig.io->voltageCount, 0);

  rig.transmission->RequestRatio(1.0);
  rig.transmission->Periodic({});
  EXPECT_EQ(rig.io->voltageCount, 1);
}

TEST(CVTTransmissionTest, EncoderEstimateFeedbackTracksEstimate) {
  auto config = test::TestCVTConfig();
  config.feedback = ShiftFeedback::kEncoderEstimate;
  Rig rig{config};
  auto& cvt = *rig.transmission;
  rig.io->next.ratio = 0.5;  // ignored: only the commanded ratio

  // No estimate yet (wheel too slow): hold the starting ratio.
  cvt.Periodic({});
  EXPECT_DOUBLE_EQ(cvt.GetEffectiveRatio(), 2.0);

  cvt.RequestRatio(1.0);
  EXPECT_DOUBLE_EQ(rig.io->lastSetpoint, 1.0);
  TransmissionContext context;
  context.estimatedRatio = 1.5;
  cvt.Periodic(context);
  EXPECT_DOUBLE_EQ(cvt.GetEffectiveRatio(), 1.5);
  EXPECT_EQ(cvt.GetShiftState(), ShiftState::kShifting);
  EXPECT_DOUBLE_EQ(cvt.GetDriveCommand().ratio, 1.5);

  // Wheel stops: hold the last estimate.
  cvt.Periodic({});
  EXPECT_DOUBLE_EQ(cvt.GetEffectiveRatio(), 1.5);

  context.estimatedRatio = 1.01;
  cvt.Periodic(context);
  EXPECT_EQ(cvt.GetShiftState(), ShiftState::kEngaged);

  context.estimatedRatio = 9.0;  // clamped to the range
  cvt.Periodic(context);
  EXPECT_DOUBLE_EQ(cvt.GetEffectiveRatio(), 2.0);
}

namespace {
CVTTransmissionConfig HysteresisConfig() {
  auto config = test::TestCVTConfig();
  config.feedback = ShiftFeedback::kEncoderEstimate;
  config.shiftingTolerance = 0.05;
  config.releaseTolerance = 0.2;
  config.engageTime = 60_ms;
  return config;
}

TransmissionContext Estimate(double ratio) {
  TransmissionContext context;
  context.estimatedRatio = ratio;
  return context;
}

/** State changes over `estimates`, one loop each. */
int CountTransitions(CVTTransmission& cvt, const std::vector<double>& estimates) {
  int transitions = 0;
  ShiftState last = cvt.GetShiftState();
  for (double estimate : estimates) {
    cvt.Periodic(Estimate(estimate));
    if (cvt.GetShiftState() != last) {
      ++transitions;
      last = cvt.GetShiftState();
    }
  }
  return transitions;
}
}  // namespace

TEST(CVTTransmissionTest, EngagesOnlyAfterEngageTime) {
  Rig rig{HysteresisConfig()};
  auto& cvt = *rig.transmission;
  cvt.RequestRatio(1.0);
  cvt.Periodic(Estimate(1.5));
  EXPECT_EQ(cvt.GetShiftState(), ShiftState::kShifting);

  cvt.Periodic(Estimate(1.01));
  cvt.Periodic(Estimate(1.01));
  EXPECT_EQ(cvt.GetShiftState(), ShiftState::kShifting);
  // Leaving the tolerance restarts the count.
  cvt.Periodic(Estimate(1.1));
  cvt.Periodic(Estimate(1.01));
  cvt.Periodic(Estimate(1.01));
  EXPECT_EQ(cvt.GetShiftState(), ShiftState::kShifting);
  cvt.Periodic(Estimate(1.01));  // 60 ms inside
  EXPECT_EQ(cvt.GetShiftState(), ShiftState::kEngaged);
}

TEST(CVTTransmissionTest, EngagedHoldsInsideTheReleaseBand) {
  Rig rig{HysteresisConfig()};
  auto& cvt = *rig.transmission;
  cvt.RequestRatio(1.0);
  for (int i = 0; i < 3; ++i) {
    cvt.Periodic(Estimate(1.0));
  }
  ASSERT_EQ(cvt.GetShiftState(), ShiftState::kEngaged);

  // Wider than shiftingTolerance, inside releaseTolerance: still engaged.
  cvt.Periodic(Estimate(1.15));
  EXPECT_EQ(cvt.GetShiftState(), ShiftState::kEngaged);
  cvt.Periodic(Estimate(0.85));
  EXPECT_EQ(cvt.GetShiftState(), ShiftState::kEngaged);

  cvt.Periodic(Estimate(1.25));  // out of the release band
  EXPECT_EQ(cvt.GetShiftState(), ShiftState::kShifting);
}

TEST(CVTTransmissionTest, NewSetpointLeavesEngaged) {
  Rig rig{HysteresisConfig()};
  auto& cvt = *rig.transmission;
  cvt.RequestRatio(1.0);
  for (int i = 0; i < 3; ++i) {
    cvt.Periodic(Estimate(1.0));
  }
  ASSERT_EQ(cvt.GetShiftState(), ShiftState::kEngaged);

  // Inside the release band of the old setpoint, but a new setpoint.
  cvt.RequestRatio(1.1);
  cvt.Periodic(Estimate(1.0));
  EXPECT_EQ(cvt.GetShiftState(), ShiftState::kShifting);
  for (int i = 0; i < 3; ++i) {
    cvt.Periodic(Estimate(1.1));
  }
  EXPECT_EQ(cvt.GetShiftState(), ShiftState::kEngaged);

  // A setpoint that moves by less than shiftingTolerance keeps it engaged.
  cvt.RequestRatio(1.12);
  cvt.Periodic(Estimate(1.1));
  EXPECT_EQ(cvt.GetShiftState(), ShiftState::kEngaged);
}

TEST(CVTTransmissionTest, NarrowReleaseToleranceActsAsShiftingTolerance) {
  auto config = HysteresisConfig();
  config.releaseTolerance = 0.0;
  config.engageTime = 0_s;
  Rig rig{config};
  auto& cvt = *rig.transmission;
  cvt.RequestRatio(1.0);
  cvt.Periodic(Estimate(1.04));
  EXPECT_EQ(cvt.GetShiftState(), ShiftState::kEngaged);
  cvt.Periodic(Estimate(1.06));
  EXPECT_EQ(cvt.GetShiftState(), ShiftState::kShifting);
}

TEST(CVTTransmissionTest, FilteredNoisyEstimateEngagesOnce) {
  // Noise like the bench's encoder estimate: up to 0.3 either side of the
  // setpoint, changing every loop.
  std::vector<double> estimates;
  for (int i = 0; i < 150; ++i) {
    estimates.push_back(std::vector<double>{1.0, 1.3, 1.0, 0.7}[i % 4]);
  }

  auto raw = HysteresisConfig();
  raw.releaseTolerance = raw.shiftingTolerance;
  raw.engageTime = 0_s;
  Rig chattering{raw};
  chattering.transmission->RequestRatio(1.0);
  EXPECT_GT(CountTransitions(*chattering.transmission, estimates), 100);

  auto filtered = HysteresisConfig();
  filtered.ratioFilterTimeConstant = 0.5_s;
  Rig steady{filtered};
  steady.transmission->RequestRatio(1.0);
  // Shifting toward the new setpoint, then engaged for good.
  EXPECT_EQ(CountTransitions(*steady.transmission, estimates), 2);
  EXPECT_EQ(steady.transmission->GetShiftState(), ShiftState::kEngaged);
}

TEST(CVTTransmissionTest, SensorLossUsesTheFilteredEstimate) {
  auto config = test::TestCVTConfig();
  config.ratioFilterTimeConstant = 0.1_s;
  Rig rig{config};
  auto& cvt = *rig.transmission;
  rig.io->next.connected = false;
  cvt.Periodic(Estimate(1.0));
  EXPECT_DOUBLE_EQ(cvt.GetEffectiveRatio(), 1.0);
  cvt.Periodic(Estimate(2.0));
  EXPECT_GT(cvt.GetEffectiveRatio(), 1.0);
  EXPECT_LT(cvt.GetEffectiveRatio(), 1.5);
  EXPECT_EQ(cvt.GetShiftState(), ShiftState::kFault);
}
