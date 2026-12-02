// Copyright (c) 2026 Quantum Wind
// SPDX-License-Identifier: BSD-3-Clause

#include <cmath>
#include <memory>
#include <stdexcept>

#include <frc/smartdashboard/SendableBuilderImpl.h>
#include <gtest/gtest.h>
#include <networktables/NetworkTableInstance.h>
#include <wpi/sendable/SendableRegistry.h>

#include "TestModules.h"
#include "gaitlib/control/actuation/LQIDriveVelocityController.h"
#include "gaitlib/control/shifting/PowerBandPolicy.h"
#include "gaitlib/control/shifting/SpeedThresholdPolicy.h"
#include "gaitlib/drive/GaitModule.h"
#include "gaitlib/transmission/FixedTransmission.h"

using namespace gaitlib;
using namespace gaitlib::test;

// --- CVT ---

TEST(GaitModuleTest, ReachesCommandedState) {
  auto rig = MakeCVTRig();
  frc::SwerveModuleState target{6.56_fps, frc::Rotation2d{45_deg}};

  RunLoops(*rig.module, target, 150);

  auto state = rig.module->GetState();
  EXPECT_NEAR(units::feet_per_second_t{state.speed}.value(), 6.56, 0.16);
  EXPECT_NEAR(state.angle.Degrees().value(), 45.0, 1.0);
  EXPECT_GT(units::foot_t{rig.module->GetPosition().distance}.value(), 0);
}

TEST(GaitModuleTest, CVTShiftsTowardSpeedEndWhenFast) {
  GaitModuleConfig config;
  auto rig = MakeCVTRig(config);
  PowerBandPolicy powerBand{config, 4774.6_rpm};

  RunLoops(*rig.module, {1.64_fps, frc::Rotation2d{}}, 100);
  double slowRatio = rig.module->GetRatio();

  RunLoops(*rig.module, {config.maxWheelSpeed, frc::Rotation2d{}}, 100);
  double fastRatio = rig.module->GetRatio();

  EXPECT_NEAR(slowRatio,
              rig.transmission->ClampRatio(powerBand.Calculate({1.64_fps})),
              0.01);
  EXPECT_LT(fastRatio, slowRatio);
}

TEST(GaitModuleTest, OptimizesInsteadOfSpinningAround) {
  auto rig = MakeCVTRig();
  RunLoops(*rig.module, {0_fps, frc::Rotation2d{}}, 50);

  // Asking for 180 degrees should drive backwards at ~0 degrees instead.
  RunLoops(*rig.module, {3.28_fps, frc::Rotation2d{180_deg}}, 150);

  auto state = rig.module->GetState();
  EXPECT_NEAR(state.angle.Degrees().value(), 0.0, 1.0);
  EXPECT_NEAR(units::feet_per_second_t{state.speed}.value(), -3.28, 0.16);
}

TEST(GaitModuleTest, ClampsToMaxWheelSpeed) {
  GaitModuleConfig config;
  config.maxWheelSpeed = 9.84_fps;
  auto rig = MakeCVTRig(config);

  RunLoops(*rig.module, {32.81_fps, frc::Rotation2d{}}, 150);

  EXPECT_NEAR(units::feet_per_second_t{rig.module->GetState().speed}.value(),
              9.84, 0.16);
}

TEST(GaitModuleTest, StopCoastsToRest) {
  auto rig = MakeCVTRig();
  RunLoops(*rig.module, {6.56_fps, frc::Rotation2d{}}, 100);

  rig.module->Stop();
  for (int i = 0; i < 200; ++i) {
    rig.module->Periodic();
  }

  EXPECT_DOUBLE_EQ(rig.module->GetInputs().driveAppliedVoltage.value(), 0.0);
  EXPECT_NEAR(units::feet_per_second_t{rig.module->GetState().speed}.value(), 0,
              0.16);
}

TEST(GaitModuleTest, DefaultPolicyIsPowerBand) {
  GaitModuleConfig config;
  config.maxWheelSpeed = 13.12_fps;
  auto rig = MakeCVTRig(config);
  EXPECT_DOUBLE_EQ(rig.module->GetConfig().maxWheelSpeed.value(), 13.12);
  EXPECT_DOUBLE_EQ(rig.module->GetRatioSetpoint(), 2.0);

  RunLoops(*rig.module, {3.28_fps, frc::Rotation2d{}}, 1);
  PowerBandPolicy powerBand{config, 4774.6_rpm};
  EXPECT_DOUBLE_EQ(
      rig.module->GetRatioSetpoint(),
      rig.transmission->ClampRatio(powerBand.Calculate({3.28_fps})));
}

TEST(GaitModuleTest, PolicySeesModuleContext) {
  auto policy = std::make_unique<RecordingPolicy>(1.1);
  auto* recorder = policy.get();
  auto rig = MakeCVTRig({}, test::TestCVTConfig(), std::move(policy));
  rig.module->SetBatteryVoltage(10.5_V);

  rig.module->Periodic();
  rig.module->SetDesiredState({-22.97_fps, frc::Rotation2d{}});

  EXPECT_EQ(recorder->calls, 1);
  EXPECT_DOUBLE_EQ(recorder->last.wheelSpeed.value(), -19.69);  // clamped
  EXPECT_DOUBLE_EQ(recorder->last.batteryVoltage.value(), 10.5);
  EXPECT_DOUBLE_EQ(recorder->last.currentRatio, rig.module->GetRatio());
  EXPECT_DOUBLE_EQ(recorder->last.dt.value(), 0.02);
  EXPECT_DOUBLE_EQ(
      recorder->last.measuredWheelSpeed.value(),
      units::feet_per_second_t{rig.module->GetState().speed}.value());
  EXPECT_DOUBLE_EQ(recorder->last.motorVelocity.value(),
                   rig.module->GetInputs().driveMotorVelocity.value());
  EXPECT_DOUBLE_EQ(recorder->last.objective.energyWeight,
                   ShiftObjective::Speed().energyWeight);
  EXPECT_DOUBLE_EQ(rig.module->GetRatioSetpoint(), 1.1);

  rig.module->SetShiftObjective(ShiftObjective::Efficiency());
  EXPECT_DOUBLE_EQ(rig.module->GetShiftObjective().energyWeight,
                   ShiftObjective::Efficiency().energyWeight);
  rig.module->SetDesiredState({3.28_fps, frc::Rotation2d{}});
  EXPECT_DOUBLE_EQ(recorder->last.objective.energyWeight,
                   ShiftObjective::Efficiency().energyWeight);
}

TEST(GaitModuleTest, ExplicitRatioBypassesPolicy) {
  auto policy = std::make_unique<RecordingPolicy>(1.1);
  auto* recorder = policy.get();
  auto rig = MakeCVTRig({}, test::TestCVTConfig(), std::move(policy));

  rig.module->Periodic();
  rig.module->SetDesiredState({3.28_fps, frc::Rotation2d{}}, 0.8);

  EXPECT_EQ(recorder->calls, 0);
  EXPECT_DOUBLE_EQ(rig.module->GetRatioSetpoint(), 0.8);
}

TEST(GaitModuleTest, EstimatesRatioOnceMoving) {
  auto rig = MakeCVTRig();
  rig.module->Periodic();
  EXPECT_FALSE(rig.module->GetEstimatedRatio().has_value());

  RunLoops(*rig.module, {9.84_fps, frc::Rotation2d{}}, 150);
  ASSERT_TRUE(rig.module->GetEstimatedRatio().has_value());
  EXPECT_NEAR(*rig.module->GetEstimatedRatio(), rig.module->GetRatio(), 0.05);
}

TEST(GaitModuleTest, MetersEnergy) {
  auto rig = MakeCVTRig();
  RunLoops(*rig.module, {9.84_fps, frc::Rotation2d{}}, 50);

  const auto& constModule = *rig.module;
  EXPECT_GT(constModule.GetEnergyMeter().GetEnergy().value(), 0.0);
  rig.module->GetEnergyMeter().Reset();
  EXPECT_DOUBLE_EQ(constModule.GetEnergyMeter().GetEnergy().value(), 0.0);
}

TEST(GaitModuleTest, ExposesTransmission) {
  auto rig = MakeCVTRig();
  const auto& constModule = *rig.module;
  EXPECT_EQ(&rig.module->GetTransmission(), rig.transmission);
  EXPECT_EQ(&constModule.GetTransmission(), rig.transmission);
}

// --- Discrete: torque cut, rev-match, and engagement through the module ---

TEST(GaitModuleTest, DiscreteShiftsUpUnderSpeedThresholds) {
  auto rig = MakeDiscreteRig(
      {}, test::TestDiscreteConfig(),
      std::make_unique<SpeedThresholdPolicy>(std::vector<double>{2.0, 1.0},
                                             std::vector{6.56_fps}));

  RunLoops(*rig.module, {3.28_fps, frc::Rotation2d{}}, 100);
  EXPECT_EQ(rig.transmission->GetGear(), 0);
  EXPECT_NEAR(units::feet_per_second_t{rig.module->GetState().speed}.value(),
              3.28, 0.16);

  bool sawCut = false;
  bool sawRevMatch = false;
  for (int i = 0; i < 200; ++i) {
    rig.module->Periodic();
    rig.module->SetDesiredState({13.12_fps, frc::Rotation2d{}});
    auto mode = rig.transmission->GetDriveCommand().mode;
    sawCut |= mode == DriveMode::kNeutral;
    sawRevMatch |= mode == DriveMode::kRevMatch;
  }
  rig.module->Periodic();

  EXPECT_TRUE(sawCut);
  EXPECT_TRUE(sawRevMatch);
  EXPECT_EQ(rig.transmission->GetGear(), 1);
  EXPECT_EQ(rig.transmission->GetShiftState(), ShiftState::kEngaged);
  EXPECT_NEAR(units::feet_per_second_t{rig.module->GetState().speed}.value(),
              13.12, 0.16);
  ASSERT_TRUE(rig.module->GetEstimatedRatio().has_value());
  EXPECT_NEAR(*rig.module->GetEstimatedRatio(), 1.0, 0.01);
}

TEST(GaitModuleTest, DiscreteShiftsConfirmedByEncoderEstimate) {
  auto discrete = test::TestDiscreteConfig();
  discrete.feedback = ShiftFeedback::kEncoderEstimate;
  auto policy = [] {
    return std::make_unique<SpeedThresholdPolicy>(
        std::vector<double>{2.0, 1.0}, std::vector{6.56_fps});
  };

  // The simulated gear engages within the actuator travel time.
  auto rig = MakeDiscreteRig({}, discrete, policy());
  RunLoops(*rig.module, {13.12_fps, frc::Rotation2d{}}, 200);
  EXPECT_EQ(rig.transmission->GetGear(), 1);
  EXPECT_EQ(rig.transmission->GetFaultCount(), 0);
  EXPECT_EQ(rig.transmission->GetShiftState(), ShiftState::kEngaged);
  EXPECT_NEAR(units::feet_per_second_t{rig.module->GetState().speed}.value(),
              13.12, 0.16);

  // A gear that never engages: under drive, the motor runs away from the
  // wheel and the encoders catch it.
  auto failing = MakeDiscreteRig({}, discrete, policy());
  RunLoops(*failing.module, {3.28_fps, frc::Rotation2d{}}, 100);
  failing.discreteIO->SetFailToEngage(true);
  RunLoops(*failing.module, {13.12_fps, frc::Rotation2d{}}, 30);
  EXPECT_GE(failing.transmission->GetFaultCount(), 1);
  EXPECT_EQ(failing.transmission->GetGear(), 0);
}

TEST(GaitModuleTest, RevMatchBringsMotorToNextGear) {
  auto rig = MakeDiscreteRig();
  RunLoops(*rig.module, {6.56_fps, frc::Rotation2d{}}, 100);

  // Shift to gear 1 with the wheel turning. Run through the torque cut...
  rig.module->SetDesiredState({6.56_fps, frc::Rotation2d{}}, 1.0);
  for (int i = 0; i < 10 && rig.transmission->GetDriveCommand().mode !=
                                DriveMode::kRevMatch;
       ++i) {
    rig.module->Periodic();
    rig.module->SetDesiredState({6.56_fps, frc::Rotation2d{}}, 1.0);
  }
  ASSERT_EQ(rig.transmission->GetDriveCommand().mode, DriveMode::kRevMatch);

  // ...then rev-match in neutral until the 60 ms sim shift engages (the
  // inputs are from the physics step just before engagement).
  for (int i = 0; i < 3; ++i) {
    rig.module->Periodic();
    rig.module->SetDesiredState({6.56_fps, frc::Rotation2d{}}, 1.0);
  }
  EXPECT_EQ(rig.transmission->GetShiftState(), ShiftState::kEngaged);

  const auto& inputs = rig.module->GetInputs();
  double matched = inputs.wheelVelocity.value() *
                   rig.module->GetConfig().fixedReduction * 1.0;
  EXPECT_NEAR(inputs.driveMotorVelocity.value(), matched, 0.1 * matched);
}

TEST(GaitModuleTest, LQIDriveVelocityControllerTracksThroughTheCVT) {
  auto rig = MakeCVTRig();
  auto lqi = test::TestLQIConfig();
  auto controller = std::make_unique<LQIDriveVelocityController>(lqi);
  auto* controllerPtr = controller.get();
  rig.module->SetDriveVelocityController(std::move(controller));

  RunLoops(*rig.module, {9.84_fps, frc::Rotation2d{}}, 200);
  EXPECT_NEAR(units::feet_per_second_t{rig.module->GetState().speed}.value(),
              9.84, 0.16);
  EXPECT_TRUE(controllerPtr->GetGains().isApprox(
      controllerPtr->ComputeGains(rig.module->GetRatio()), 0.05));

  // Stop clears the integrator; nullptr goes back to onboard velocity.
  rig.module->Stop();
  EXPECT_DOUBLE_EQ(controllerPtr->GetIntegral().value(), 0.0);
  rig.module->SetDriveVelocityController(nullptr);
  RunLoops(*rig.module, {6.56_fps, frc::Rotation2d{}}, 150);
  EXPECT_NEAR(units::feet_per_second_t{rig.module->GetState().speed}.value(),
              6.56, 0.16);
}

TEST(GaitModuleTest, LQITorqueCurrentTracksThroughTheCVT) {
  auto rig = MakeCVTRig();
  auto lqi = test::TestLQIConfig();
  lqi.output = DriveOutput::kTorqueCurrent;
  rig.module->SetDriveVelocityController(
      std::make_unique<LQIDriveVelocityController>(lqi));

  RunLoops(*rig.module, {9.84_fps, frc::Rotation2d{}}, 200);
  EXPECT_NEAR(units::feet_per_second_t{rig.module->GetState().speed}.value(),
              9.84, 0.16);
}

TEST(GaitModuleTest, TorqueCurrentNeedsASupportingModuleIO) {
  // Voltage-only hardware, like most non-CTRE motor controllers.
  struct VoltageOnlyIO : ModuleIO {
    void UpdateInputs(ModuleIOInputs&) override {}
    void SetDriveMotorVelocity(units::revolutions_per_minute_t) override {}
    void SetDriveVoltage(units::volt_t) override {}
    void SetDriveNeutral() override {}
    void SetSteerAngle(const frc::Rotation2d&) override {}
    void Stop() override {}
  };
  auto io = std::make_unique<VoltageOnlyIO>();
  EXPECT_FALSE(io->SupportsDriveCurrent());
  EXPECT_THROW(io->SetDriveCurrent(10_A), std::logic_error);

  GaitModule module{GaitModuleConfig{}, std::move(io),
                    std::make_unique<FixedTransmission>(1.0)};
  auto current = test::TestLQIConfig();
  current.output = DriveOutput::kTorqueCurrent;
  EXPECT_THROW(module.SetDriveVelocityController(
                   std::make_unique<LQIDriveVelocityController>(current)),
               std::invalid_argument);
  EXPECT_NO_THROW(module.SetDriveVelocityController(
      std::make_unique<LQIDriveVelocityController>(test::TestLQIConfig())));
}

TEST(GaitModuleTest, LQIDriveVelocityControllerThroughADiscreteShift) {
  auto rig = MakeDiscreteRig(
      {}, test::TestDiscreteConfig(),
      std::make_unique<SpeedThresholdPolicy>(std::vector<double>{2.0, 1.0},
                                             std::vector{6.56_fps}));
  rig.module->SetDriveVelocityController(
      std::make_unique<LQIDriveVelocityController>(test::TestLQIConfig()));

  RunLoops(*rig.module, {13.12_fps, frc::Rotation2d{}}, 250);
  EXPECT_EQ(rig.transmission->GetGear(), 1);
  EXPECT_NEAR(units::feet_per_second_t{rig.module->GetState().speed}.value(),
              13.12, 0.16);
}

TEST(GaitModuleTest, FixedTransmissionBaseline) {
  GaitModuleConfig config;
  auto gearbox = std::make_shared<sim::SimGearbox>();
  GaitModule module{config, std::make_unique<sim::ModuleIOSim>(config, gearbox),
                    std::make_unique<FixedTransmission>(1.0)};

  RunLoops(module, {6.56_fps, frc::Rotation2d{}}, 150);
  EXPECT_NEAR(units::feet_per_second_t{module.GetState().speed}.value(), 6.56,
              0.16);
  EXPECT_DOUBLE_EQ(module.GetRatio(), 1.0);
}

TEST(GaitModuleTest, SendablePublishesTelemetry) {
  auto rig = MakeCVTRig();
  auto& module = *rig.module;

  auto inst = nt::NetworkTableInstance::Create();
  auto table = inst.GetTable("module");
  frc::SendableBuilderImpl builder;
  builder.SetTable(table);
  module.InitSendable(builder);

  module.Periodic();
  builder.Update();
  EXPECT_TRUE(std::isnan(table->GetNumber("Estimated Ratio", 0)));

  RunLoops(module, {6.56_fps, frc::Rotation2d{30_deg}}, 100);
  builder.Update();

  const auto& inputs = module.GetInputs();
  EXPECT_DOUBLE_EQ(table->GetNumber("Speed (ft/s)", -1),
                   units::feet_per_second_t{module.GetState().speed}.value());
  EXPECT_DOUBLE_EQ(table->GetNumber("Angle (deg)", -1),
                   inputs.steerAngle.Degrees().value());
  EXPECT_DOUBLE_EQ(table->GetNumber("Distance (ft)", -1),
                   units::foot_t{module.GetPosition().distance}.value());
  EXPECT_DOUBLE_EQ(table->GetNumber("Ratio", -1), module.GetRatio());
  EXPECT_DOUBLE_EQ(table->GetNumber("Ratio Setpoint", -1),
                   module.GetRatioSetpoint());
  EXPECT_DOUBLE_EQ(table->GetNumber("Estimated Ratio", -1),
                   *module.GetEstimatedRatio());
  EXPECT_EQ(table->GetString("Shift State", ""),
            std::string{ToString(rig.transmission->GetShiftState())});
  EXPECT_DOUBLE_EQ(table->GetNumber("Drive Motor Velocity (RPM)", -1),
                   inputs.driveMotorVelocity.value());
  EXPECT_DOUBLE_EQ(table->GetNumber("Drive Current (A)", -1),
                   inputs.driveCurrent.value());
  EXPECT_DOUBLE_EQ(table->GetNumber("Drive Power (hp)", -1),
                   module.GetEnergyMeter().GetPower().value());
  EXPECT_DOUBLE_EQ(table->GetNumber("Drive Energy (ft-lb)", -1),
                   module.GetEnergyMeter().GetEnergy().value());

  nt::NetworkTableInstance::Destroy(inst);
}

TEST(GaitModuleTest, HoldsTheRatioSetpointWithoutAPolicy) {
  auto gearbox = std::make_shared<sim::SimGearbox>();
  auto cvt = test::TestCVTConfig();
  GaitModuleConfig config;
  auto transmission = std::make_unique<CVTTransmission>(
      cvt, std::make_unique<sim::CVTIOSim>(cvt, gearbox));
  auto* transmissionPtr = transmission.get();
  GaitModule module{config, std::make_unique<sim::ModuleIOSim>(config, gearbox),
                    std::move(transmission)};

  module.Periodic();
  module.SetDesiredState(frc::SwerveModuleState{16.4_fps, frc::Rotation2d{}});
  EXPECT_DOUBLE_EQ(transmissionPtr->GetRatioSetpoint(), cvt.maxRatio);
}

TEST(GaitModuleTest, LeavesTheSendableRegistryWhenDestroyed) {
  auto rig = test::MakeCVTRig();
  const wpi::Sendable* sendable = rig.module.get();
  wpi::SendableRegistry::Add(rig.module.get(), "GaitModuleTest");
  EXPECT_TRUE(wpi::SendableRegistry::Contains(sendable));
  rig.module.reset();
  EXPECT_FALSE(wpi::SendableRegistry::Contains(sendable));
}
