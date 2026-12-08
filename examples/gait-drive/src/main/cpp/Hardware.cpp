// Copyright (c) 2026 Quantum Wind
// SPDX-License-Identifier: BSD-3-Clause

#include "Hardware.h"

#include <array>
#include <optional>
#include <stdexcept>
#include <string>
#include <utility>
#include <vector>

#include <frc/RobotBase.h>
#include <frc/system/plant/DCMotor.h>
#include <gaitlib/control/shifting/MPCPolicy.h>
#include <gaitlib/control/shifting/ManualPolicy.h>
#include <gaitlib/control/shifting/NeuralNetworkPolicy.h>
#include <gaitlib/control/shifting/PowerBandPolicy.h>
#include <gaitlib/control/shifting/RatioSearchPolicy.h>
#include <gaitlib/control/shifting/SpeedThresholdPolicy.h>
#include <gaitlib/hardware/CVTIOServo.h>
#include <gaitlib/hardware/DiscreteIOServo.h>
#include <gaitlib/phoenix6/GyroIOPigeon2.h>
#include <gaitlib/phoenix6/ModuleIOTalonFX.h>
#include <gaitlib/sim/CVTIOSim.h>
#include <gaitlib/sim/DiscreteIOSim.h>
#include <gaitlib/sim/DriveCycleSim.h>
#include <gaitlib/sim/ModuleIOSim.h>
#include <gaitlib/transmission/CVTIO.h>
#include <gaitlib/transmission/DiscreteIO.h>

using namespace gaitlib;

namespace {

// --- Robot parameters (placeholders) ---

constexpr units::pound_t kRobotMass = 115_lb;
constexpr int kModuleCount = 4;
constexpr units::ampere_t kDriveCurrentLimit = 80_A;
/** Fastest the drive motor may spin. */
constexpr units::revolutions_per_minute_t kMaxMotorSpeed = 6000_rpm;
/** Drive motor speed the rule-based policies hold (near peak power). */
constexpr units::revolutions_per_minute_t kTargetMotorSpeed = 4774.6_rpm;

// --- Shifting actuators (placeholders for the real mechanisms) ---

/** Servo pulse range at either end of the travel; check the servo's datasheet.
 */
constexpr units::microsecond_t kServoMinPulse = 1000_us;
constexpr units::microsecond_t kServoMaxPulse = 2000_us;

/** CVT moved by a servo, with a potentiometer reading its position. */
std::unique_ptr<CVTIO> MakeCVTIO(int index) {
  hardware::ServoConfig servo{index, kServoMinPulse, kServoMaxPulse};
  // Pot reads 0.5 V at one end of the travel and 4.5 V at the other.
  servo.feedback = hardware::ServoFeedbackConfig{
      hardware::ServoFeedbackConfig::Type::kAnalog, index, 0.5, 4.5};
  // Ratio across the servo's travel: measure it on the mechanism.
  return std::make_unique<hardware::CVTIOServo>(hardware::CVTIOServoConfig{
      servo, {{0.0, CVTConfig().maxRatio}, {1.0, CVTConfig().minRatio}}});
}

/**
 * Shifter moved by a servo with no sensor; MakeRealModule() has the
 * transmission confirm engagement from the encoders.
 */
std::unique_ptr<DiscreteIO> MakeDiscreteIO(int index) {
  return std::make_unique<hardware::DiscreteIOServo>(
      hardware::DiscreteIOServoConfig{
          hardware::ServoConfig{index, kServoMinPulse, kServoMaxPulse},
          /*gearPositions=*/{0.2, 0.8}, /*positionTolerance=*/0.05});
}

// --- Module construction ---

std::unique_ptr<Transmission> MakeSimTransmission(
    Mechanism mechanism, std::shared_ptr<sim::SimGearbox> gearbox) {
  if (mechanism == Mechanism::kCVT) {
    return std::make_unique<CVTTransmission>(
        CVTConfig(), std::make_unique<sim::CVTIOSim>(CVTConfig(), gearbox));
  }
  return std::make_unique<DiscreteTransmission>(
      TwoSpeedConfig(),
      std::make_unique<sim::DiscreteIOSim>(TwoSpeedConfig(), gearbox));
}

std::unique_ptr<GaitModule> MakeSimModule(Mechanism mechanism) {
  auto config = ModuleGeometry();
  auto gearbox = std::make_shared<sim::SimGearbox>();
  auto transmission = MakeSimTransmission(mechanism, gearbox);
  // Match the drive-cycle tool: the wheel carries a quarter of the robot, and
  // the drive motor runs at the robot's stator limit.
  sim::ModuleIOSimConstants constants;
  constants.wheelInertia =
      sim::RobotInertiaPerWheel(kRobotMass, kModuleCount, config.wheelRadius);
  constants.driveCurrentLimit = kDriveCurrentLimit;
  return std::make_unique<GaitModule>(
      config, std::make_unique<sim::ModuleIOSim>(config, gearbox, constants),
      std::move(transmission));
}

std::unique_ptr<GaitModule> MakeRealModule(Mechanism mechanism, int index) {
  phoenix6::ModuleIOTalonFXConfig io;
  io.driveMotorId = 10 * (index + 1);
  io.steerMotorId = 10 * (index + 1) + 1;
  io.steerEncoderId = 10 * (index + 1) + 2;
  io.wheelEncoderId = 10 * (index + 1) + 3;
  // Volts by default. With Phoenix Pro, kTorqueCurrent runs the drive in amps
  // (VelocityTorqueCurrentFOC); retune driveKP/driveKV in amps if you switch.
  io.driveVelocityOutput = DriveOutput::kVoltage;

  std::unique_ptr<Transmission> transmission;
  if (mechanism == Mechanism::kCVT) {
    transmission =
        std::make_unique<CVTTransmission>(CVTConfig(), MakeCVTIO(index));
  } else {
    // The servo shifter has no gear sensor: confirm gears from the encoders.
    auto config = TwoSpeedConfig();
    config.feedback = ShiftFeedback::kEncoderEstimate;
    transmission =
        std::make_unique<DiscreteTransmission>(config, MakeDiscreteIO(index));
  }
  return std::make_unique<GaitModule>(
      ModuleGeometry(), std::make_unique<phoenix6::ModuleIOTalonFX>(io),
      std::move(transmission));
}

}  // namespace

std::string_view MechanismName(Mechanism mechanism) {
  return mechanism == Mechanism::kCVT ? "CVT" : "Geared";
}

GaitModuleConfig ModuleGeometry() {
  GaitModuleConfig config;
  config.wheelRadius = 2_in;
  config.fixedReduction = 5.0;
  config.maxWheelSpeed = 19.69_fps;
  return config;
}

CVTTransmissionConfig CVTConfig() {
  CVTTransmissionConfig config{/*minRatio=*/0.5, /*maxRatio=*/2.0,
                               /*maxMotorSpeed=*/kMaxMotorSpeed};
  config.interlocks.maxShiftCurrent = 120_A;
  return config;
}

DiscreteTransmissionConfig TwoSpeedConfig() {
  DiscreteTransmissionConfig config{/*gearRatios=*/{1.6, 0.9},
                                    /*maxMotorSpeed=*/kMaxMotorSpeed};
  config.interlocks.maxShiftCurrent = 120_A;
  return config;
}

std::unique_ptr<GaitDrive> MakeDrive(Mechanism mechanism,
                                     std::unique_ptr<ShiftPolicy> policy) {
  bool simulation = frc::RobotBase::IsSimulation();
  std::array<std::unique_ptr<GaitModule>, 4> modules;
  for (int i = 0; i < 4; ++i) {
    modules[i] =
        simulation ? MakeSimModule(mechanism) : MakeRealModule(mechanism, i);
  }
  std::unique_ptr<GyroIO> gyro;
  if (!simulation) {
    gyro = std::make_unique<phoenix6::GyroIOPigeon2>(1);
  }

  GaitDriveConfig config;
  config.maxModuleSpeed = ModuleGeometry().maxWheelSpeed;
  return std::make_unique<GaitDrive>(config, std::move(modules),
                                     std::move(gyro), std::move(policy));
}

PolicyOption FindPolicy(Mechanism mechanism, std::string_view name) {
  for (auto& option : ShiftPolicies(mechanism)) {
    if (option.name == name) {
      return option;
    }
  }
  throw std::out_of_range{"no shift policy named " + std::string{name}};
}

std::vector<PolicyOption> ShiftPolicies(Mechanism mechanism) {
  bool cvt = mechanism == Mechanism::kCVT;
  // The ratios the mechanism can reach, torque end (highest) first.
  std::vector<double> ratios =
      cvt ? std::vector<double>{CVTConfig().maxRatio, 1.25,
                                CVTConfig().minRatio}
          : TwoSpeedConfig().gearRatios;
  double minRatio = ratios.back();
  double maxRatio = ratios.front();
  DriveModel model{ModuleGeometry(), frc::DCMotor::KrakenX60(1),
                   kRobotMass / kModuleCount, kDriveCurrentLimit};

  return {
      // Model-based: the GaitMode's objective (speed or efficiency) decides
      // what they aim for.
      {"Ratio search",
       [=] {
         RatioSearchPolicyConfig search{
             model, cvt ? RatioSearchPolicyConfig::RatioSweep(minRatio,
                                                              maxRatio, 16)
                        : ratios};
         return std::make_unique<RatioSearchPolicy>(search);
       }},
      {"MPC",
       [=] {
         return std::make_unique<MPCPolicy>(
             MPCPolicyConfig{model, minRatio, maxRatio});
       }},
      // Rule-based: always aim for speed.
      {"Power band",
       [] {
         return std::make_unique<PowerBandPolicy>(ModuleGeometry(),
                                                  kTargetMotorSpeed);
       }},
      {"Speed threshold",
       [=] {
         // Shift up at 80% of the speed where each ratio runs out of motor.
         auto geometry = ModuleGeometry();
         std::vector<units::feet_per_second_t> shiftSpeeds;
         for (size_t i = 0; i + 1 < ratios.size(); ++i) {
           units::feet_per_second_t topSpeed =
               kMaxMotorSpeed / (geometry.fixedReduction * ratios[i]) *
               geometry.wheelRadius / 1_rad;
           shiftSpeeds.push_back(0.8 * topSpeed);
         }
         return std::make_unique<SpeedThresholdPolicy>(ratios, shiftSpeeds);
       }},
      {"Neural network",
       [] {
         return std::make_unique<NeuralNetworkPolicy>(
             NeuralNetworkPolicyConfig{ModuleGeometry(), kTargetMotorSpeed});
       }},
      {"Manual (fixed 1.0)",
       [] { return std::make_unique<ManualPolicy>(1.0); }},
  };
}
