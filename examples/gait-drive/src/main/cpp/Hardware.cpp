// Copyright (c) 2026 Quantum Wind
// SPDX-License-Identifier: BSD-3-Clause

#include "Hardware.h"

#include <array>
#include <optional>
#include <utility>
#include <vector>

#include <frc/AnalogPotentiometer.h>
#include <frc/DigitalInput.h>
#include <frc/RobotBase.h>
#include <frc/Servo.h>
#include <frc/system/plant/DCMotor.h>
#include <gaitlib/control/shifting/MPCPolicy.h>
#include <gaitlib/control/shifting/ManualPolicy.h>
#include <gaitlib/control/shifting/NeuralNetworkPolicy.h>
#include <gaitlib/control/shifting/PowerBandPolicy.h>
#include <gaitlib/control/shifting/RatioSearchPolicy.h>
#include <gaitlib/control/shifting/SpeedThresholdPolicy.h>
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

// --- Example shifting actuators (placeholders for the real mechanisms) ---

/** CVT moved by a servo, with a potentiometer reading the ratio. */
class CVTIOServo : public CVTIO {
 public:
  CVTIOServo(int servoChannel, int potChannel,
             const CVTTransmissionConfig& config)
      : m_servo{servoChannel},
        // Pot reads 0..1 across the travel from minRatio to maxRatio.
        m_pot{potChannel, 1.0, 0.0},
        m_config{config} {}

  void UpdateInputs(CVTIOInputs& inputs) override {
    inputs.connected = true;
    inputs.actuatorPosition = m_pot.Get();
    inputs.ratio =
        m_config.minRatio +
        inputs.actuatorPosition * (m_config.maxRatio - m_config.minRatio);
  }
  void SetRatio(double ratio) override {
    m_servo.Set((ratio - m_config.minRatio) /
                (m_config.maxRatio - m_config.minRatio));
  }
  void Stop() override { m_servo.SetDisabled(); }

 private:
  frc::Servo m_servo;
  frc::AnalogPotentiometer m_pot;
  CVTTransmissionConfig m_config;
};

/** Shifter moved by a servo, with a limit switch per gear. */
class DiscreteIOServo : public DiscreteIO {
 public:
  DiscreteIOServo(int servoChannel, std::array<int, 2> gearSwitchChannels)
      : m_servo{servoChannel},
        m_gearSwitches{frc::DigitalInput{gearSwitchChannels[0]},
                       frc::DigitalInput{gearSwitchChannels[1]}} {}

  void UpdateInputs(DiscreteIOInputs& inputs) override {
    inputs.connected = true;
    inputs.actuatorPosition = m_servo.Get();
    inputs.engagedGear.reset();
    for (int gear = 0; gear < static_cast<int>(m_gearSwitches.size()); ++gear) {
      if (!m_gearSwitches[gear].Get()) {  // switches pull low when made
        inputs.engagedGear = gear;
      }
    }
  }
  void SetGear(int gear) override { m_servo.Set(gear == 0 ? 0.2 : 0.8); }
  void Stop() override { m_servo.SetDisabled(); }

 private:
  frc::Servo m_servo;
  std::array<frc::DigitalInput, 2> m_gearSwitches;
};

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
    transmission = std::make_unique<CVTTransmission>(
        CVTConfig(), std::make_unique<CVTIOServo>(index, index, CVTConfig()));
  } else {
    transmission = std::make_unique<DiscreteTransmission>(
        TwoSpeedConfig(),
        std::make_unique<DiscreteIOServo>(
            index, std::array<int, 2>{2 * index, 2 * index + 1}));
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
