// Copyright (c) 2026 Quantum Wind
// SPDX-License-Identifier: BSD-3-Clause

// Builders for simulated modules shared by the tests.

#pragma once

#include <memory>
#include <utility>

#include <frc/kinematics/SwerveModuleState.h>

#include "gaitlib/control/actuation/LQIDriveVelocityController.h"
#include "gaitlib/control/shifting/DriveModel.h"
#include "gaitlib/control/shifting/NeuralNetworkPolicy.h"
#include "gaitlib/control/shifting/PowerBandPolicy.h"
#include "gaitlib/control/shifting/RatioSearchPolicy.h"
#include "gaitlib/drive/GaitModule.h"
#include "gaitlib/sim/CVTIOSim.h"
#include "gaitlib/sim/DiscreteIOSim.h"
#include "gaitlib/sim/DriveCycleSim.h"
#include "gaitlib/sim/ModuleIOSim.h"
#include "gaitlib/transmission/CVTTransmission.h"
#include "gaitlib/transmission/DiscreteTransmission.h"

namespace gaitlib::test {

/** The hardware the tests run against. */
inline constexpr units::revolutions_per_minute_t kTargetMotorSpeed = 4774.6_rpm;

inline CVTTransmissionConfig TestCVTConfig() { return {0.5, 2.0, 6000_rpm}; }

inline DiscreteTransmissionConfig TestDiscreteConfig() {
  return {{2.0, 1.0}, 6000_rpm};
}

inline DriveModel TestDriveModel(const GaitModuleConfig& module = {},
                                 units::ampere_t currentLimit = 80_A) {
  return {module, frc::DCMotor::KrakenX60(1), 28.75_lb, currentLimit};
}

inline RatioSearchPolicyConfig TestSearchConfig() {
  return {TestDriveModel(), RatioSearchPolicyConfig::RatioSweep(0.5, 2.0, 16)};
}

inline LQIDriveVelocityControllerConfig TestLQIConfig() {
  return {GaitModuleConfig{}, frc::DCMotor::KrakenX60(1),
          pound_square_foot_t{0.002373}, pound_square_foot_t{0.5933}, 80_A};
}

inline NeuralNetworkPolicyConfig TestNetworkConfig() {
  return {GaitModuleConfig{}, kTargetMotorSpeed};
}

/** Sim constants for a 115 lb robot at an 80 A stator limit, on `config`. */
inline sim::ModuleIOSimConstants RobotConstants(
    const GaitModuleConfig& config) {
  sim::ModuleIOSimConstants constants;
  constants.wheelInertia =
      sim::RobotInertiaPerWheel(115_lb, 4, config.wheelRadius);
  constants.driveCurrentLimit = 80_A;
  return constants;
}

inline std::unique_ptr<ShiftPolicy> OrPowerBand(
    std::unique_ptr<ShiftPolicy> policy, const GaitModuleConfig& config) {
  if (policy) {
    return policy;
  }
  return std::make_unique<PowerBandPolicy>(config, kTargetMotorSpeed);
}

struct CVTRig {
  std::unique_ptr<GaitModule> module;
  sim::CVTIOSim* cvtIO;
  CVTTransmission* transmission;
};

inline CVTRig MakeCVTRig(const GaitModuleConfig& config = {},
                         const CVTTransmissionConfig& cvt = TestCVTConfig(),
                         std::unique_ptr<ShiftPolicy> policy = nullptr,
                         const sim::ModuleIOSimConstants& constants = {}) {
  auto gearbox = std::make_shared<sim::SimGearbox>();
  auto cvtIO = std::make_unique<sim::CVTIOSim>(cvt, gearbox);
  auto* cvtIOPtr = cvtIO.get();
  auto transmission = std::make_unique<CVTTransmission>(cvt, std::move(cvtIO));
  auto* transmissionPtr = transmission.get();
  auto module = std::make_unique<GaitModule>(
      config, std::make_unique<sim::ModuleIOSim>(config, gearbox, constants),
      std::move(transmission), OrPowerBand(std::move(policy), config));
  return {std::move(module), cvtIOPtr, transmissionPtr};
}

struct DiscreteRig {
  std::unique_ptr<GaitModule> module;
  sim::DiscreteIOSim* discreteIO;
  DiscreteTransmission* transmission;
};

inline DiscreteRig MakeDiscreteRig(
    const GaitModuleConfig& config = {},
    const DiscreteTransmissionConfig& discrete = TestDiscreteConfig(),
    std::unique_ptr<ShiftPolicy> policy = nullptr,
    const sim::ModuleIOSimConstants& constants = {}) {
  auto gearbox = std::make_shared<sim::SimGearbox>();
  auto discreteIO = std::make_unique<sim::DiscreteIOSim>(discrete, gearbox);
  auto* discreteIOPtr = discreteIO.get();
  auto transmission =
      std::make_unique<DiscreteTransmission>(discrete, std::move(discreteIO));
  auto* transmissionPtr = transmission.get();
  auto module = std::make_unique<GaitModule>(
      config, std::make_unique<sim::ModuleIOSim>(config, gearbox, constants),
      std::move(transmission), OrPowerBand(std::move(policy), config));
  return {std::move(module), discreteIOPtr, transmissionPtr};
}

/** Runs `loops` control loops at `state`, then reads sensors once more. */
inline void RunLoops(GaitModule& module, const frc::SwerveModuleState& state,
                     int loops) {
  for (int i = 0; i < loops; ++i) {
    module.Periodic();
    module.SetDesiredState(state);
  }
  module.Periodic();
}

/** A policy that records what it was asked and returns a fixed ratio. */
class RecordingPolicy : public ShiftPolicy {
 public:
  explicit RecordingPolicy(double ratio) : m_ratio{ratio} {}

  double Calculate(const ShiftContext& context) override {
    last = context;
    ++calls;
    return m_ratio;
  }

  ShiftContext last;
  int calls = 0;

 private:
  double m_ratio;
};

}  // namespace gaitlib::test
