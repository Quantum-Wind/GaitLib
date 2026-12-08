// Copyright (c) 2026 Quantum Wind
// SPDX-License-Identifier: BSD-3-Clause

// Policy-detail logs for AdvantageScope: runs RatioSearchPolicy,
// SpeedThresholdPolicy and NeuralNetworkPolicy on simulated modules through
// sprints and drive profiles, and logs every policy call (its inputs, the
// ratio it returned, and its internals) next to the module's trace.
//
//   ./gradlew installPolicyDetailLinuxx86-64ReleaseExecutable
//   build/install/policyDetail/linuxx86-64/release/PolicyDetail <out-dir>
//
// Writes <out-dir>/PolicyDetail.wpilog. Layout:
// tools/policy-detail/advantagescope/PolicyDetail.json. The robot and module
// parameters match tools/drive-cycle and are placeholders until CAD.

#include <algorithm>
#include <chrono>
#include <cmath>
#include <cstdio>
#include <filesystem>
#include <functional>
#include <limits>
#include <map>
#include <memory>
#include <string>
#include <utility>
#include <vector>

#include <hal/HALBase.h>
#include <units/math.h>
#include <wpi/DataLog.h>
#include <wpi/DataLogWriter.h>

#include "gaitlib/control/shifting/NeuralNetworkPolicy.h"
#include "gaitlib/control/shifting/PowerBandPolicy.h"
#include "gaitlib/control/shifting/RatioSearchPolicy.h"
#include "gaitlib/control/shifting/SpeedThresholdPolicy.h"
#include "gaitlib/drive/GaitModule.h"
#include "gaitlib/sim/CVTIOSim.h"
#include "gaitlib/sim/DiscreteIOSim.h"
#include "gaitlib/sim/DriveCycleSim.h"
#include "gaitlib/sim/DriveProfileSim.h"
#include "gaitlib/sim/ModuleIOSim.h"
#include "gaitlib/transmission/CVTTransmission.h"
#include "gaitlib/transmission/DiscreteTransmission.h"

using namespace gaitlib;

namespace {

// --- Robot and module parameters (placeholders, as in tools/drive-cycle) ---
constexpr units::pound_t kRobotMass = 115_lb;
constexpr units::ampere_t kCurrentLimit = 80_A;
constexpr units::revolutions_per_minute_t kMaxMotorSpeed = 6000_rpm;
constexpr units::revolutions_per_minute_t kTargetMotorSpeed = 4774.6_rpm;
constexpr units::feet_per_second_t kTopSpeed = 22.97_fps;

GaitModuleConfig GaitGeometry() {
  GaitModuleConfig config;
  config.wheelRadius = 2_in;
  config.fixedReduction = 5.0;
  config.maxWheelSpeed = kTopSpeed;
  return config;
}

CVTTransmissionConfig GaitCVT() { return {0.5, 2.0, kMaxMotorSpeed}; }

const std::vector<double> kTwoSpeedGears{1.6, 0.9};
const std::vector<double> kCVTSteps{2.0, 1.4, 1.0, 0.75};

DriveModel GaitModel() {
  return {GaitGeometry(), frc::DCMotor::KrakenX60(1), kRobotMass / 4,
          kCurrentLimit};
}

sim::ModuleIOSimConstants RobotConstants(const GaitModuleConfig& config) {
  sim::ModuleIOSimConstants constants;
  constants.wheelInertia =
      sim::RobotInertiaPerWheel(kRobotMass, 4, config.wheelRadius);
  constants.driveCurrentLimit = kCurrentLimit;
  return constants;
}

std::unique_ptr<GaitModule> CVTModule(std::unique_ptr<ShiftPolicy> policy,
                                      const ShiftObjective& objective) {
  auto config = GaitGeometry();
  auto cvt = GaitCVT();
  auto gearbox = std::make_shared<sim::SimGearbox>();
  auto module = std::make_unique<GaitModule>(
      config,
      std::make_unique<sim::ModuleIOSim>(config, gearbox,
                                         RobotConstants(config)),
      std::make_unique<CVTTransmission>(
          cvt, std::make_unique<sim::CVTIOSim>(cvt, gearbox)),
      std::move(policy));
  module->SetShiftObjective(objective);
  return module;
}

std::unique_ptr<GaitModule> TwoSpeedModule(std::unique_ptr<ShiftPolicy> policy,
                                           const ShiftObjective& objective) {
  auto config = GaitGeometry();
  DiscreteTransmissionConfig shifter{kTwoSpeedGears, kMaxMotorSpeed};
  auto gearbox = std::make_shared<sim::SimGearbox>();
  auto module = std::make_unique<GaitModule>(
      config,
      std::make_unique<sim::ModuleIOSim>(config, gearbox,
                                         RobotConstants(config)),
      std::make_unique<DiscreteTransmission>(
          shifter, std::make_unique<sim::DiscreteIOSim>(shifter, gearbox)),
      std::move(policy));
  module->SetShiftObjective(objective);
  return module;
}

/**
 * Shift up at 80% of the wheel speed where each ratio runs out of motor, as
 * in the example robot.
 */
std::vector<units::feet_per_second_t> ShiftSpeeds(
    const std::vector<double>& ratios) {
  auto geometry = GaitGeometry();
  std::vector<units::feet_per_second_t> speeds;
  for (size_t i = 0; i + 1 < ratios.size(); ++i) {
    units::feet_per_second_t top = kMaxMotorSpeed /
                                   (geometry.fixedReduction * ratios[i]) *
                                   geometry.wheelRadius / 1_rad;
    speeds.push_back(0.8 * top);
  }
  return speeds;
}

// --- Logging ---

int64_t Timestamp(units::second_t time) {
  // A timestamp of 0 means "now" to DataLog, so the start goes at 1 us.
  return std::max<int64_t>(1,
                           std::llround(units::microsecond_t{time}.value()));
}

/** Creates log entries on first use, keyed by name. */
class Logger {
 public:
  explicit Logger(wpi::log::DataLog& log) : m_log{log} {}

  void Number(const std::string& key, double value, int64_t t) {
    auto& entry = m_numbers[key];
    if (!entry) {
      entry = std::make_unique<wpi::log::DoubleLogEntry>(m_log, key);
    }
    entry->Append(value, t);
  }

  void Array(const std::string& key, const std::vector<double>& values,
             int64_t t) {
    auto& entry = m_arrays[key];
    if (!entry) {
      entry = std::make_unique<wpi::log::DoubleArrayLogEntry>(m_log, key);
    }
    entry->Append(values, t);
  }

  void Text(const std::string& key, std::string_view value, int64_t t) {
    auto& entry = m_strings[key];
    if (!entry) {
      entry = std::make_unique<wpi::log::StringLogEntry>(m_log, key);
    }
    entry->Append(value, t);
  }

  // DataLogWriter deadlocks if its buffers fill between flushes (WPILib
  // 2026: Reserve() calls Flush() while holding the log's lock).
  void Flush() { m_log.Flush(); }

 private:
  wpi::log::DataLog& m_log;
  std::map<std::string, std::unique_ptr<wpi::log::DoubleLogEntry>> m_numbers;
  std::map<std::string, std::unique_ptr<wpi::log::DoubleArrayLogEntry>>
      m_arrays;
  std::map<std::string, std::unique_ptr<wpi::log::StringLogEntry>> m_strings;
};

/** Policy-specific logging, called after every Calculate(). */
using Extra = std::function<void(const ShiftContext&, double ratio, int64_t t,
                                 GaitModule& module)>;

/**
 * Wraps a policy and logs every call under `<prefix>Policy/`. A call in loop
 * k sees the measurements from the end of loop k - 1, so it is logged at
 * (k - 1) * dt, next to the trace sample it read.
 */
class RecordingPolicy : public ShiftPolicy {
 public:
  RecordingPolicy(std::unique_ptr<ShiftPolicy> inner, Logger& logger,
                  std::string prefix, Extra extra = {})
      : m_inner{std::move(inner)},
        m_logger{logger},
        m_prefix{std::move(prefix)},
        m_extra{std::move(extra)} {}

  double Calculate(const ShiftContext& c) override {
    int64_t t = Timestamp(c.dt * m_calls);
    ++m_calls;
    auto start = std::chrono::steady_clock::now();
    double ratio = m_inner->Calculate(c);
    double us = std::chrono::duration<double, std::micro>{
                    std::chrono::steady_clock::now() - start}
                    .count();

    auto p = m_prefix + "Policy/";
    m_logger.Number(p + "Commanded Speed (ft-s)", c.wheelSpeed.value(), t);
    m_logger.Number(p + "Measured Speed (ft-s)", c.measuredWheelSpeed.value(),
                    t);
    m_logger.Number(p + "Motor Speed (RPM)", c.motorVelocity.value(), t);
    m_logger.Number(p + "Current Ratio", c.currentRatio, t);
    m_logger.Number(p + "Battery (V)", c.batteryVoltage.value(), t);
    m_logger.Number(p + "Compute (us)", us, t);
    if (module != nullptr) {
      const auto& transmission = module->GetTransmission();
      // Infinite means the torque end; log what the transmission will use.
      double requested =
          std::isfinite(ratio)
              ? std::clamp(ratio, transmission.GetMinRatio(),
                           transmission.GetMaxRatio())
              : transmission.GetMaxRatio();
      m_logger.Number(p + "Requested Ratio", requested, t);
      m_logger.Number(p + "Ratio Setpoint", transmission.GetRatioSetpoint(),
                      t);
      auto state = transmission.GetShiftState();
      auto mode = transmission.GetDriveCommand().mode;
      m_logger.Text(p + "Shift State", ToString(state), t);
      // Numeric copies for line graphs: 0 engaged, 1 shifting, 2 neutral,
      // 3 fault; and 0 track, 1 rev-match, 2 neutral (torque cut).
      m_logger.Number(p + "Shift State Index", static_cast<double>(state), t);
      m_logger.Number(p + "Drive Mode Index", static_cast<double>(mode), t);
      if (m_extra) {
        m_extra(c, ratio, t, *module);
      }
    }
    m_logger.Flush();
    return ratio;
  }

  /** Set once the module that owns this policy exists. */
  GaitModule* module = nullptr;

 private:
  std::unique_ptr<ShiftPolicy> m_inner;
  Logger& m_logger;
  std::string m_prefix;
  Extra m_extra;
  int m_calls = 0;
};

void LogTrace(Logger& logger, const std::string& prefix,
              const std::vector<sim::DriveCycleSample>& trace) {
  auto append = [&](units::second_t time, const sim::DriveCycleSample& s) {
    int64_t t = Timestamp(time);
    logger.Number(prefix + "Speed (ft-s)", s.speed.value(), t);
    logger.Number(prefix + "Commanded Speed (ft-s)", s.commandedSpeed.value(),
                  t);
    logger.Number(prefix + "Ratio", s.ratio, t);
    logger.Number(prefix + "Current (A)", s.current.value(), t);
    logger.Number(prefix + "Energy (ft-lb)", s.energy.value(), t);
    logger.Number(prefix + "Distance (ft)", s.distance.value(), t);
    logger.Flush();
  };
  if (!trace.empty()) {
    auto rest = trace.front();
    rest.speed = 0_fps;
    rest.distance = 0_ft;
    rest.current = 0_A;
    rest.energy = 0_ftlbf;
    append(0_s, rest);
  }
  for (const auto& s : trace) {
    append(s.time, s);
  }
}

// --- Runs ---

/** One module whose policy is recorded under `prefix`. */
struct Recorded {
  std::string prefix;
  std::unique_ptr<GaitModule> module;
};

using ModuleFactory = std::function<std::unique_ptr<GaitModule>(
    std::unique_ptr<ShiftPolicy>, const ShiftObjective&)>;

Recorded Build(Logger& logger, const std::string& policy,
               const std::string& run, std::unique_ptr<ShiftPolicy> inner,
               const ModuleFactory& factory, const ShiftObjective& objective,
               Extra extra = {}) {
  std::string prefix = "/PolicyDetail/" + policy + "/" + run + "/";
  auto recording = std::make_unique<RecordingPolicy>(std::move(inner), logger,
                                                     prefix, std::move(extra));
  auto* raw = recording.get();
  auto module = factory(std::move(recording), objective);
  raw->module = module.get();
  return {prefix, std::move(module)};
}

void Sprint(Logger& logger, Recorded run) {
  sim::DriveCycleConfig cycle;
  cycle.recordTrace = true;
  auto result = sim::RunDriveCycle(*run.module, cycle);
  LogTrace(logger, run.prefix, result.trace);
  std::printf("%-72s sprint  %6.2f s  %8.1f ft-lb\n", run.prefix.c_str(),
              result.time.value(), result.energy.value());
}

void Profile(Logger& logger, Recorded run,
             const std::vector<sim::DriveProfileSegment>& profile) {
  sim::DriveProfileConfig config;
  config.recordTrace = true;
  auto result = sim::RunDriveProfile(*run.module, profile, config);
  LogTrace(logger, run.prefix, result.trace);
  std::printf("%-72s profile %6.2f s  %8.1f ft-lb  rms %.2f ft/s\n",
              run.prefix.c_str(), result.time.value(), result.energy.value(),
              result.rmsSpeedError.value());
}

std::vector<sim::DriveProfileSegment> Match(int cycles) {
  return sim::MatchCycleProfile(kTopSpeed, cycles);
}

// --- RatioSearchPolicy ---

/**
 * Re-scores every candidate with the policy's own Predict(), the same way
 * RatioSearchPolicy::Calculate() does, and logs the costs and the chosen
 * candidate's prediction. Counts loops where the re-scored choice differs
 * from the ratio the policy returned.
 */
Extra SearchExtra(Logger& logger, const std::string& prefix,
                  const RatioSearchPolicyConfig& config,
                  std::shared_ptr<int> mismatches) {
  auto policy = std::make_shared<RatioSearchPolicy>(config);
  return [&logger, prefix, config, policy, mismatches](
             const ShiftContext& c, double ratio, int64_t t, GaitModule&) {
    auto p = prefix + "Search/";
    auto target = units::math::abs(c.wheelSpeed);
    auto start = units::math::abs(c.measuredWheelSpeed);
    auto available = c.batteryVoltage * (1.0 - config.voltageHeadroom);

    struct Score {
      double cost = 0.0, speedCost = 0.0, energyCost = 0.0;
      units::energy::foot_pound_t energy = 0_ftlbf;
      units::feet_per_second_t endSpeed = 0_fps;
      RatioPrediction first;
    };
    std::vector<double> costs;
    size_t best = 0;
    double bestCost = std::numeric_limits<double>::infinity();
    units::energy::foot_pound_t bestEnergy{
        std::numeric_limits<double>::infinity()};
    std::vector<Score> scores;
    for (size_t i = 0; i < config.candidateRatios.size(); ++i) {
      Score s;
      auto predicted = start;
      for (int k = 0; k < config.horizon; ++k) {
        auto step = policy->Predict(config.candidateRatios[i], predicted,
                                    target, available, c.dt);
        if (k == 0) {
          s.first = step;
        }
        units::feet_per_second_t error = target - step.nextSpeed;
        units::energy::foot_pound_t stepEnergy = step.power * c.dt;
        double speedCost =
            c.objective.speedWeight * error.value() * error.value();
        double energyCost = c.objective.energyWeight * stepEnergy.value();
        s.speedCost += speedCost;
        s.energyCost += energyCost;
        s.cost += speedCost + energyCost;
        s.energy += stepEnergy;
        predicted = step.nextSpeed;
      }
      s.endSpeed = predicted;
      constexpr double kTie = 1e-12;
      if (s.cost < bestCost - kTie ||
          (s.cost <= bestCost + kTie && s.energy < bestEnergy)) {
        best = i;
        bestCost = std::min(s.cost, bestCost);
        bestEnergy = s.energy;
      }
      costs.push_back(s.cost);
      scores.push_back(s);
    }
    if (config.candidateRatios[best] != ratio) {
      ++*mismatches;
    }

    char key[64];
    for (size_t i = 0; i < costs.size(); ++i) {
      std::snprintf(key, sizeof(key), "Cost/%.2f", config.candidateRatios[i]);
      logger.Number(p + key, costs[i], t);
    }
    logger.Array(p + "Candidate Costs", costs, t);
    logger.Array(p + "Candidate Ratios", config.candidateRatios, t);
    const auto& s = scores[best];
    logger.Number(p + "Chosen Index", static_cast<double>(best), t);
    logger.Number(p + "Best Cost", s.cost, t);
    logger.Number(p + "Speed Cost", s.speedCost, t);
    logger.Number(p + "Energy Cost", s.energyCost, t);
    logger.Number(p + "Available Voltage (V)", available.value(), t);
    logger.Number(p + "Predicted Speed (ft-s)", s.endSpeed.value(), t);
    logger.Number(p + "Predicted Voltage (V)", s.first.voltage.value(), t);
    logger.Number(p + "Predicted Current (A)", s.first.current.value(), t);
    logger.Number(p + "Predicted Energy (ft-lb)", s.energy.value(), t);
  };
}

void RunRatioSearch(Logger& logger) {
  const std::string name = "Ratio Search";
  auto mismatches = std::make_shared<int>(0);
  RatioSearchPolicyConfig cvt{
      GaitModel(), RatioSearchPolicyConfig::RatioSweep(GaitCVT().minRatio,
                                                       GaitCVT().maxRatio, 16)};
  RatioSearchPolicyConfig twoSpeed{GaitModel(), kTwoSpeedGears};

  auto build = [&](const std::string& run, const RatioSearchPolicyConfig& c,
                   const ModuleFactory& factory,
                   const ShiftObjective& objective) {
    std::string prefix = "/PolicyDetail/" + name + "/" + run + "/";
    return Build(logger, name, run, std::make_unique<RatioSearchPolicy>(c),
                 factory, objective,
                 SearchExtra(logger, prefix, c, mismatches));
  };

  Sprint(logger, build("CVT, speed, sprint", cvt, CVTModule,
                       ShiftObjective::Speed()));
  Sprint(logger, build("CVT, efficiency, sprint", cvt, CVTModule,
                       ShiftObjective::Efficiency()));
  {
    auto run = build("CVT, speed, sprint, battery reads 10 V", cvt, CVTModule,
                     ShiftObjective::Speed());
    run.module->SetBatteryVoltage(10_V);
    Sprint(logger, std::move(run));
  }
  Profile(logger,
          build("CVT, speed, match", cvt, CVTModule, ShiftObjective::Speed()),
          Match(3));
  Profile(logger,
          build("CVT, efficiency, match", cvt, CVTModule,
                ShiftObjective::Efficiency()),
          Match(3));
  Sprint(logger, build("Two-speed, speed, sprint", twoSpeed, TwoSpeedModule,
                       ShiftObjective::Speed()));
  Profile(logger,
          build("Two-speed, speed, match", twoSpeed, TwoSpeedModule,
                ShiftObjective::Speed()),
          Match(3));
  std::printf("ratio search: %d loops where the re-scored choice differed\n\n",
              *mismatches);
}

// --- SpeedThresholdPolicy ---

Extra ThresholdExtra(Logger& logger, const std::string& prefix,
                     std::vector<double> ratios,
                     std::vector<units::feet_per_second_t> shiftSpeeds,
                     units::feet_per_second_t hysteresis) {
  return [&logger, prefix, ratios, shiftSpeeds, hysteresis](
             const ShiftContext& c, double ratio, int64_t t,
             GaitModule& module) {
    auto p = prefix + "Threshold/";
    size_t index = static_cast<size_t>(
        std::find(ratios.begin(), ratios.end(), ratio) - ratios.begin());
    double nan = std::numeric_limits<double>::quiet_NaN();
    double up = index + 1 < ratios.size()
                    ? (shiftSpeeds[index] + hysteresis / 2.0).value()
                    : nan;
    double down = index > 0 && index < ratios.size()
                      ? (shiftSpeeds[index - 1] - hysteresis / 2.0).value()
                      : nan;
    // The policy reads the commanded speed, not the measured one.
    logger.Number(p + "Speed Used (ft-s)",
                  units::math::abs(c.wheelSpeed).value(), t);
    logger.Number(p + "Step Index", static_cast<double>(index), t);
    logger.Number(p + "Upshift Above (ft-s)", up, t);
    logger.Number(p + "Downshift Below (ft-s)", down, t);
    if (auto* discrete =
            dynamic_cast<DiscreteTransmission*>(&module.GetTransmission())) {
      logger.Number(p + "Engaged Gear", discrete->GetGear(), t);
      logger.Number(p + "Target Gear", discrete->GetTargetGear(), t);
    }
  };
}

void RunSpeedThreshold(Logger& logger) {
  const std::string name = "Speed Threshold";
  const auto hysteresis = 0.98_fps;
  auto build = [&](const std::string& run, const std::vector<double>& ratios,
                   const ModuleFactory& factory) {
    auto shifts = ShiftSpeeds(ratios);
    std::string prefix = "/PolicyDetail/" + name + "/" + run + "/";
    return Build(
        logger, name, run,
        std::make_unique<SpeedThresholdPolicy>(ratios, shifts, hysteresis),
        factory, ShiftObjective::Speed(),
        ThresholdExtra(logger, prefix, ratios, shifts, hysteresis));
  };

  auto shift = ShiftSpeeds(kTwoSpeedGears).front();
  std::printf("two-speed shift speed %.2f ft/s, band %.2f to %.2f\n",
              shift.value(), (shift - hysteresis / 2.0).value(),
              (shift + hysteresis / 2.0).value());

  // Steps of 1 ft/s every 0.4 s up to 22 ft/s and back down.
  std::vector<sim::DriveProfileSegment> ramp;
  for (int v = 0; v <= 22; ++v) {
    ramp.push_back({0.4_s, units::feet_per_second_t{double(v)}});
  }
  for (int v = 21; v >= 0; --v) {
    ramp.push_back({0.4_s, units::feet_per_second_t{double(v)}});
  }
  // Commands inside and outside the band around the two-speed shift speed.
  std::vector<sim::DriveProfileSegment> hover{
      {2_s, 13_fps},  {2_s, shift + 0.15_fps}, {2_s, shift - 0.25_fps},
      {2_s, 9.0_fps}, {2_s, shift + 0.15_fps}, {2_s, 12_fps},
      {1.5_s, 0_fps}};

  Sprint(logger, build("Two-speed, sprint", kTwoSpeedGears, TwoSpeedModule));
  Profile(logger, build("Two-speed, ramp", kTwoSpeedGears, TwoSpeedModule),
          ramp);
  Profile(logger, build("Two-speed, hover", kTwoSpeedGears, TwoSpeedModule),
          hover);
  Profile(logger, build("Two-speed, match", kTwoSpeedGears, TwoSpeedModule),
          Match(3));
  Sprint(logger, build("CVT 4-step, sprint", kCVTSteps, CVTModule));
  Profile(logger, build("CVT 4-step, ramp", kCVTSteps, CVTModule), ramp);
  Profile(logger, build("CVT 4-step, match", kCVTSteps, CVTModule), Match(3));
  std::printf("\n");
}

// --- NeuralNetworkPolicy ---

/**
 * Logs the network's inputs, output and correction, the power-band
 * feedforward it corrects, and whether it trained this loop.
 */
Extra NetworkExtra(Logger& logger, const std::string& prefix,
                   NeuralNetworkPolicy* network,
                   const NeuralNetworkPolicyConfig& config) {
  auto feedforward =
      std::make_shared<PowerBandPolicy>(config.module, config.targetMotorSpeed);
  struct State {
    int steps = 0;
    double lastError = 0.0;
  };
  auto state = std::make_shared<State>();
  return [&logger, prefix, network, config, feedforward, state](
             const ShiftContext& c, double, int64_t t, GaitModule& module) {
    auto p = prefix + "Network/";
    double base = feedforward->Calculate(c);
    double error = (config.targetMotorSpeed -
                    units::math::abs(c.motorVelocity)) /
                   config.errorScale;
    bool stopped = !std::isfinite(base);
    double change = stopped ? 0.0 : error - state->lastError;
    if (!stopped) {
      state->lastError = error;
    }
    int steps = network->GetTrainingSteps();
    bool trained = steps > state->steps;
    state->steps = steps;

    logger.Number(p + "Error", stopped ? 0.0 : error, t);
    logger.Number(p + "Error Change", change, t);
    logger.Number(p + "Output", network->GetCorrection() / config.maxCorrection,
                  t);
    logger.Number(p + "Correction", network->GetCorrection(), t);
    logger.Number(p + "Power-Band Ratio",
                  stopped ? module.GetTransmission().GetMaxRatio() : base, t);
    logger.Number(p + "Training", trained ? 1.0 : 0.0, t);
    logger.Number(p + "Training Steps", steps, t);
    logger.Number(p + "Motor Target (RPM)", config.targetMotorSpeed.value(),
                  t);
    logger.Number(p + "Motor Speed (RPM)",
                  units::math::abs(c.motorVelocity).value(), t);
  };
}

void RunNeuralNetwork(Logger& logger) {
  const std::string name = "Neural Network";
  // The policy is told the fixed reduction is 4.0; the module's is 5.0.
  GaitModuleConfig wrong = GaitGeometry();
  wrong.fixedReduction = 4.0;

  auto build = [&](const std::string& run, const GaitModuleConfig& believed) {
    NeuralNetworkPolicyConfig config{believed, kTargetMotorSpeed};
    auto network = std::make_unique<NeuralNetworkPolicy>(config);
    auto* raw = network.get();
    std::string prefix = "/PolicyDetail/" + name + "/" + run + "/";
    return Build(logger, name, run, std::move(network), CVTModule,
                 ShiftObjective::Speed(),
                 NetworkExtra(logger, prefix, raw, config));
  };
  auto powerBand = [&](const std::string& run,
                       const GaitModuleConfig& believed) {
    return Build(logger, name, run,
                 std::make_unique<PowerBandPolicy>(believed, kTargetMotorSpeed),
                 CVTModule, ShiftObjective::Speed());
  };

  // 40%, 60% and 80% of top speed, 10 s each.
  std::vector<sim::DriveProfileSegment> cruise{{10_s, 0.4 * kTopSpeed},
                                               {10_s, 0.6 * kTopSpeed},
                                               {10_s, 0.8 * kTopSpeed},
                                               {1_s, 0_fps}};

  Sprint(logger, build("Sprint, model exact", GaitGeometry()));
  Profile(logger, build("Match, model exact", GaitGeometry()), Match(3));
  Profile(logger, build("Cruise, model exact", GaitGeometry()), cruise);
  Profile(logger, build("Cruise, reduction off", wrong), cruise);
  Profile(logger, powerBand("Power band only, cruise, reduction off", wrong),
          cruise);
  Profile(logger, build("Match x5, reduction off", wrong), Match(5));
  Profile(logger, powerBand("Power band only, match x5, reduction off", wrong),
          Match(5));
}

}  // namespace

int main(int argc, char** argv) {
  HAL_Initialize(500, 0);
  if (argc < 2) {
    std::fprintf(stderr, "usage: PolicyDetail <out-dir>\n");
    return 1;
  }
  std::filesystem::path outDir = argv[1];
  std::filesystem::create_directories(outDir);
  auto path = outDir / "PolicyDetail.wpilog";
  std::error_code error;
  wpi::log::DataLogWriter log{path.string(), error};
  if (error) {
    std::fprintf(stderr, "can't write %s: %s\n", path.c_str(),
                 error.message().c_str());
    return 1;
  }
  Logger logger{log};
  RunRatioSearch(logger);
  RunSpeedThreshold(logger);
  RunNeuralNetwork(logger);
  log.Flush();
  std::printf("\nwrote %s\n", path.c_str());
  return 0;
}
