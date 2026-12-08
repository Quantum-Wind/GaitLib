// Copyright (c) 2026 Quantum Wind
// SPDX-License-Identifier: BSD-3-Clause

// Drive-cycle analysis for the engineering report: sprints each module
// configuration over the same distance and prints time, energy, and peak
// current, so ratios and shift policies can be compared against the MK5n
// baseline. Then runs each one through the same match-like drive profile
// (sprint, cruise, stop, reverse, creep) and prints energy, speed tracking,
// and how much the ratio moved. With an output directory, also writes one CSV
// trace per run and cycle, and every run into DriveCycle.wpilog for
// AdvantageScope (layout: tools/drive-cycle/advantagescope/DriveCycle.json).
//
//   ./gradlew installDriveCycleLinuxx86-64ReleaseExecutable
//   build/install/driveCycle/linuxx86-64/release/DriveCycle [out-dir]
//   [distance-ft]
//
// The Gait geometry below is a placeholder; fill it in from CAD.

#include <algorithm>
#include <cctype>
#include <cmath>
#include <chrono>
#include <cstdio>
#include <cstdlib>
#include <filesystem>
#include <fstream>
#include <functional>
#include <memory>
#include <optional>
#include <string>
#include <utility>
#include <vector>

#include <frc/geometry/Pose2d.h>
#include <hal/HALBase.h>
#include <wpi/DataLog.h>
#include <wpi/DataLogWriter.h>

#include "gaitlib/control/actuation/LQIDriveVelocityController.h"
#include "gaitlib/control/shifting/MPCPolicy.h"
#include "gaitlib/control/shifting/NeuralNetworkPolicy.h"
#include "gaitlib/control/shifting/PowerBandPolicy.h"
#include "gaitlib/control/shifting/RatioSearchPolicy.h"
#include "gaitlib/drive/GaitModule.h"
#include "gaitlib/sim/CVTIOSim.h"
#include "gaitlib/sim/DiscreteIOSim.h"
#include "gaitlib/sim/DriveCycleSim.h"
#include "gaitlib/sim/DriveProfileSim.h"
#include "gaitlib/sim/ModuleIOSim.h"
#include "gaitlib/transmission/CVTTransmission.h"
#include "gaitlib/transmission/DiscreteTransmission.h"
#include "gaitlib/transmission/FixedTransmission.h"

using namespace gaitlib;

namespace {

// --- Robot and module parameters (placeholders) ---
constexpr units::pound_t kRobotMass = 115_lb;  // 115 lb, R103
constexpr units::ampere_t kCurrentLimit = 80_A;
constexpr units::revolutions_per_minute_t kMaxMotorSpeed = 6000_rpm;
constexpr units::revolutions_per_minute_t kTargetMotorSpeed = 4774.6_rpm;
constexpr int kMatchCycles = 3;

// --- AdvantageScope race lanes: raced runs start side by side on the field ---
constexpr units::foot_t kRaceStartX = 7_ft;
constexpr units::foot_t kFirstLaneY = 1.5_ft;
constexpr units::foot_t kLaneSpacing = 2.9_ft;

GaitModuleConfig GaitGeometry() {
  GaitModuleConfig config;
  config.wheelRadius = 2_in;
  config.fixedReduction = 5.0;
  config.maxWheelSpeed = 22.97_fps;
  return config;
}

CVTTransmissionConfig GaitCVT() { return {0.5, 2.0, kMaxMotorSpeed}; }

DiscreteTransmissionConfig GaitDiscrete() {
  return {{1.6, 0.9}, kMaxMotorSpeed};
}

// --- Runs ---

/** Wraps a policy to measure how long each Calculate() takes. */
class TimedPolicy : public ShiftPolicy {
 public:
  explicit TimedPolicy(std::unique_ptr<ShiftPolicy> inner)
      : m_inner{std::move(inner)} {}

  double Calculate(const ShiftContext& context) override {
    auto start = std::chrono::steady_clock::now();
    double ratio = m_inner->Calculate(context);
    double ms =
        std::chrono::duration<double, std::milli>{
            std::chrono::steady_clock::now() - start}
            .count();
    total += ms;
    worst = std::max(worst, ms);
    ++calls;
    return ratio;
  }

  double total = 0.0;
  double worst = 0.0;
  int calls = 0;

 private:
  std::unique_ptr<ShiftPolicy> m_inner;
};

struct Run {
  std::string name;
  std::function<std::unique_ptr<GaitModule>(TimedPolicy*&)> build;
  /** Give this run a lane on the AdvantageScope field. */
  bool race = false;
};

std::unique_ptr<ShiftPolicy> Timed(std::unique_ptr<ShiftPolicy> policy,
                                   TimedPolicy*& timer) {
  auto timed = std::make_unique<TimedPolicy>(std::move(policy));
  timer = timed.get();
  return timed;
}

sim::ModuleIOSimConstants RobotConstants(const GaitModuleConfig& config) {
  sim::ModuleIOSimConstants constants;
  constants.wheelInertia =
      sim::RobotInertiaPerWheel(kRobotMass, 4, config.wheelRadius);
  constants.driveCurrentLimit = kCurrentLimit;
  return constants;
}

std::unique_ptr<GaitModule> FixedModule(const GaitModuleConfig& config,
                                        double ratio) {
  // FixedTransmission has no IO to drive the sim gearbox, so set it here.
  auto gearbox = std::make_shared<sim::SimGearbox>();
  gearbox->engagedRatio = ratio;
  return std::make_unique<GaitModule>(
      config,
      std::make_unique<sim::ModuleIOSim>(config, gearbox,
                                         RobotConstants(config)),
      std::make_unique<FixedTransmission>(ratio));
}

std::unique_ptr<GaitModule> CVTModule(
    std::unique_ptr<ShiftPolicy> policy,
    const ShiftObjective& objective = ShiftObjective::Speed(),
    DriveOutput onboardLoop = DriveOutput::kVoltage) {
  auto config = GaitGeometry();
  auto cvt = GaitCVT();
  auto gearbox = std::make_shared<sim::SimGearbox>();
  auto constants = RobotConstants(config);
  constants.driveVelocityOutput = onboardLoop;
  auto module = std::make_unique<GaitModule>(
      config, std::make_unique<sim::ModuleIOSim>(config, gearbox, constants),
      std::make_unique<CVTTransmission>(
          cvt, std::make_unique<sim::CVTIOSim>(cvt, gearbox)),
      std::move(policy));
  module->SetShiftObjective(objective);
  return module;
}

DriveModel GaitModel() {
  return {GaitGeometry(), frc::DCMotor::KrakenX60(1), kRobotMass / 4,
          kCurrentLimit};
}

std::unique_ptr<ShiftPolicy> PowerBand() {
  return std::make_unique<PowerBandPolicy>(GaitGeometry(), kTargetMotorSpeed);
}

std::unique_ptr<ShiftPolicy> RatioSearch() {
  RatioSearchPolicyConfig config{
      GaitModel(), RatioSearchPolicyConfig::RatioSweep(GaitCVT().minRatio,
                                                       GaitCVT().maxRatio, 16)};
  return std::make_unique<RatioSearchPolicy>(config);
}

std::unique_ptr<ShiftPolicy> MPC() {
  MPCPolicyConfig config{GaitModel(), GaitCVT().minRatio, GaitCVT().maxRatio};
  return std::make_unique<MPCPolicy>(config);
}

std::unique_ptr<GaitModule> DiscreteModule(
    std::unique_ptr<ShiftPolicy> policy) {
  auto config = GaitGeometry();
  auto shifter = GaitDiscrete();
  auto gearbox = std::make_shared<sim::SimGearbox>();
  return std::make_unique<GaitModule>(
      config,
      std::make_unique<sim::ModuleIOSim>(config, gearbox,
                                         RobotConstants(config)),
      std::make_unique<DiscreteTransmission>(
          shifter, std::make_unique<sim::DiscreteIOSim>(shifter, gearbox)),
      std::move(policy));
}

LQIDriveVelocityControllerConfig LQIConfig(
    DriveOutput output = DriveOutput::kVoltage) {
  auto constants = RobotConstants(GaitGeometry());
  LQIDriveVelocityControllerConfig config{
      GaitGeometry(), constants.driveMotor, constants.driveMotorInertia,
      constants.wheelInertia, kCurrentLimit};
  config.output = output;
  return config;
}

std::vector<Run> Runs() {
  std::vector<Run> runs;
  runs.push_back({"MK5n R3 (baseline)", [](TimedPolicy*&) {
                    return FixedModule(sim::Mk5nR3Config(), 1.0);
                  }, true});
  runs.push_back({"MK5n R1", [](TimedPolicy*&) {
                    return FixedModule(sim::Mk5nR1Config(), 1.0);
                  }, true});
  for (double ratio : RatioSearchPolicyConfig::RatioSweep(
           GaitCVT().minRatio, GaitCVT().maxRatio, 7)) {
    char name[64];
    std::snprintf(name, sizeof(name), "Gait fixed %.2f", ratio);
    runs.push_back({name,
                    [ratio](TimedPolicy*&) {
                      return FixedModule(GaitGeometry(), ratio);
                    },
                    std::abs(ratio - 0.75) < 1e-9});
  }
  runs.push_back({"Gait CVT, power band", [](TimedPolicy*& timer) {
                    return CVTModule(Timed(PowerBand(), timer));
                  }, true});
  runs.push_back({"Gait CVT, search (speed)", [](TimedPolicy*& timer) {
                    return CVTModule(Timed(RatioSearch(), timer));
                  }, true});
  runs.push_back({"Gait CVT, search (effic.)", [](TimedPolicy*& timer) {
                    return CVTModule(Timed(RatioSearch(), timer),
                                     ShiftObjective::Efficiency());
                  }, true});
  runs.push_back({"Gait CVT, neural network", [](TimedPolicy*& timer) {
                    NeuralNetworkPolicyConfig config{GaitGeometry(),
                                                     kTargetMotorSpeed};
                    return CVTModule(Timed(
                        std::make_unique<NeuralNetworkPolicy>(config), timer));
                  },
                  true});
  runs.push_back({"Gait CVT, MPC (speed)", [](TimedPolicy*& timer) {
                    return CVTModule(Timed(MPC(), timer));
                  }, true});
  runs.push_back({"Gait CVT, MPC (effic.)", [](TimedPolicy*& timer) {
                    return CVTModule(Timed(MPC(), timer),
                                     ShiftObjective::Efficiency());
                  }, true});
  runs.push_back(
      {"Gait CVT, power band + LQI", [](TimedPolicy*& timer) {
         auto module = CVTModule(Timed(PowerBand(), timer));
         module->SetDriveVelocityController(
             std::make_unique<LQIDriveVelocityController>(LQIConfig()));
         return module;
       }});
  runs.push_back({"Gait CVT, PB, onboard amps", [](TimedPolicy*& timer) {
                    return CVTModule(Timed(PowerBand(), timer),
                                     ShiftObjective::Speed(),
                                     DriveOutput::kTorqueCurrent);
                  }});
  runs.push_back({"Gait CVT, PB + LQI amps", [](TimedPolicy*& timer) {
                    auto module = CVTModule(Timed(PowerBand(), timer));
                    module->SetDriveVelocityController(
                        std::make_unique<LQIDriveVelocityController>(
                            LQIConfig(DriveOutput::kTorqueCurrent)));
                    return module;
                  }});
  runs.push_back({"Gait 2-speed, power band", [](TimedPolicy*& timer) {
                    return DiscreteModule(Timed(PowerBand(), timer));
                  }, true});
  return runs;
}

std::string Slug(const std::string& name) {
  std::string slug;
  for (char c : name) {
    if (std::isalnum(static_cast<unsigned char>(c))) {
      slug += static_cast<char>(std::tolower(static_cast<unsigned char>(c)));
    } else if (!slug.empty() && slug.back() != '-') {
      slug += '-';
    }
  }
  while (!slug.empty() && slug.back() == '-') {
    slug.pop_back();
  }
  return slug;
}

void WriteTrace(const std::filesystem::path& path,
                const std::vector<sim::DriveCycleSample>& trace) {
  std::ofstream out{path};
  out << "time_s,distance_ft,speed_fps,commanded_fps,ratio,current_a,"
         "energy_ftlb\n";
  for (const auto& s : trace) {
    out << s.time.value() << ',' << s.distance.value() << ',' << s.speed.value()
        << ',' << s.commandedSpeed.value() << ',' << s.ratio << ','
        << s.current.value() << ',' << s.energy.value() << '\n';
  }
}

/** Where a raced run starts on the field. */
frc::Pose2d LaneStart(int lane) {
  return {kRaceStartX, kFirstLaneY + kLaneSpacing * lane, frc::Rotation2d{}};
}

/**
 * Writes one run's trace under `prefix`, with the keys the example robot
 * publishes, so the same AdvantageScope tabs read both. With a `start`, also
 * logs a Pose that drives the trace's distance along +x from there.
 */
void LogTrace(wpi::log::DataLog& log, const std::string& prefix,
              const std::vector<sim::DriveCycleSample>& trace,
              std::optional<frc::Pose2d> start) {
  wpi::log::DoubleLogEntry speed{log, prefix + "Speed (ft-s)"};
  wpi::log::DoubleLogEntry commanded{log, prefix + "Commanded Speed (ft-s)"};
  wpi::log::DoubleLogEntry ratio{log, prefix + "Ratio"};
  wpi::log::DoubleLogEntry current{log, prefix + "Current (A)"};
  wpi::log::DoubleLogEntry energy{log, prefix + "Energy (ft-lb)"};
  wpi::log::DoubleLogEntry distance{log, prefix + "Distance (ft)"};
  std::optional<wpi::log::StructLogEntry<frc::Pose2d>> pose;
  if (start) {
    pose.emplace(log, prefix + "Pose");
  }
  auto append = [&](units::second_t time, const sim::DriveCycleSample& s) {
    // A timestamp of 0 means "now" to DataLog, so the start goes at 1 us.
    int64_t t = std::max<int64_t>(
        1, std::llround(units::microsecond_t{time}.value()));
    speed.Append(s.speed.value(), t);
    commanded.Append(s.commandedSpeed.value(), t);
    ratio.Append(s.ratio, t);
    current.Append(s.current.value(), t);
    energy.Append(s.energy.value(), t);
    distance.Append(s.distance.value(), t);
    if (pose) {
      pose->Append(
          frc::Pose2d{start->X() + s.distance, start->Y(), frc::Rotation2d{}},
          t);
    }
  };
  if (!trace.empty()) {
    // At rest at the start, so every robot appears in its lane at t = 0.
    auto rest = trace.front();
    rest.speed = 0_fps;
    rest.distance = 0_ft;
    rest.current = 0_A;
    rest.energy = 0_ftlbf;
    append(0_s, rest);
  }
  for (const auto& s : trace) {
    append(s.time, s);
    // DataLogWriter deadlocks if its buffers fill between flushes (WPILib
    // 2026: Reserve() calls Flush() while holding the log's lock).
    log.Flush();
  }
}

std::string Timing(const TimedPolicy* timer) {
  char timing[32] = "-";
  if (timer != nullptr && timer->calls > 0) {
    std::snprintf(timing, sizeof(timing), "%.3f / %.3f",
                  timer->total / timer->calls, timer->worst);
  }
  return timing;
}

}  // namespace

int main(int argc, char** argv) {
  HAL_Initialize(500, 0);

  std::filesystem::path outDir = argc > 1 ? argv[1] : "";
  sim::DriveCycleConfig cycle;
  if (argc > 2) {
    cycle.distance = units::foot_t{std::atof(argv[2])};
  }
  cycle.recordTrace = !outDir.empty();
  std::optional<wpi::log::DataLogWriter> log;
  if (!outDir.empty()) {
    std::filesystem::create_directories(outDir);
    std::error_code error;
    log.emplace((outDir / "DriveCycle.wpilog").string(), error);
    if (error) {
      std::fprintf(stderr, "can't write %s: %s\n",
                   (outDir / "DriveCycle.wpilog").c_str(),
                   error.message().c_str());
      return 1;
    }
  }

  std::printf("%.1f ft sprint, %.0f lb robot, %.0f A stator limit\n\n",
              units::foot_t{cycle.distance}.value(), kRobotMass.value(),
              kCurrentLimit.value());
  std::printf("%-28s %8s %10s %10s %10s %8s %22s\n", "configuration", "time(s)",
              "energy(ft-lb)", "peak(A)", "vmax(ft/s)", "vs MK5n",
              "policy ms (avg/max)");

  units::second_t baseline = 0_s;
  int lane = 0;
  for (const auto& run : Runs()) {
    TimedPolicy* timer = nullptr;
    auto module = run.build(timer);
    auto result = sim::RunDriveCycle(*module, cycle);
    if (baseline == 0_s) {
      baseline = result.time;
    }
    std::printf(
        "%-28s %8.3f %10.2f %10.1f %10.2f %+7.1f%% %22s%s\n", run.name.c_str(),
        result.time.value(), result.energy.value(), result.peakCurrent.value(),
        result.peakSpeed.value(),
        100.0 *
            units::dimensionless::scalar_t{(result.time - baseline) / baseline}
                .value(),
        Timing(timer).c_str(), result.completed ? "" : "  (timed out)");
    if (!outDir.empty()) {
      WriteTrace(outDir / (Slug(run.name) + ".csv"), result.trace);
      LogTrace(*log, "/DriveCycle/Sprint/" + run.name + "/", result.trace,
               run.race ? std::optional{LaneStart(lane)} : std::nullopt);
    }
    lane += run.race ? 1 : 0;
  }

  // Every configuration gets the same commands, at the Gait module's top speed.
  const auto profileSpeed = GaitGeometry().maxWheelSpeed;
  auto profile = sim::MatchCycleProfile(profileSpeed, kMatchCycles);
  sim::DriveProfileConfig profileConfig;
  profileConfig.recordTrace = !outDir.empty();

  std::printf("\n%d match cycles (sprint, cruise, stop, reverse, creep) to "
              "%.2f ft/s\n\n",
              kMatchCycles, profileSpeed.value());
  std::printf("%-28s %10s %10s %8s %12s %12s %22s\n", "configuration",
              "energy(ft-lb)", "peak(A)", "vs MK5n", "rms err(ft/s)",
              "ratio travel", "policy ms (avg/max)");

  units::energy::foot_pound_t baselineEnergy = 0_ftlbf;
  lane = 0;
  for (const auto& run : Runs()) {
    TimedPolicy* timer = nullptr;
    auto module = run.build(timer);
    auto result = sim::RunDriveProfile(*module, profile, profileConfig);
    if (baselineEnergy == 0_ftlbf) {
      baselineEnergy = result.energy;
    }
    std::printf(
        "%-28s %10.2f %10.1f %+7.1f%% %12.2f %12.2f %22s\n", run.name.c_str(),
        result.energy.value(), result.peakCurrent.value(),
        100.0 * units::dimensionless::scalar_t{
                    (result.energy - baselineEnergy) / baselineEnergy}
                    .value(),
        result.rmsSpeedError.value(), result.ratioTravel,
        Timing(timer).c_str());
    if (!outDir.empty()) {
      WriteTrace(outDir / (Slug(run.name) + "-match.csv"), result.trace);
      LogTrace(*log, "/DriveCycle/Match/" + run.name + "/", result.trace,
               run.race ? std::optional{LaneStart(lane)} : std::nullopt);
    }
    lane += run.race ? 1 : 0;
  }
  return 0;
}
