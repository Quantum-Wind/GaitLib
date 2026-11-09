// Copyright (c) 2026 Quantum Wind
// SPDX-License-Identifier: BSD-3-Clause

#include <stdexcept>
#include <vector>

#include <gtest/gtest.h>

#include "TestModules.h"
#include "gaitlib/control/shifting/RatioSearchPolicy.h"

using namespace gaitlib;

namespace {
ShiftContext State(units::feet_per_second_t commanded,
                   units::feet_per_second_t measured,
                   units::volt_t battery = 12_V,
                   ShiftObjective objective = ShiftObjective::Speed()) {
  ShiftContext context;
  context.wheelSpeed = commanded;
  context.measuredWheelSpeed = measured;
  context.batteryVoltage = battery;
  context.objective = objective;
  return context;
}
}  // namespace

TEST(RatioSearchPolicyTest, RatioSweep) {
  EXPECT_EQ(RatioSearchPolicyConfig::RatioSweep(0.5, 2.0, 1),
            std::vector<double>{0.5});
  EXPECT_EQ(RatioSearchPolicyConfig::RatioSweep(1.0, 2.0, 3),
            (std::vector<double>{1.0, 1.5, 2.0}));
}

TEST(RatioSearchPolicyTest, NeedsCandidates) {
  auto config = test::TestSearchConfig();
  config.candidateRatios.clear();
  EXPECT_THROW(RatioSearchPolicy{config}, std::invalid_argument);

  auto noHorizon = test::TestSearchConfig();
  noHorizon.horizon = 0;
  EXPECT_THROW(RatioSearchPolicy{noHorizon}, std::invalid_argument);
}

TEST(RatioSearchPolicyTest, PredictsOneLoop) {
  auto config = test::TestSearchConfig();
  RatioSearchPolicy policy{config};

  // Holding speed takes only rolling resistance: little current.
  auto cruise = policy.Predict(1.0, 9.84_fps, 9.84_fps, 12_V, 20_ms);
  EXPECT_NEAR(cruise.nextSpeed.value(), 9.84, 1e-9);
  EXPECT_GT(cruise.current.value(), 0.0);
  EXPECT_LT(cruise.current.value(), 5.0);
  EXPECT_NEAR(units::watt_t{cruise.power}.value(),
              cruise.voltage.value() * cruise.current.value(), 1e-9);

  // A launch is current-limited.
  auto launch = policy.Predict(1.0, 0_fps, 13.12_fps, 12_V, 20_ms);
  EXPECT_DOUBLE_EQ(launch.current.value(), config.model.currentLimit.value());
  EXPECT_GT(launch.nextSpeed.value(), 0.0);
  EXPECT_LT(launch.nextSpeed.value(), 13.12);

  // Too fast for the voltage: the motor can't hold the speed.
  auto overspeed = policy.Predict(2.0, 16.4_fps, 16.4_fps, 12_V, 20_ms);
  EXPECT_DOUBLE_EQ(overspeed.voltage.value(), 12.0);
  EXPECT_LT(overspeed.nextSpeed.value(), 16.4);
}

TEST(RatioSearchPolicyTest, SpeedObjectiveLaunchesAtTheTorqueEnd) {
  RatioSearchPolicy ascending{test::TestSearchConfig()};
  EXPECT_DOUBLE_EQ(ascending.Calculate(State(13.12_fps, 0_fps)), 2.0);

  auto config = test::TestSearchConfig();
  config.candidateRatios = {2.0, 1.0, 0.5};
  RatioSearchPolicy descending{config};
  EXPECT_DOUBLE_EQ(descending.Calculate(State(13.12_fps, 0_fps)), 2.0);
}

TEST(RatioSearchPolicyTest, BreaksTiesByEnergy) {
  // Standing still, every ratio tracks perfectly; the torque end is cheapest.
  auto config = test::TestSearchConfig();
  config.candidateRatios = {2.0, 1.0};
  RatioSearchPolicy descending{config};
  EXPECT_DOUBLE_EQ(descending.Calculate(State(0_fps, 0_fps)), 2.0);
  config.candidateRatios = {1.0, 2.0};
  RatioSearchPolicy ascending{config};
  EXPECT_DOUBLE_EQ(ascending.Calculate(State(0_fps, 0_fps)), 2.0);
}

TEST(RatioSearchPolicyTest, CruisesAtTheCheapestRatioUnderHeadroom) {
  auto config = test::TestSearchConfig();
  RatioSearchPolicy policy{config};
  double ratio = policy.Calculate(State(13.12_fps, 13.12_fps));

  EXPECT_LT(ratio, 2.0);
  EXPECT_GT(ratio, 0.5);
  auto prediction =
      policy.Predict(ratio, 13.12_fps, 13.12_fps, 12_V * 0.8, 20_ms);
  EXPECT_LE(prediction.voltage.value(), 12.0 * 0.8);
  EXPECT_NEAR(prediction.nextSpeed.value(), 13.12, 1e-9);
  // The next ratio up can't hold the speed under the headroom.
  auto above =
      policy.Predict(ratio + 0.1, 13.12_fps, 13.12_fps, 12_V * 0.8, 20_ms);
  EXPECT_LT(above.nextSpeed.value(), 13.12 - 1e-6);
}

TEST(RatioSearchPolicyTest, BacksOffOnLowBattery) {
  RatioSearchPolicy policy{test::TestSearchConfig()};
  EXPECT_LT(policy.Calculate(State(13.12_fps, 13.12_fps, 8_V)),
            policy.Calculate(State(13.12_fps, 13.12_fps)));
}

TEST(RatioSearchPolicyTest, FallsBackToTheFastestRatio) {
  // Nothing holds 65.6 ft/s: take the ratio that loses the least speed.
  RatioSearchPolicy policy{test::TestSearchConfig()};
  EXPECT_DOUBLE_EQ(policy.Calculate(State(65.62_fps, 65.62_fps)), 0.5);
}

TEST(RatioSearchPolicyTest, EnergyWeightTradesSpeedForEnergy) {
  auto config = test::TestSearchConfig();
  RatioSearchPolicy policy{config};
  double fast = policy.Calculate(State(16.4_fps, 6.56_fps));
  double cheap = policy.Calculate(
      State(16.4_fps, 6.56_fps, 12_V, ShiftObjective{1.0, 146.0}));
  EXPECT_NE(fast, cheap);

  // Over the horizon, the speed choice gets closer to 16.4 ft/s and the energy
  // choice uses less energy.
  struct Rollout {
    units::feet_per_second_t speed = 6.56_fps;
    double energy = 0.0;
  };
  auto rollout = [&](double ratio) {
    Rollout result;
    for (int k = 0; k < config.horizon; ++k) {
      auto step =
          policy.Predict(ratio, result.speed, 16.4_fps, 12_V * 0.8, 20_ms);
      result.speed = step.nextSpeed;
      result.energy += step.power.value() * 0.02;
    }
    return result;
  };
  auto fastRollout = rollout(fast);
  auto cheapRollout = rollout(cheap);
  EXPECT_GT(fastRollout.speed, cheapRollout.speed);
  EXPECT_LT(cheapRollout.energy, fastRollout.energy);
}
