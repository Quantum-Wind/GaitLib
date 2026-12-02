// Copyright (c) 2026 Quantum Wind
// SPDX-License-Identifier: BSD-3-Clause

#pragma once

#include <optional>
#include <vector>

#include <gaitlib/drive/EnergyMeter.h>
#include <units/angular_velocity.h>
#include <units/current.h>
#include <units/power.h>
#include <units/time.h>
#include <units/torque.h>
#include <units/voltage.h>

/** One loop of transmission measurements. */
struct EfficiencySample {
  /** Transmission input shaft speed. */
  units::revolutions_per_minute_t inputSpeed = 0_rpm;
  /** Torque into the input shaft. */
  units::torque::foot_pound_t inputTorque = 0_ftlb;
  /** Transmission output shaft speed. */
  units::revolutions_per_minute_t outputSpeed = 0_rpm;
  /** Torque out of the output shaft (the load cell). */
  units::torque::foot_pound_t outputTorque = 0_ftlb;
  /** Input motor applied voltage, for its electrical power. */
  units::volt_t inputVoltage = 0_V;
  /** Input motor stator current, for its electrical power. */
  units::ampere_t inputCurrent = 0_A;
  /** Time this sample stands for. */
  units::second_t dt = 20_ms;
};

/** Averages over a measurement window. */
struct EfficiencyResult {
  /** Samples in the window. */
  int samples = 0;
  units::revolutions_per_minute_t inputSpeed = 0_rpm;
  units::revolutions_per_minute_t outputSpeed = 0_rpm;
  units::torque::foot_pound_t inputTorque = 0_ftlb;
  units::torque::foot_pound_t outputTorque = 0_ftlb;
  /** Mechanical power into the input shaft. */
  units::horsepower_t inputPower = 0_hp;
  /** Mechanical power out of the output shaft. */
  units::horsepower_t outputPower = 0_hp;
  /** Standard deviation of the output power: how steady the point was. */
  units::horsepower_t outputPowerStdDev = 0_hp;
  /** Input motor electrical power (GaitLib's EnergyMeter). */
  units::horsepower_t electricalPower = 0_hp;
  /**
   * Transmission efficiency, mean output power over mean input power.
   * Nothing without input power.
   */
  std::optional<double> efficiency;
  /**
   * Output power over the input motor's electrical power: transmission and
   * motor together. Nothing without electrical power.
   */
  std::optional<double> systemEfficiency;
  /** Mean input speed over mean output speed. Nothing while stopped. */
  std::optional<double> measuredRatio;
  /**
   * Fraction of the output speed lost against a reference ratio:
   * 1 - reference / measured ratio. 0.1 means the output turns 10% slower
   * than the reference ratio says it should. Nothing without both ratios.
   */
  std::optional<double> slip;
};

/** Slip of `measuredRatio` against `referenceRatio` (see EfficiencyResult). */
std::optional<double> Slip(std::optional<double> measuredRatio,
                           std::optional<double> referenceRatio);

/**
 * Collects samples over a measurement window and averages them.
 *
 * Efficiency is the ratio of the mean powers, not the mean of each sample's
 * ratio, which blows up whenever the input power nears zero.
 */
class EfficiencyMeter {
 public:
  /** Adds one loop's measurements. */
  void Add(const EfficiencySample& sample);

  /** Clears the window. */
  void Reset();

  /** Samples in the window. */
  int GetSampleCount() const { return static_cast<int>(m_samples.size()); }

  /** Time the window covers. */
  units::second_t GetElapsed() const { return m_elapsed; }

  /**
   * Averages over the window so far, with slip against `referenceRatio` (the
   * ratio the transmission is set to) when there is one.
   */
  EfficiencyResult GetResult(
      std::optional<double> referenceRatio = std::nullopt) const;

 private:
  std::vector<EfficiencySample> m_samples;
  gaitlib::EnergyMeter m_energy;
  units::second_t m_elapsed = 0_s;
};
