// Copyright (c) 2026 Quantum Wind
// SPDX-License-Identifier: BSD-3-Clause

#pragma once

#include <optional>
#include <string>
#include <string_view>

#include <units/angular_velocity.h>
#include <units/current.h>
#include <units/time.h>
#include <units/voltage.h>

/** Settings for the two-speed shift test. */
struct ShiftTestConfig {
  /**
   * Servo position (0..1) of low gear: home, where the test starts and ends.
   */
  double lowGearPosition;
  /** Servo position (0..1) of high gear. */
  double highGearPosition;
  /** Open-loop input voltage while in gear. */
  units::volt_t inputVoltage;
  /**
   * Time in each gear: before the upshift, between the upshift and the
   * downshift, and after the downshift.
   */
  units::second_t holdTime;
  /**
   * Each shift's torque cut: the input coasts while the servo moves to the
   * new gear, then the voltage comes back.
   */
  units::second_t torqueCutTime;
  /**
   * Time at the start with the servo sent home (low gear) and the input off,
   * so the test always starts from there.
   */
  units::second_t homeTime;
};

/** The shift test's steps, in order. */
enum class ShiftTestStep {
  kHome,
  kLowGear,
  kUpshift,
  kHighGear,
  kDownshift,
  kLowGearAgain,
  kDone,
};

/** Name of a step, for the dashboard and the summary. */
std::string_view ShiftTestStepName(ShiftTestStep step);

/** What the bench does this loop. */
struct ShiftTestCommand {
  /** Servo position (0..1). */
  double servoPosition;
  /** Input voltage, or nothing to let the input coast (torque cut, done). */
  std::optional<units::volt_t> inputVoltage;
};

/** The input motor in one gear, over the second half of its hold. */
struct GearReading {
  units::revolutions_per_minute_t speed = 0_rpm;
  units::ampere_t current = 0_A;
};

/**
 * Two-speed shift test (autonomous), open-loop: the input motor alone at a
 * fixed voltage, with no load motor or load cell. It first sends the servo
 * home (low gear) with the input off for homeTime, then holds low gear for
 * holdTime, upshifts, holds high gear for holdTime, downshifts, and holds low
 * gear again for holdTime.
 *
 * Each shift is a torque cut: the input coasts and the servo moves to the new
 * gear's position, and after torqueCutTime the voltage comes back. Without an
 * output speed there's no rev-match or gear check, so it records what the
 * input does: its speed and current in each gear, and how long it takes after
 * each shift to get back to the speed it had before.
 */
class ShiftTestSequencer {
 public:
  /**
   * @throws std::invalid_argument if holdTime, torqueCutTime or homeTime
   *         isn't positive.
   */
  explicit ShiftTestSequencer(const ShiftTestConfig& config);

  /**
   * Advances one loop of `dt` with the input's speed and stator current, and
   * returns what to do.
   */
  ShiftTestCommand Update(units::second_t dt,
                          units::revolutions_per_minute_t inputSpeed,
                          units::ampere_t inputCurrent);

  ShiftTestStep GetStep() const { return m_step; }
  bool IsDone() const { return m_step == ShiftTestStep::kDone; }
  /** Time since the current step started. */
  units::second_t GetStepTime() const { return m_stepTime; }

  /** The input in a gear step, once the second half of its hold has data. */
  std::optional<GearReading> GetReading(ShiftTestStep step) const;

  /**
   * After the shift into `step` (kHighGear or kLowGearAgain), how long the
   * input took to get back to 95% of the speed it held in the gear before.
   */
  std::optional<units::second_t> GetRecoveryTime(ShiftTestStep step) const;

  /** The results, one line per step. */
  std::string FormatSummary() const;

 private:
  struct Mean {
    double speed = 0.0;
    double current = 0.0;
    int count = 0;
  };

  units::second_t StepLength(ShiftTestStep step) const;
  double PositionFor(ShiftTestStep step) const;
  static int GearIndex(ShiftTestStep step);

  ShiftTestConfig m_config;
  ShiftTestStep m_step = ShiftTestStep::kHome;
  units::second_t m_stepTime = 0_s;
  // kLowGear, kHighGear, kLowGearAgain.
  Mean m_means[3];
  std::optional<units::second_t> m_recovery[3];
};
