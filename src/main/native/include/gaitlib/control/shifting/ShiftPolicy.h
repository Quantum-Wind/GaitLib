// Copyright (c) 2026 Quantum Wind
// SPDX-License-Identifier: BSD-3-Clause

#pragma once

#include <units/angular_velocity.h>
#include <units/time.h>
#include <units/velocity.h>
#include <units/voltage.h>

#include "gaitlib/control/shifting/ShiftObjective.h"

namespace gaitlib {

/** What a ShiftPolicy knows when it picks a ratio. */
struct ShiftContext {
  /** Commanded wheel speed (signed). */
  units::feet_per_second_t wheelSpeed = 0_fps;
  /** Ratio the transmission is running through now. */
  double currentRatio = 1.0;
  /** Battery voltage, for policies that adapt to a sagging battery. */
  units::volt_t batteryVoltage = 12_V;
  /** Time since the previous call. */
  units::second_t dt = 20_ms;
  /** Measured wheel speed (signed). */
  units::feet_per_second_t measuredWheelSpeed = 0_fps;
  /** Measured drive motor velocity (signed). */
  units::revolutions_per_minute_t motorVelocity = 0_rpm;
  /** What to optimize for. Rule-based policies ignore it. */
  ShiftObjective objective = ShiftObjective::Speed();
};

/**
 * Decides which ratio the robot wants: the method. What the ratio is chosen
 * for (the objective) comes in ShiftContext::objective, so one method serves
 * every GaitMode.
 *
 * Policies return a ratio in the GaitLib convention and don't need to know
 * the mechanism: the Transmission clamps it to its range, and a discrete
 * shifter maps it to a gear. So one policy works for every mechanism.
 */
class ShiftPolicy {
 public:
  virtual ~ShiftPolicy() = default;

  /** The wanted ratio. May be outside the mechanism's range, or infinite. */
  virtual double Calculate(const ShiftContext& context) = 0;
};

}  // namespace gaitlib
