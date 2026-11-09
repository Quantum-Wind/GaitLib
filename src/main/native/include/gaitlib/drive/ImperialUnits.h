// Copyright (c) 2026 Quantum Wind
// SPDX-License-Identifier: BSD-3-Clause

#pragma once

#include <units/angular_velocity.h>
#include <units/area.h>
#include <units/base.h>
#include <units/current.h>
#include <units/mass.h>
#include <units/time.h>
#include <units/voltage.h>

namespace gaitlib {

/**
 * Moment of inertia in lb-ft^2, which WPILib's units library doesn't define.
 * Converts implicitly to and from units::kilogram_square_meter_t.
 */
using pound_square_foot_t = units::unit_t<
    units::compound_unit<units::mass::pounds, units::area::square_feet>>;

/** Velocity loop gain: volts per RPM of velocity error. */
using volts_per_rpm_t = units::unit_t<units::compound_unit<
    units::volts, units::inverse<units::revolutions_per_minute>>>;

/** Velocity loop gain: amps per RPM of velocity error. */
using amps_per_rpm_t = units::unit_t<units::compound_unit<
    units::amperes, units::inverse<units::revolutions_per_minute>>>;

/** A rate such as a motor's back-EMF decay. */
using per_second_t = units::unit_t<units::inverse<units::seconds>>;

}  // namespace gaitlib
