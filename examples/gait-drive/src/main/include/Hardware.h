// Copyright (c) 2026 Quantum Wind
// SPDX-License-Identifier: BSD-3-Clause

// Builds the drivetrain for either mechanism, on hardware or in simulation.
// Every value here is a placeholder: fill them in from CAD and wiring.

#pragma once

#include <functional>
#include <memory>
#include <string>
#include <string_view>
#include <vector>

#include <gaitlib/control/shifting/ShiftPolicy.h>
#include <gaitlib/drive/GaitDrive.h>
#include <gaitlib/drive/GaitModuleConfig.h>
#include <gaitlib/transmission/CVTTransmission.h>
#include <gaitlib/transmission/DiscreteTransmission.h>

/** Which shifting concept the robot is running. */
enum class Mechanism { kCVT, kTwoSpeed };

/** Short name of a Mechanism, for telemetry and dashboard keys. */
std::string_view MechanismName(Mechanism mechanism);

/** Module geometry shared by both concepts. */
gaitlib::GaitModuleConfig ModuleGeometry();

/** CVT range for the continuous concept. */
gaitlib::CVTTransmissionConfig CVTConfig();

/** Gears for the discrete concept. */
gaitlib::DiscreteTransmissionConfig TwoSpeedConfig();

/** A shift policy the robot can run, by name. */
struct PolicyOption {
  /** Name shown on the dashboard. */
  std::string name;
  /** Builds a fresh instance (policies keep state between loops). */
  std::function<std::unique_ptr<gaitlib::ShiftPolicy>()> make;
};

/**
 * Every GaitLib shift policy, set up for `mechanism`. The first one (ratio
 * search) is the default.
 */
std::vector<PolicyOption> ShiftPolicies(Mechanism mechanism);

/**
 * A four-module GaitDrive with `mechanism`, shifted by `policy`: simulated
 * when running in simulation, TalonFX/CANcoder/Pigeon 2 plus servo actuators
 * otherwise.
 */
std::unique_ptr<gaitlib::GaitDrive> MakeDrive(
    Mechanism mechanism, std::unique_ptr<gaitlib::ShiftPolicy> policy);

/**
 * The option named `name` from ShiftPolicies(mechanism).
 * @throws std::out_of_range if there is none.
 */
PolicyOption FindPolicy(Mechanism mechanism, std::string_view name);
