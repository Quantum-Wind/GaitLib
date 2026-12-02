// Copyright (c) 2026 Quantum Wind
// SPDX-License-Identifier: BSD-3-Clause

#pragma once

#include <optional>

#include <frc/simulation/PWMSim.h>
#include <gaitlib/drive/ImperialUnits.h>
#include <units/angular_velocity.h>
#include <units/time.h>
#include <units/torque.h>
#include <units/voltage.h>

#include "BenchConstants.h"
#include "Dynamometer.h"
#include "LoadCellIOSim.h"

/** Physical constants of the simulated bench. */
struct BenchSimConstants {
  /** Inertia on the transmission input shaft (motor, coupling, gears). */
  gaitlib::pound_square_foot_t inputInertia{0.05};
  /** Inertia on the transmission output shaft. */
  gaitlib::pound_square_foot_t outputInertia{0.05};
  /**
   * The simulated transmission's efficiency; the sweep should measure this
   * back.
   */
  double efficiency = 0.9;
  /** First-order lag of the shifting servo. */
  units::second_t servoTimeConstant = 0.08_s;
  /** Raw load cell reading at zero force (an ADC's offset). */
  double loadCellZero = 50000.0;
  /**
   * Most torque the simulated transmission passes to its output before it
   * slips: past it, the shafts turn independently with this torque between
   * them. Above every load the efficiency tests use, so only the
   * traction-limit sweep finds it.
   */
  units::torque::foot_pound_t tractionTorque{0.6};
};

/**
 * Simulated bench: two shafts coupled through the transmission at the ratio
 * the shifting servo selects, with a known efficiency.
 *
 * Reads the motors' torque currents and the servo's PWM, and writes the
 * motors' rotor velocity and position and the load cell's reading. The load
 * cell reads the load motor's reaction torque. A two-speed between gears is
 * in neutral: the shafts turn independently. Asked to carry more than
 * tractionTorque, the transmission slips until the shafts' speeds match
 * through the ratio again.
 */
class BenchSim {
 public:
  BenchSim(Mechanism mechanism, Dynamometer& dynamometer,
           LoadCellIOSim& loadCell, const BenchSimConstants& constants = {});

  /** Advances the simulation by `dt`. */
  void Update(units::second_t dt);

  /** Ratio engaged in the simulation, or nothing in neutral. */
  std::optional<double> GetEngagedRatio() const;

 private:
  void Step(units::second_t dt);

  Mechanism m_mechanism;
  Dynamometer& m_dynamometer;
  BenchSimConstants m_constants;
  frc::sim::PWMSim m_servoPwm{bench::kServoChannel};
  LoadCellIOSim& m_loadCell;

  double m_servoPosition;
  units::radians_per_second_t m_inputSpeed{0};
  units::radians_per_second_t m_outputSpeed{0};
  std::optional<double> m_lastRatio;
  bool m_slipping = false;
};
