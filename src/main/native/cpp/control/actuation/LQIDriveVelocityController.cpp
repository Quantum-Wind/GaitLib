// Copyright (c) 2026 Quantum Wind
// SPDX-License-Identifier: BSD-3-Clause

#include "gaitlib/control/actuation/LQIDriveVelocityController.h"

#include <algorithm>
#include <cmath>

#include <frc/controller/LinearQuadraticRegulator.h>
#include <units/math.h>

namespace gaitlib {

LQIDriveVelocityController::LQIDriveVelocityController(
    const LQIDriveVelocityControllerConfig& config)
    : m_config{config} {}

Eigen::RowVector2d LQIDriveVelocityController::ComputeGains(
    std::optional<double> ratio) const {
  const auto& motor = m_config.motor;
  pound_square_foot_t inertia = m_config.motorInertia;
  if (ratio) {
    double reduction = m_config.module.fixedReduction * *ratio;
    inertia += m_config.wheelInertia / (reduction * reduction);
  }

  // d(omega)/dt = a * omega + b * u, augmented with
  // z = integral of (omega - setpoint) dt. The LQR only takes plain numbers:
  // omega in RPM, z in revolutions, and u in volts or amps.
  using RPMPerSecondPerVolt =
      units::unit_t<units::compound_unit<units::revolutions_per_minute,
                                         units::inverse<units::seconds>,
                                         units::inverse<units::volts>>>;
  using RPMPerSecondPerAmp =
      units::unit_t<units::compound_unit<units::revolutions_per_minute,
                                         units::inverse<units::seconds>,
                                         units::inverse<units::amperes>>>;
  bool current = m_config.output == DriveOutput::kTorqueCurrent;
  per_second_t a{0.0};
  double b = RPMPerSecondPerAmp{motor.Kt * 1_rad / inertia}.value();
  if (!current) {
    a = -motor.Kt * 1_rad / (motor.R * motor.Kv * inertia);
    b = RPMPerSecondPerVolt{motor.Kt * 1_rad / (motor.R * inertia)}.value();
  }
  const double revolutionsPerSecondPerRPM =
      units::turns_per_second_t{1_rpm}.value();
  frc::Matrixd<2, 2> A{{a.value(), 0.0}, {revolutionsPerSecondPerRPM, 0.0}};
  frc::Matrixd<2, 1> B{{b}, {0.0}};

  using Lqr = frc::LinearQuadraticRegulator<2, 1>;
  Lqr::StateArray stateTolerances{m_config.velocityTolerance.value(),
                                  m_config.integralTolerance.value()};
  Lqr::InputArray inputLimits{Limit()};
  Lqr lqr{A, B, stateTolerances, inputLimits, m_config.module.loopPeriod};
  return lqr.K();
}

bool LQIDriveVelocityController::NeedsReschedule(
    std::optional<double> ratio) const {
  if (!m_scheduled || ratio.has_value() != m_scheduledRatio.has_value()) {
    return true;
  }
  return ratio &&
         std::abs(*ratio - *m_scheduledRatio) > m_config.rescheduleTolerance;
}

double LQIDriveVelocityController::Limit() const {
  return m_config.output == DriveOutput::kTorqueCurrent
             ? m_config.maxCurrent.value()
             : m_config.maxVoltage.value();
}

DriveEffort LQIDriveVelocityController::Calculate(
    units::revolutions_per_minute_t setpoint,
    units::revolutions_per_minute_t measured, std::optional<double> ratio) {
  if (NeedsReschedule(ratio)) {
    m_gains = ComputeGains(ratio);
    m_scheduled = true;
    m_scheduledRatio = ratio;
  }

  units::revolutions_per_minute_t error = measured - setpoint;
  units::turn_t integral = m_integral + error * m_config.module.loopPeriod;
  bool current = m_config.output == DriveOutput::kTorqueCurrent;
  units::volt_t feedforward = 0_V;
  if (!current) {
    feedforward = setpoint / m_config.motor.Kv;
  }
  // The gains come from the LQR as plain numbers, per RPM and per revolution.
  double output = feedforward.value() - m_gains(0) * error.value() -
                  m_gains(1) * integral.value();

  double limit = Limit();
  if (std::abs(output) <= limit) {
    m_integral = integral;  // only integrate while unsaturated (anti-windup)
  }
  output = std::clamp(output, -limit, limit);
  if (current) {
    return units::ampere_t{output};
  }
  return units::volt_t{output};
}

void LQIDriveVelocityController::Reset() { m_integral = 0_tr; }

}  // namespace gaitlib
