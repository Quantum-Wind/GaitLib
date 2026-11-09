// Copyright (c) 2026 Quantum Wind
// SPDX-License-Identifier: BSD-3-Clause

#pragma once

#include <optional>

#include <Eigen/Core>
#include <frc/system/plant/DCMotor.h>
#include <units/current.h>
#include <units/moment_of_inertia.h>
#include <units/voltage.h>

#include "gaitlib/drive/ImperialUnits.h"
#include "gaitlib/control/actuation/DriveVelocityController.h"
#include "gaitlib/drive/GaitModuleConfig.h"

namespace gaitlib {

/** Plant model and tuning for LQIDriveVelocityController. */
struct LQIDriveVelocityControllerConfig {
  /** A plant model of the robot's own hardware. */
  LQIDriveVelocityControllerConfig(const GaitModuleConfig& module,
                                   const frc::DCMotor& motor,
                                   pound_square_foot_t motorInertia,
                                   pound_square_foot_t wheelInertia,
                                   units::ampere_t maxCurrent)
      : module{module},
        motor{motor},
        wheelInertia{wheelInertia},
        motorInertia{motorInertia},
        maxCurrent{maxCurrent} {}

  /** Module geometry (fixed reduction and loop period). */
  GaitModuleConfig module;

  /** Drive motor model. */
  frc::DCMotor motor;

  /**
   * Output as voltage (default) or torque current. The plant model, gains,
   * feedforward, and limit follow it.
   */
  DriveOutput output = DriveOutput::kVoltage;

  /**
   * Robot inertia reflected to one wheel; sim::RobotInertiaPerWheel()
   * computes it from robot mass.
   */
  pound_square_foot_t wheelInertia;

  /** Inertia of the motor rotor and everything spinning with it. */
  pound_square_foot_t motorInertia;

  /** Acceptable velocity error (LQR state cost, Bryson's rule). */
  units::revolutions_per_minute_t velocityTolerance = 191_rpm;

  /**
   * Acceptable accumulated velocity error, in revolutions of the motor (LQR
   * cost on the integral state). Smaller removes steady-state error faster.
   */
  units::turn_t integralTolerance = 0.3183_tr;

  /** Output limit in kVoltage; also the LQR input cost. */
  units::volt_t maxVoltage = 12_V;

  /**
   * Output limit in kTorqueCurrent; also the LQR input cost. Keep it at or
   * under the motor controller's torque-current limit.
   */
  units::ampere_t maxCurrent;

  /** Gains are recomputed when the engaged ratio moves more than this. */
  double rescheduleTolerance = 0.01;
};

/**
 * Linear-quadratic regulator with integral action (LQI) for the drive motor
 * velocity, gain-scheduled on the transmission ratio.
 *
 * The plant is a DC motor driving its rotor plus the wheel inertia reflected
 * through the total reduction (fixedReduction * ratio), or the rotor alone in
 * neutral. With voltage output, back-EMF damps it
 * (d(omega)/dt = a * omega + b * V); with torque-current output, current sets
 * torque directly (d(omega)/dt = Kt * I / J). The state is augmented with the
 * integral of velocity error, so a steady load (carpet, battery sag, a model
 * error) is rejected without the hand-tuned gain tables classical PID needs
 * across a CVT's range. Gains come from
 * frc::LinearQuadraticRegulator (a DARE solve) and are recomputed only when the
 * ratio changes by more than rescheduleTolerance.
 *
 * Output is feedforward minus K * [velocity error, integral]. The feedforward
 * is setpoint / Kv in volts (the back-EMF), and zero in torque current, where
 * holding a speed takes no current beyond the load the integrator finds. The
 * integrator stops accumulating while the output saturates (anti-windup).
 */
class LQIDriveVelocityController : public DriveVelocityController {
 public:
  /** A controller for the plant in `config`. */
  explicit LQIDriveVelocityController(
      const LQIDriveVelocityControllerConfig& config);

  DriveOutput GetOutputType() const override { return m_config.output; }
  DriveEffort Calculate(units::revolutions_per_minute_t setpoint,
                        units::revolutions_per_minute_t measured,
                        std::optional<double> ratio) override;
  void Reset() override;

  /**
   * Gains [output per RPM, output per revolution] for `ratio` (nothing for
   * neutral), in volts or amps.
   * Computed fresh, without touching the controller's schedule.
   */
  Eigen::RowVector2d ComputeGains(std::optional<double> ratio) const;

  /** Gains currently in use. */
  const Eigen::RowVector2d& GetGains() const { return m_gains; }

  /** Integral of velocity error. */
  units::turn_t GetIntegral() const { return m_integral; }

 private:
  bool NeedsReschedule(std::optional<double> ratio) const;
  double Limit() const;

  LQIDriveVelocityControllerConfig m_config;
  Eigen::RowVector2d m_gains = Eigen::RowVector2d::Zero();
  bool m_scheduled = false;
  std::optional<double> m_scheduledRatio;
  units::turn_t m_integral = 0_tr;
};

}  // namespace gaitlib
