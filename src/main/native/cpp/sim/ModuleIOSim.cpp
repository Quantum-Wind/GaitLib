// Copyright (c) 2026 Quantum Wind
// SPDX-License-Identifier: BSD-3-Clause

#include "gaitlib/sim/ModuleIOSim.h"

#include <algorithm>
#include <cmath>
#include <numbers>
#include <optional>
#include <utility>

#include <frc/system/plant/LinearSystemId.h>
#include <units/math.h>

namespace gaitlib::sim {

namespace {
constexpr units::volt_t kMaxVoltage = 12_V;

frc::sim::DCMotorSim MakeSteerSim(const ModuleIOSimConstants& constants) {
  auto plant = frc::LinearSystemId::DCMotorSystem(
      constants.steerMotor, constants.steerInertia, constants.steerReduction);
  return frc::sim::DCMotorSim{plant, constants.steerMotor};
}

// DC motor driving inertia J: d(omega)/dt = a * omega + b * V, discretized
// exactly over the step (explicit Euler goes unstable at high reductions). The
// speed decays toward the free speed for V, which is V * Kv.
units::revolutions_per_minute_t StepMotor(
    const frc::DCMotor& motor, units::revolutions_per_minute_t velocity,
    units::volt_t voltage, pound_square_foot_t inertia, units::second_t dt) {
  per_second_t rate = motor.Kt * 1_rad / (motor.R * motor.Kv * inertia);
  double decay = units::math::exp(units::dimensionless::scalar_t{-rate * dt});
  return decay * velocity +
         (1.0 - decay) * units::revolutions_per_minute_t{voltage * motor.Kv};
}
}  // namespace

ModuleIOSim::ModuleIOSim(const GaitModuleConfig& config,
                         std::shared_ptr<const SimGearbox> gearbox,
                         const ModuleIOSimConstants& constants)
    : m_config{config},
      m_gearbox{std::move(gearbox)},
      m_constants{constants},
      m_steerSim{MakeSteerSim(constants)},
      m_steerController{constants.steerKp, 0.0, 0.0},
      m_wasEngaged{m_gearbox->engagedRatio.has_value()} {
  m_steerController.EnableContinuousInput(-180.0, 180.0);
}

void ModuleIOSim::UpdateInputs(ModuleIOInputs& inputs) {
  const auto dt = m_constants.loopPeriod;
  const auto& motor = m_constants.driveMotor;
  const auto motorInertia = m_constants.driveMotorInertia;
  const auto wheelInertia = m_constants.wheelInertia;
  const auto& ratio = m_gearbox->engagedRatio;

  // Apply any change in coupling since the last step, before computing the
  // voltage (which depends on motor speed).
  if (ratio) {
    double reduction = m_config.fixedReduction * *ratio;
    pound_square_foot_t reflectedInertia =
        wheelInertia / (reduction * reduction);
    if (!m_wasEngaged) {
      // Gear just engaged: motor and wheel lock together, conserving momentum.
      m_driveMotorVelocity = (motorInertia * m_driveMotorVelocity +
                              wheelInertia * m_wheelVelocity / reduction) /
                             (motorInertia + reflectedInertia);
    } else {
      // The ratio may have moved (a CVT shifting). The wheel carries the
      // robot's inertia, so its speed carries through and the light rotor
      // follows; the shift itself adds no speed.
      m_driveMotorVelocity = reduction * m_wheelVelocity;
    }
    m_wheelVelocity = m_driveMotorVelocity / reduction;
  }

  // This step's drive command: a voltage, or a torque current.
  const auto motorVelocity = m_driveMotorVelocity;
  std::optional<units::ampere_t> current;
  units::volt_t voltage = 0_V;
  if (m_driveRequest == DriveRequest::kVelocity) {
    units::revolutions_per_minute_t error =
        m_driveSetpoint - m_driveMotorVelocity;
    if (m_constants.driveVelocityOutput == DriveOutput::kTorqueCurrent) {
      current = units::ampere_t{m_constants.driveCurrentKp * error};
    } else {
      voltage = units::volt_t{m_driveSetpoint / motor.Kv} +
                units::volt_t{m_constants.driveKp * error};
    }
  } else if (m_driveRequest == DriveRequest::kCurrent) {
    current = m_driveOpenLoopCurrent;
  } else {
    voltage = m_driveOpenLoopVoltage;  // 0 V after Stop(), which brakes
  }

  if (m_steerClosedLoop) {
    // frc::PIDController only takes plain numbers, here in degrees.
    units::degree_t steerPosition = m_steerSim.GetAngularPosition();
    double steerSetpoint = m_steerSetpoint.Degrees().value();
    double output =
        m_steerController.Calculate(steerPosition.value(), steerSetpoint);
    m_steerVoltage = units::volt_t{output};
  } else {
    m_steerVoltage = 0_V;
  }
  m_steerVoltage = std::clamp(m_steerVoltage, -kMaxVoltage, kMaxVoltage);

  std::optional<double> reduction;
  pound_square_foot_t inertia = motorInertia;  // neutral: only the rotor spins
  if (ratio) {
    reduction = m_config.fixedReduction * *ratio;
    inertia += wheelInertia / (*reduction * *reduction);
  }

  const auto limit = m_constants.driveCurrentLimit;
  const units::volt_t backEmf = motorVelocity / motor.Kv;
  units::revolutions_per_minute_t nextVelocity = motorVelocity;
  if (m_driveRequest == DriveRequest::kCoast) {
    // No current, so the motor just keeps spinning (no friction is modeled).
    m_driveVoltage = 0_V;
    m_driveCurrent = 0_A;
  } else {
    if (current) {
      // Constant torque over the step, if the battery can hold the current.
      const auto amps = std::clamp(*current, -limit, limit);
      const units::volt_t resistive = amps * motor.R;
      nextVelocity += units::revolutions_per_minute_t{motor.Kt * amps * 1_rad /
                                                      inertia * dt};
      const units::volt_t start = resistive + backEmf;
      const units::volt_t end =
          resistive + units::volt_t{nextVelocity / motor.Kv};
      if (units::math::abs(start) <= kMaxVoltage &&
          units::math::abs(end) <= kMaxVoltage) {
        m_driveVoltage = end;
        m_driveCurrent = amps;
      } else {
        current.reset();  // out of voltage: full voltage toward the command
        voltage = std::clamp(start, -kMaxVoltage, kMaxVoltage);
      }
    }
    if (!current) {
      // Stator current limit (driving and braking): |V - back-EMF| <= I * R.
      const units::volt_t drop = limit * motor.R;
      voltage = std::clamp(voltage, backEmf - drop, backEmf + drop);
      voltage = std::clamp(voltage, -kMaxVoltage, kMaxVoltage);
      nextVelocity = StepMotor(motor, motorVelocity, voltage, inertia, dt);
      m_driveVoltage = voltage;
      m_driveCurrent = motor.Current(nextVelocity, m_driveVoltage);
    }
  }

  const auto previousWheelVelocity = m_wheelVelocity;
  auto wheelVelocity = previousWheelVelocity;  // neutral: the wheel coasts
  if (reduction) {
    wheelVelocity = nextVelocity / *reduction;
  }
  m_wasEngaged = ratio.has_value();

  m_driveMotorVelocity = nextVelocity;
  m_wheelVelocity = wheelVelocity;
  m_wheelPosition +=
      units::turn_t{(previousWheelVelocity + wheelVelocity) / 2.0 * dt};

  m_steerSim.SetInputVoltage(m_steerVoltage);
  m_steerSim.Update(m_constants.loopPeriod);

  inputs.driveConnected = true;
  inputs.steerConnected = true;

  inputs.wheelPosition = m_wheelPosition;
  inputs.wheelVelocity = m_wheelVelocity;
  inputs.driveMotorVelocity = m_driveMotorVelocity;
  inputs.driveAppliedVoltage = m_driveVoltage;
  inputs.driveCurrent = units::math::abs(m_driveCurrent);

  inputs.steerAngle = frc::Rotation2d{m_steerSim.GetAngularPosition()};
  inputs.steerVelocity = m_steerSim.GetAngularVelocity();
}

void ModuleIOSim::SetDriveMotorVelocity(
    units::revolutions_per_minute_t velocity) {
  m_driveRequest = DriveRequest::kVelocity;
  m_driveSetpoint = velocity;
}

void ModuleIOSim::SetDriveVoltage(units::volt_t voltage) {
  m_driveRequest = DriveRequest::kVoltage;
  m_driveOpenLoopVoltage = voltage;
}

void ModuleIOSim::SetDriveCurrent(units::ampere_t current) {
  m_driveRequest = DriveRequest::kCurrent;
  m_driveOpenLoopCurrent = current;
}

void ModuleIOSim::SetDriveNeutral() { m_driveRequest = DriveRequest::kCoast; }

void ModuleIOSim::SetSteerAngle(const frc::Rotation2d& angle) {
  m_steerClosedLoop = true;
  m_steerSetpoint = angle;
}

void ModuleIOSim::Stop() {
  m_driveRequest = DriveRequest::kVoltage;
  m_driveOpenLoopVoltage = 0_V;
  m_steerClosedLoop = false;
}

}  // namespace gaitlib::sim
