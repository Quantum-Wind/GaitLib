// Copyright (c) 2026 Quantum Wind
// SPDX-License-Identifier: BSD-3-Clause

#include "BenchSim.h"

#include <algorithm>
#include <cmath>

#include <frc/RobotController.h>
#include <frc/system/plant/DCMotor.h>
#include <units/angle.h>
#include <units/math.h>
#include <units/moment_of_inertia.h>

namespace ctre6 = ctre::phoenix6;

namespace {
constexpr auto kKt = bench::kMotor.Kt;
constexpr int kSubsteps = 5;

// The load motor faces the input motor, so it's mounted mirrored. The sim
// state's Orientation describes that for the rotor position and velocity.
ctre6::sim::ChassisReference Orientation(bool mirrored) {
  return mirrored ? ctre6::sim::ChassisReference::Clockwise_Positive
                  : ctre6::sim::ChassisReference::CounterClockwise_Positive;
}

// GetTorqueCurrent() isn't reported in the Orientation frame, so a mirrored
// motor's torque has to be flipped into the mechanism's frame by hand.
double TorqueSign(bool mirrored) { return mirrored ? -1.0 : 1.0; }

/** Linear interpolation of the CVT calibration at `position`. */
double CVTRatioAt(double position) {
  auto calibration = bench::CVTServoConfig().calibration;
  for (size_t i = 1; i < calibration.size(); ++i) {
    if (position <= calibration[i].position || i + 1 == calibration.size()) {
      const auto& a = calibration[i - 1];
      const auto& b = calibration[i];
      double t = std::clamp((position - a.position) / (b.position - a.position),
                            0.0, 1.0);
      return a.ratio + t * (b.ratio - a.ratio);
    }
  }
  return calibration.back().ratio;
}
}  // namespace

BenchSim::BenchSim(Mechanism mechanism, Dynamometer& dynamometer,
                   LoadCellIOSim& loadCell, const BenchSimConstants& constants)
    : m_mechanism{mechanism},
      m_dynamometer{dynamometer},
      m_constants{constants},
      m_loadCell{loadCell},
      // A CVT starts at the torque end, a two-speed in its initial gear.
      m_servoPosition{
          mechanism == Mechanism::kCVT
              ? 0.0
              : bench::TwoSpeedServoConfig()
                    .gearPositions[bench::TwoSpeedConfig().initialGear]} {
  dynamometer.GetInputMotor().GetSimState().Orientation =
      Orientation(bench::kInputInverted);
  dynamometer.GetLoadMotor().GetSimState().Orientation =
      Orientation(bench::kLoadInverted);
  m_loadCell.SetReading(constants.loadCellZero);
}

std::optional<double> BenchSim::GetEngagedRatio() const {
  if (m_mechanism == Mechanism::kFixed) {
    return bench::kFixedRatio;
  }
  if (m_mechanism == Mechanism::kCVT) {
    return CVTRatioAt(m_servoPosition);
  }
  auto servo = bench::TwoSpeedServoConfig();
  auto gears = bench::TwoSpeedConfig().gearRatios;
  for (size_t gear = 0; gear < gears.size(); ++gear) {
    if (std::abs(m_servoPosition - servo.gearPositions[gear]) <=
        servo.positionTolerance) {
      return gears[gear];
    }
  }
  return std::nullopt;
}

void BenchSim::Update(units::second_t dt) {
  // The servo follows its PWM command with a lag; no pulse holds it in place.
  int pulse = m_servoPwm.GetPulseMicrosecond();
  if (pulse > 0) {
    double target = (pulse - bench::kServoMinPulse.value()) /
                    (bench::kServoMaxPulse - bench::kServoMinPulse).value();
    double approach =
        1.0 - units::math::exp(-(dt / m_constants.servoTimeConstant));
    m_servoPosition += (target - m_servoPosition) * approach;
  }
  for (int i = 0; i < kSubsteps; ++i) {
    Step(dt / kSubsteps);
  }
}

void BenchSim::Step(units::second_t dt) {
  auto& inputSim = m_dynamometer.GetInputMotor().GetSimState();
  auto& loadSim = m_dynamometer.GetLoadMotor().GetSimState();
  auto battery = frc::RobotController::GetBatteryVoltage();
  inputSim.SetSupplyVoltage(battery);
  loadSim.SetSupplyVoltage(battery);

  // Torques on the transmission shafts.
  units::newton_meter_t inputTorque = TorqueSign(bench::kInputInverted) *
                                     inputSim.GetTorqueCurrent() * kKt *
                                     bench::kInputCoupling;
  units::newton_meter_t loadTorque = TorqueSign(bench::kLoadInverted) *
                                    loadSim.GetTorqueCurrent() * kKt *
                                    bench::kOutputCoupling;
  units::kilogram_square_meter_t inputInertia = m_constants.inputInertia;
  units::kilogram_square_meter_t outputInertia = m_constants.outputInertia;

  auto ratio = GetEngagedRatio();
  if (ratio) {
    double r = *ratio;
    // Power flowing forward loses (1 - efficiency); backdriving loses it the
    // other way.
    bool driving = inputTorque * m_inputSpeed / 1_rad >= 0_W;
    double efficiency =
        driving ? m_constants.efficiency : 1.0 / m_constants.efficiency;
    units::newton_meter_t traction = m_constants.tractionTorque;
    if (!m_slipping) {
      units::kilogram_square_meter_t inertia =
          outputInertia + r * r * inputInertia;
      if (!m_lastRatio || *m_lastRatio != r) {
        // Engaging (or a CVT changing ratio): the shafts lock together,
        // conserving momentum referred to the output.
        m_outputSpeed =
            (outputInertia * m_outputSpeed + r * inputInertia * m_inputSpeed) /
            inertia;
      }
      units::newton_meter_t delivered = efficiency * r * inputTorque;
      auto acceleration = (delivered + loadTorque) / inertia;
      // What the transmission has to pass to the output to keep them locked.
      units::newton_meter_t passed =
          outputInertia * acceleration - loadTorque;
      if (units::math::abs(passed) <= traction) {
        m_outputSpeed += acceleration * dt * 1_rad;
        m_inputSpeed = r * m_outputSpeed;
      } else {
        m_slipping = true;
      }
    }
    if (m_slipping) {
      // The input runs ahead of (or behind) the output; friction between
      // them passes `traction` the way that closes the gap.
      double direction = m_inputSpeed / r >= m_outputSpeed ? 1.0 : -1.0;
      units::newton_meter_t passed = direction * traction;
      m_outputSpeed += (passed + loadTorque) / outputInertia * dt * 1_rad;
      m_inputSpeed +=
          (inputTorque - passed / (r * efficiency)) / inputInertia * dt * 1_rad;
      if ((m_inputSpeed / r >= m_outputSpeed ? 1.0 : -1.0) != direction) {
        // Speeds matched through the ratio: grip again, re-locking next step.
        m_slipping = false;
        ratio.reset();
      }
    }
  } else {
    m_inputSpeed += inputTorque / inputInertia * dt * 1_rad;
    m_outputSpeed += loadTorque / outputInertia * dt * 1_rad;
  }
  m_lastRatio = ratio;

  units::turns_per_second_t inputRotor = m_inputSpeed * bench::kInputCoupling;
  units::turns_per_second_t loadRotor = m_outputSpeed * bench::kOutputCoupling;
  inputSim.SetRotorVelocity(inputRotor);
  inputSim.AddRotorPosition(inputRotor * dt);
  loadSim.SetRotorVelocity(loadRotor);
  loadSim.AddRotorPosition(loadRotor * dt);

  // The load cell holds the load motor against its torque.
  units::force::pound_t force = -loadTorque / bench::kArmLength;
  m_loadCell.SetReading(m_constants.loadCellZero +
                        (force / bench::kLoadCellScale).value());
}
