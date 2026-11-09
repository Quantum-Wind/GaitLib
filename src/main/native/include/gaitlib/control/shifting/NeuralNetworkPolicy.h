// Copyright (c) 2026 Quantum Wind
// SPDX-License-Identifier: BSD-3-Clause

#pragma once

#include <array>
#include <optional>

#include <units/angular_velocity.h>
#include <units/velocity.h>

#include "gaitlib/control/shifting/PowerBandPolicy.h"
#include "gaitlib/control/shifting/ShiftPolicy.h"
#include "gaitlib/drive/GaitModuleConfig.h"

namespace gaitlib {

/** Network size, training, and target for NeuralNetworkPolicy. */
struct NeuralNetworkPolicyConfig {
  /** Holds the drive motor at `targetMotorSpeed` on the module in `module`. */
  NeuralNetworkPolicyConfig(const GaitModuleConfig& module,
                            units::revolutions_per_minute_t targetMotorSpeed)
      : module{module}, targetMotorSpeed{targetMotorSpeed} {}

  /** Module geometry, as the power-band feedforward believes it to be. */
  GaitModuleConfig module;

  /** Motor speed to hold (around the motor's peak-power speed). */
  units::revolutions_per_minute_t targetMotorSpeed;

  /** Motor-speed error that maps to a network input of 1. */
  units::revolutions_per_minute_t errorScale = 954.9_rpm;

  /** Largest correction the network can add to the power-band ratio. */
  double maxCorrection = 0.5;

  /** Backpropagation step size. */
  double learningRate = 0.02;

  /** Training pauses below this measured wheel speed. */
  units::feet_per_second_t minTrainingSpeed = 0.98_fps;

  /**
   * Training pauses while the measured wheel speed is further than this from
   * the command. While the robot is accelerating, the motor is off target
   * because the drivetrain is still catching up, not because the
   * feedforward is wrong, and learning from that would carry a bad
   * correction into cruise.
   */
  units::feet_per_second_t maxTrainingSpeedError = 0.82_fps;

  /** Seed for the initial weights, so runs are repeatable. */
  unsigned int seed = 1;
};

/**
 * Adaptive neural-network ratio selection, after the ANNOC of Ariyono et al.
 * (2007): a 2-3-1 network, trained online by backpropagation, adjusts the
 * wanted ratio to drive the measured motor speed to a target.
 *
 * Here the network corrects a PowerBandPolicy feedforward:
 *
 *   ratio = power-band ratio + maxCorrection * net(e, delta_e)
 *
 * where e is the normalized motor-speed error (target - measured). Every
 * loop the network is trained on the error its previous output produced:
 * raising the ratio raises motor speed at a given wheel speed, so the
 * gradient of e^2/2 with respect to the output is -e (up to a positive
 * plant gain). With zero error it learns nothing and the policy is exactly
 * power band. Persistent error (a wrong reduction in the config, tire wear,
 * a ratio that differs from the one reported, a load the feedforward doesn't
 * know about) trains a correction that removes it.
 *
 * It trains only near steady state (measured wheel speed close to the
 * command). Training needs ShiftContext::motorVelocity and
 * measuredWheelSpeed, which GaitModule and GaitDrive fill in.
 */
class NeuralNetworkPolicy : public ShiftPolicy {
 public:
  /** An untrained network with weights drawn from config.seed. */
  explicit NeuralNetworkPolicy(const NeuralNetworkPolicyConfig& config);

  /** Infinite (the torque end) when the commanded speed is zero. */
  double Calculate(const ShiftContext& context) override;

  /** Correction added to the power-band ratio in the last Calculate(). */
  double GetCorrection() const { return m_correction; }

  /** Backpropagation steps taken so far. */
  int GetTrainingSteps() const { return m_trainingSteps; }

  /** Network output for inputs (e, delta_e), in [-1, 1]. */
  double Evaluate(double error, double errorChange) const;

  /** Forgets everything learned: back to the initial weights. */
  void Reset();

 private:
  struct Pass {
    std::array<double, 2> input;
    std::array<double, 3> hidden;
    double output;
  };

  Pass Forward(const std::array<double, 2>& input) const;
  void Train(const Pass& pass, double error);

  NeuralNetworkPolicyConfig m_config;
  PowerBandPolicy m_feedforward;

  std::array<std::array<double, 2>, 3> m_hiddenWeights{};
  std::array<double, 3> m_hiddenBiases{};
  std::array<double, 3> m_outputWeights{};
  double m_outputBias = 0.0;

  std::optional<Pass> m_previous;
  double m_lastError = 0.0;
  double m_correction = 0.0;
  int m_trainingSteps = 0;
};

}  // namespace gaitlib
