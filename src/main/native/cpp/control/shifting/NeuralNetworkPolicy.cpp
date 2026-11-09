// Copyright (c) 2026 Quantum Wind
// SPDX-License-Identifier: BSD-3-Clause

#include "gaitlib/control/shifting/NeuralNetworkPolicy.h"

#include <cmath>
#include <random>

#include <units/math.h>

namespace gaitlib {

NeuralNetworkPolicy::NeuralNetworkPolicy(
    const NeuralNetworkPolicyConfig& config)
    : m_config{config}, m_feedforward{config.module, config.targetMotorSpeed} {
  Reset();
}

void NeuralNetworkPolicy::Reset() {
  // Small random weights break the hidden units' symmetry.
  std::mt19937 generator{m_config.seed};
  std::uniform_real_distribution<double> weight{-0.5, 0.5};
  for (int j = 0; j < 3; ++j) {
    m_hiddenWeights[j] = {weight(generator), weight(generator)};
    m_hiddenBiases[j] = weight(generator);
    m_outputWeights[j] = weight(generator);
  }
  m_outputBias = 0.0;
  m_previous.reset();
  m_lastError = 0.0;
  m_correction = 0.0;
  m_trainingSteps = 0;
}

NeuralNetworkPolicy::Pass NeuralNetworkPolicy::Forward(
    const std::array<double, 2>& input) const {
  Pass pass{input, {}, 0.0};
  double sum = m_outputBias;
  for (int j = 0; j < 3; ++j) {
    pass.hidden[j] =
        std::tanh(m_hiddenWeights[j][0] * input[0] +
                  m_hiddenWeights[j][1] * input[1] + m_hiddenBiases[j]);
    sum += m_outputWeights[j] * pass.hidden[j];
  }
  pass.output = std::tanh(sum);
  return pass;
}

double NeuralNetworkPolicy::Evaluate(double error, double errorChange) const {
  return Forward({error, errorChange}).output;
}

void NeuralNetworkPolicy::Train(const Pass& pass, double error) {
  // Gradient descent on e^2/2: d(e^2/2)/d(output) = -e * (plant gain > 0).
  double outputDelta = error * (1.0 - pass.output * pass.output);
  for (int j = 0; j < 3; ++j) {
    double hiddenDelta = outputDelta * m_outputWeights[j] *
                         (1.0 - pass.hidden[j] * pass.hidden[j]);
    m_outputWeights[j] += m_config.learningRate * outputDelta * pass.hidden[j];
    for (int i = 0; i < 2; ++i) {
      m_hiddenWeights[j][i] +=
          m_config.learningRate * hiddenDelta * pass.input[i];
    }
    m_hiddenBiases[j] += m_config.learningRate * hiddenDelta;
  }
  m_outputBias += m_config.learningRate * outputDelta;
  ++m_trainingSteps;
}

double NeuralNetworkPolicy::Calculate(const ShiftContext& context) {
  double base = m_feedforward.Calculate(context);
  if (!std::isfinite(base)) {
    // Stopped: start from the torque end and from a clean slate.
    m_previous.reset();
    m_correction = 0.0;
    return base;
  }

  double error =
      (m_config.targetMotorSpeed - units::math::abs(context.motorVelocity)) /
      m_config.errorScale;
  auto measured = units::math::abs(context.measuredWheelSpeed);
  bool steady = measured >= m_config.minTrainingSpeed &&
                units::math::abs(units::math::abs(context.wheelSpeed) -
                                 measured) <= m_config.maxTrainingSpeedError;
  if (m_previous && steady) {
    Train(*m_previous, error);
  }

  auto pass = Forward({error, error - m_lastError});
  m_lastError = error;
  m_previous = pass;
  m_correction = m_config.maxCorrection * pass.output;
  return base + m_correction;
}

}  // namespace gaitlib
