// Copyright (c) 2026 Quantum Wind
// SPDX-License-Identifier: BSD-3-Clause

#include "gaitlib/sim/CVTIOSim.h"

#include <algorithm>
#include <utility>

#include <units/math.h>

namespace gaitlib::sim {

CVTIOSim::CVTIOSim(const CVTTransmissionConfig& config,
                   std::shared_ptr<SimGearbox> gearbox,
                   const CVTIOSimConstants& constants)
    : m_config{config},
      m_gearbox{std::move(gearbox)},
      m_constants{constants},
      m_ratio{config.maxRatio},
      m_setpoint{config.maxRatio} {
  m_gearbox->engagedRatio = m_ratio;
}

void CVTIOSim::UpdateInputs(CVTIOInputs& inputs) {
  double alpha = 1.0 - units::math::exp(units::dimensionless::scalar_t{
                           -m_constants.loopPeriod / m_constants.timeConstant});
  m_ratio += alpha * (m_setpoint - m_ratio);
  m_gearbox->engagedRatio = m_ratio;

  inputs.connected = m_connected;
  inputs.ratio = m_ratio;
  inputs.actuatorPosition =
      (m_ratio - m_config.minRatio) / (m_config.maxRatio - m_config.minRatio);
}

void CVTIOSim::SetRatio(double ratio) {
  m_setpoint = std::clamp(ratio, m_config.minRatio, m_config.maxRatio);
}

void CVTIOSim::Stop() { m_setpoint = m_ratio; }

}  // namespace gaitlib::sim
