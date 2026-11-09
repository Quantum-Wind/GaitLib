// Copyright (c) 2026 Quantum Wind
// SPDX-License-Identifier: BSD-3-Clause

#include "gaitlib/sim/DiscreteIOSim.h"

#include <utility>

namespace gaitlib::sim {

DiscreteIOSim::DiscreteIOSim(const DiscreteTransmissionConfig& config,
                             std::shared_ptr<SimGearbox> gearbox,
                             const DiscreteIOSimConstants& constants)
    : m_config{config},
      m_gearbox{std::move(gearbox)},
      m_constants{constants},
      m_engaged{config.initialGear},
      m_target{config.initialGear} {
  Publish();
}

void DiscreteIOSim::UpdateInputs(DiscreteIOInputs& inputs) {
  if (!m_engaged) {
    m_shiftElapsed += m_constants.loopPeriod;
    if (m_shiftElapsed >= m_constants.shiftTime && !m_failToEngage) {
      m_engaged = m_target;
    }
  }
  Publish();

  inputs.connected = m_connected;
  inputs.engagedGear = m_engaged;
  inputs.actuatorPosition = m_target;
}

void DiscreteIOSim::SetGear(int gear) {
  if (m_engaged == gear) {
    return;
  }
  m_target = gear;
  m_engaged.reset();
  m_shiftElapsed = 0_s;
  Publish();
}

void DiscreteIOSim::Publish() {
  m_gearbox->engagedRatio =
      m_engaged ? std::optional<double>{m_config.gearRatios[*m_engaged]}
                : std::nullopt;
}

}  // namespace gaitlib::sim
