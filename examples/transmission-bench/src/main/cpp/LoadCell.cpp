// Copyright (c) 2026 Quantum Wind
// SPDX-License-Identifier: BSD-3-Clause

#include "LoadCell.h"

#include <cmath>
#include <utility>

LoadCell::LoadCell(std::unique_ptr<LoadCellIO> io, units::inch_t armLength,
                   pounds_per_count_t scale, double fullScale)
    : m_io{std::move(io)},
      m_arm{armLength},
      m_scale{scale},
      m_fullScale{fullScale} {}

void LoadCell::Update() { m_io->UpdateInputs(m_inputs); }

bool LoadCell::Tare() {
  if (!IsConnected()) {
    return false;
  }
  m_tare = m_inputs.reading;
  return true;
}

bool LoadCell::Calibrate(units::force::pound_t knownForce) {
  double delta = m_inputs.reading - m_tare;
  if (!IsConnected() || delta == 0.0) {
    return false;
  }
  m_scale = knownForce / delta;
  return true;
}

units::force::pound_t LoadCell::GetForce() const {
  return (m_inputs.reading - m_tare) * m_scale;
}

units::torque::foot_pound_t LoadCell::GetTorque() const {
  return GetForce() * m_arm;
}

bool LoadCell::IsConnected() const {
  return m_inputs.connected && std::abs(m_inputs.reading) < m_fullScale;
}
