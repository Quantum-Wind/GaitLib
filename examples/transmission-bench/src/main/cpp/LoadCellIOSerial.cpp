// Copyright (c) 2026 Quantum Wind
// SPDX-License-Identifier: BSD-3-Clause

#include "LoadCellIOSerial.h"

#include <algorithm>
#include <array>
#include <exception>
#include <string_view>

#include <frc/Timer.h>

void LoadCellIOSerial::UpdateInputs(LoadCellIOInputs& inputs) {
  units::second_t now = frc::Timer::GetFPGATimestamp();
  if (!m_port && (!m_lastOpenAttempt ||
                  now - *m_lastOpenAttempt >= m_config.reopenPeriod)) {
    m_lastOpenAttempt = now;
    m_stream = {};
    try {
      if (m_config.portName.empty()) {
        m_port.emplace(m_config.baudRate, m_config.port);
      } else {
        m_port.emplace(m_config.baudRate, m_config.portName, m_config.port);
      }
      // Never block the loop: Read() only asks for bytes already received.
      m_port->SetTimeout(0_s);
    } catch (const std::exception&) {
      m_port.reset();
    }
  }
  if (m_port && !Read(now)) {
    m_port.reset();
  }

  inputs.connected =
      m_reading.has_value() && now - m_lastReadingTime < m_config.timeout;
  inputs.reading = m_reading.value_or(0.0);
}

bool LoadCellIOSerial::Read(units::second_t now) {
  std::array<char, 256> buffer;
  try {
    // Drain everything waiting, so the newest reading is used.
    for (int waiting = m_port->GetBytesReceived(); waiting > 0;
         waiting = m_port->GetBytesReceived()) {
      int count = m_port->Read(
          buffer.data(), std::min(waiting, static_cast<int>(buffer.size())));
      if (count <= 0) {
        break;
      }
      if (auto reading = m_stream.Feed(
              std::string_view{buffer.data(), static_cast<size_t>(count)})) {
        m_reading = reading;
        m_lastReadingTime = now;
      }
    }
  } catch (const std::exception&) {
    return false;
  }
  return true;
}
