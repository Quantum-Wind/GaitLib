// Copyright (c) 2026 Quantum Wind
// SPDX-License-Identifier: BSD-3-Clause

#pragma once

#include <optional>
#include <string_view>

#include <frc/SerialPort.h>
#include <units/time.h>

#include "LoadCellIO.h"
#include "LoadCellStream.h"

/** How the load cell's microcontroller is reached over serial. */
struct LoadCellIOSerialConfig {
  /** kUSB1/kUSB2 for a Pico on a roboRIO USB port, kOnboard/kMXP for a UART. */
  frc::SerialPort::Port port;
  /**
   * Device path (such as "/dev/ttyACM0") to open instead of detecting it from
   * `port`; empty to detect it. Must outlive the IO (a literal does).
   */
  std::string_view portName;
  /** Ignored over USB (CDC); must match the firmware on a UART. */
  int baudRate;
  /** Without a reading for this long the cell counts as disconnected. */
  units::second_t timeout;
  /** How often to retry opening a port that failed to open (unplugged). */
  units::second_t reopenPeriod;
};

/**
 * A load cell read by a microcontroller (the Pico on the bench's cell) that
 * streams one reading per line over serial; see LoadCellStream for the format.
 *
 * Opens the port on the first update and reopens it after an error, so an
 * unplugged Pico reads as disconnected instead of stopping the program.
 */
class LoadCellIOSerial : public LoadCellIO {
 public:
  explicit LoadCellIOSerial(const LoadCellIOSerialConfig& config)
      : m_config{config} {}

  void UpdateInputs(LoadCellIOInputs& inputs) override;

 private:
  /** Reads what's waiting into the stream; false on a port error. */
  bool Read(units::second_t now);

  LoadCellIOSerialConfig m_config;
  std::optional<frc::SerialPort> m_port;
  std::optional<units::second_t> m_lastOpenAttempt;
  LoadCellStream m_stream;
  std::optional<double> m_reading;
  units::second_t m_lastReadingTime = 0_s;
};
