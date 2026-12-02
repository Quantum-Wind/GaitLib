// Copyright (c) 2026 Quantum Wind
// SPDX-License-Identifier: BSD-3-Clause

#pragma once

#include <optional>
#include <string>
#include <string_view>

/**
 * Parses the text stream the load cell's microcontroller sends: one reading
 * per line, as a decimal number ("123456\n", "-12.5\r\n").
 *
 * Bytes arrive in arbitrary chunks, so a partial line is kept until its end
 * arrives. Lines that aren't a single number (boot messages, debug prints) are
 * skipped. A line that never ends is dropped once it exceeds kMaxLineLength,
 * so noise on the link can't grow the buffer without bound.
 */
class LoadCellStream {
 public:
  /** Longest line kept while waiting for its end. */
  static constexpr size_t kMaxLineLength = 64;

  /**
   * Adds received bytes. Returns the newest reading completed by them, or
   * nothing if they didn't complete a valid line.
   */
  std::optional<double> Feed(std::string_view bytes);

  /** The reading on one line (without its line ending), if it is one. */
  static std::optional<double> ParseLine(std::string_view line);

 private:
  std::string m_line;
  bool m_overflowed = false;
};
