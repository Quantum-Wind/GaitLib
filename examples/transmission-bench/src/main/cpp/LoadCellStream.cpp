// Copyright (c) 2026 Quantum Wind
// SPDX-License-Identifier: BSD-3-Clause

#include "LoadCellStream.h"

#include <cerrno>
#include <cmath>
#include <cstdlib>

std::optional<double> LoadCellStream::Feed(std::string_view bytes) {
  std::optional<double> newest;
  for (char c : bytes) {
    if (c == '\n') {
      if (!m_overflowed) {
        if (auto reading = ParseLine(m_line)) {
          newest = reading;
        }
      }
      m_line.clear();
      m_overflowed = false;
    } else if (m_line.size() < kMaxLineLength) {
      m_line.push_back(c);
    } else {
      m_overflowed = true;
    }
  }
  return newest;
}

std::optional<double> LoadCellStream::ParseLine(std::string_view line) {
  constexpr std::string_view kSpace = " \t\r";
  auto first = line.find_first_not_of(kSpace);
  if (first == std::string_view::npos) {
    return std::nullopt;
  }
  line = line.substr(first, line.find_last_not_of(kSpace) - first + 1);

  // strtod needs a terminated string; lines are short.
  std::string text{line};
  char* end = nullptr;
  errno = 0;
  double value = std::strtod(text.c_str(), &end);
  if (end != text.c_str() + text.size() || errno == ERANGE ||
      !std::isfinite(value)) {
    return std::nullopt;
  }
  return value;
}
