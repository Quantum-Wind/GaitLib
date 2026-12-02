// Copyright (c) 2026 Quantum Wind
// SPDX-License-Identifier: BSD-3-Clause

// Wiring and timing of the load cell Pico. Fill the pins in from the wiring.
// The link (USB or UART) is chosen in CMake: -DLOAD_CELL_LINK.

#pragma once

#include <cstdint>

#include "HX711.h"

namespace config {

/** GPIO (not physical pin) numbers of the HX711's DT/DOUT and SCK/PD_SCK. */
inline constexpr unsigned kDataPin = 16;
inline constexpr unsigned kClockPin = 17;

/** Channel A at gain 128: the usual load cell input. */
inline constexpr HX711Gain kGain = HX711Gain::kA128;

/** How often to check for a conversion (an HX711 makes one every 12.5 ms or more). */
inline constexpr uint32_t kPollPeriodUs = 200;

/** While the HX711 isn't answering, a "#" comment line is sent this often. */
inline constexpr int64_t kNotReadyReportPeriodUs = 1'000'000;

/**
 * The Pico reboots if the main loop stalls this long. Longer than the USB
 * stdout timeout (0.5 s), so a slow host can't reset it.
 */
inline constexpr uint32_t kWatchdogTimeoutMs = 2000;

}  // namespace config
