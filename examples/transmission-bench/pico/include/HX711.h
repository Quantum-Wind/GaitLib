// Copyright (c) 2026 Quantum Wind
// SPDX-License-Identifier: BSD-3-Clause

#pragma once

#include <cstdint>
#include <optional>

/**
 * Channel and gain of an HX711's next conversion. The value is the number of
 * clock pulses after the 24 data bits that selects it.
 */
enum class HX711Gain : uint8_t { kA128 = 1, kB32 = 2, kA64 = 3 };

/**
 * HX711 24-bit load cell ADC, bit-banged on two pins.
 *
 * The HX711 pulls DOUT low when a conversion is ready. Each of 24 clock
 * pulses then shifts out one bit, most significant first, as a two's
 * complement number; 1-3 more pulses pick the next conversion's gain.
 * Holding the clock high for over 60 us powers the chip down, so a read runs
 * with interrupts off.
 *
 * `Pins` supplies the hardware, so the same logic runs on the Pico
 * (PicoPins) and in host tests:
 *   bool GetData() const;            // DOUT level
 *   void SetClock(bool high);        // PD_SCK level
 *   void DelayMicroseconds(uint32_t);
 *   uint32_t DisableInterrupts();    // returns the state to restore
 *   void RestoreInterrupts(uint32_t);
 */
template <typename Pins>
class HX711 {
 public:
  /** The HX711 saturates at these. */
  static constexpr int32_t kMaxReading = 0x7FFFFF;
  static constexpr int32_t kMinReading = -0x800000;

  /** A 24-bit two's complement word as a signed number. */
  static constexpr int32_t ToSigned(uint32_t raw) {
    return (raw & 0x800000) ? static_cast<int32_t>(raw) - 0x1000000
                            : static_cast<int32_t>(raw);
  }

  explicit HX711(Pins pins, HX711Gain gain = HX711Gain::kA128)
      : m_pins{pins}, m_gain{gain} {
    m_pins.SetClock(false);
  }

  /** Powers the chip down and up, back to channel A at gain 128. */
  void Reset() {
    m_pins.SetClock(true);
    m_pins.DelayMicroseconds(100);
    m_pins.SetClock(false);
  }

  /** Whether a conversion is waiting. */
  bool IsReady() const { return !m_pins.GetData(); }

  /** The waiting conversion, or nothing if there isn't one yet. */
  std::optional<int32_t> Read() {
    if (!IsReady()) {
      return std::nullopt;
    }
    uint32_t state = m_pins.DisableInterrupts();
    uint32_t raw = 0;
    for (int bit = 0; bit < 24; ++bit) {
      Pulse();
      raw = (raw << 1) | (m_pins.GetData() ? 1u : 0u);
    }
    for (uint8_t i = 0; i < static_cast<uint8_t>(m_gain); ++i) {
      Pulse();
    }
    m_pins.RestoreInterrupts(state);
    return ToSigned(raw);
  }

 private:
  /** One clock pulse; the HX711 needs at least 0.2 us high and low. */
  void Pulse() {
    m_pins.SetClock(true);
    m_pins.DelayMicroseconds(1);
    m_pins.SetClock(false);
    m_pins.DelayMicroseconds(1);
  }

  Pins m_pins;
  HX711Gain m_gain;
};
