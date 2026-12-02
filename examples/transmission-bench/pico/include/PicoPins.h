// Copyright (c) 2026 Quantum Wind
// SPDX-License-Identifier: BSD-3-Clause

#pragma once

#include <cstdint>

#include "hardware/gpio.h"
#include "hardware/sync.h"
#include "hardware/timer.h"

/** HX711 pins on the Pico's GPIO. */
class PicoPins {
 public:
  PicoPins(unsigned dataPin, unsigned clockPin)
      : m_data{dataPin}, m_clock{clockPin} {
    gpio_init(m_data);
    gpio_set_dir(m_data, GPIO_IN);
    // A disconnected HX711 then reads "not ready" instead of noise.
    gpio_pull_up(m_data);
    gpio_init(m_clock);
    gpio_set_dir(m_clock, GPIO_OUT);
    gpio_put(m_clock, false);
  }

  bool GetData() const { return gpio_get(m_data); }
  void SetClock(bool high) { gpio_put(m_clock, high); }
  void DelayMicroseconds(uint32_t us) { busy_wait_us_32(us); }
  uint32_t DisableInterrupts() { return save_and_disable_interrupts(); }
  void RestoreInterrupts(uint32_t state) { restore_interrupts(state); }

 private:
  unsigned m_data;
  unsigned m_clock;
};
