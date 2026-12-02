// Copyright (c) 2026 Quantum Wind
// SPDX-License-Identifier: BSD-3-Clause

// Load cell firmware for the transmission bench's Pico.
//
// Reads an HX711 and sends every conversion to the roboRIO as one line of
// decimal text: raw counts, untared and unscaled, because the robot program
// tares and calibrates (LoadCellIOSerial and LoadCell in ../src). While the
// HX711 isn't answering it sends a "#" comment line once a second instead,
// which the robot program ignores but a serial monitor shows.

#include <cstdio>

#include "Config.h"
#include "HX711.h"
#include "PicoPins.h"
#include "hardware/watchdog.h"
#include "pico/stdlib.h"

namespace {
void InitLed() {
#ifdef PICO_DEFAULT_LED_PIN
  gpio_init(PICO_DEFAULT_LED_PIN);
  gpio_set_dir(PICO_DEFAULT_LED_PIN, GPIO_OUT);
#endif
}

void SetLed([[maybe_unused]] bool on) {
#ifdef PICO_DEFAULT_LED_PIN
  gpio_put(PICO_DEFAULT_LED_PIN, on);
#endif
}
}  // namespace

int main() {
  stdio_init_all();
  InitLed();

  HX711 adc{PicoPins{config::kDataPin, config::kClockPin}, config::kGain};
  adc.Reset();
  watchdog_enable(config::kWatchdogTimeoutMs, true);

  bool led = false;
  absolute_time_t lastReport = get_absolute_time();
  while (true) {
    watchdog_update();
    absolute_time_t now = get_absolute_time();
    if (auto reading = adc.Read()) {
      std::printf("%ld\n", static_cast<long>(*reading));
      led = !led;  // blinks while readings flow
      SetLed(led);
      lastReport = now;
    } else if (absolute_time_diff_us(lastReport, now) >=
               config::kNotReadyReportPeriodUs) {
      std::printf("# HX711 not ready: check its power and DT/SCK wiring\n");
      led = false;
      SetLed(led);
      lastReport = now;
    }
    sleep_us(config::kPollPeriodUs);
  }
}
