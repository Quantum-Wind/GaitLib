// Copyright (c) 2026 Quantum Wind
// SPDX-License-Identifier: BSD-3-Clause

// Host tests for HX711.h against a simulated chip.

#include <cstdint>
#include <cstdio>
#include <utility>

#include "HX711.h"

namespace {
int failures = 0;

#define CHECK_EQ(actual, expected)                                          \
  do {                                                                      \
    auto a = (actual);                                                      \
    auto e = (expected);                                                    \
    if (a != e) {                                                           \
      std::printf("%s:%d: %s is %lld, expected %lld\n", __FILE__, __LINE__, \
                  #actual, static_cast<long long>(a),                       \
                  static_cast<long long>(e));                               \
      ++failures;                                                           \
    }                                                                       \
  } while (false)

/** An HX711 that shifts out `word` (24 bits), MSB first, on clock rises. */
struct FakeChip {
  uint32_t word = 0;
  bool ready = true;
  int pulses = 0;
  bool clock = false;
  bool interruptsOff = false;
  bool clockedWithInterruptsOn = false;
};

class FakePins {
 public:
  explicit FakePins(FakeChip& chip) : m_chip{&chip} {}

  bool GetData() const {
    if (m_chip->pulses == 0) {
      return !m_chip->ready;
    }
    if (m_chip->pulses > 24) {
      return true;
    }
    return (m_chip->word >> (24 - m_chip->pulses)) & 1;
  }
  void SetClock(bool high) {
    if (high && !m_chip->clock) {
      ++m_chip->pulses;
      if (!m_chip->interruptsOff) {
        m_chip->clockedWithInterruptsOn = true;
      }
    }
    m_chip->clock = high;
  }
  void DelayMicroseconds(uint32_t) {}
  uint32_t DisableInterrupts() {
    m_chip->interruptsOff = true;
    return 42;
  }
  void RestoreInterrupts(uint32_t state) {
    CHECK_EQ(state, 42u);
    m_chip->interruptsOff = false;
  }

 private:
  FakeChip* m_chip;
};

int32_t Read(uint32_t word) {
  FakeChip chip{word};
  return HX711{FakePins{chip}}.Read().value_or(-12345);
}

void ReadsPositiveAndNegativeWords() {
  CHECK_EQ(Read(0x000001), 1);
  CHECK_EQ(Read(0x123456), 0x123456);
  CHECK_EQ(Read(0xFFFFFF), -1);
  CHECK_EQ(Read(0x7FFFFF), HX711<FakePins>::kMaxReading);
  CHECK_EQ(Read(0x800000), HX711<FakePins>::kMinReading);
}

void ExtraPulsesSelectTheNextGain() {
  for (auto [gain, pulses] : {std::pair{HX711Gain::kA128, 25},
                              std::pair{HX711Gain::kB32, 26},
                              std::pair{HX711Gain::kA64, 27}}) {
    FakeChip chip;
    HX711 adc{FakePins{chip}, gain};
    adc.Read();
    CHECK_EQ(chip.pulses, pulses);
    CHECK_EQ(chip.clock, false);
    CHECK_EQ(chip.interruptsOff, false);
    CHECK_EQ(chip.clockedWithInterruptsOn, false);
  }
}

void NotReadyReadsNothingAndLeavesTheClockLow() {
  FakeChip chip{0x123456, false};
  HX711 adc{FakePins{chip}};
  CHECK_EQ(adc.IsReady(), false);
  CHECK_EQ(adc.Read().has_value(), false);
  CHECK_EQ(chip.pulses, 0);
  CHECK_EQ(chip.clock, false);
}

void ResetPulsesTheClockOnce() {
  FakeChip chip{0, false};
  HX711 adc{FakePins{chip}};
  adc.Reset();
  CHECK_EQ(chip.pulses, 1);
  CHECK_EQ(chip.clock, false);
}

void ConvertsTwosComplement() {
  CHECK_EQ(HX711<FakePins>::ToSigned(0x400000), 0x400000);
  CHECK_EQ(HX711<FakePins>::ToSigned(0xC00000), -0x400000);
}
}  // namespace

int main() {
  ReadsPositiveAndNegativeWords();
  ExtraPulsesSelectTheNextGain();
  NotReadyReadsNothingAndLeavesTheClockLow();
  ResetPulsesTheClockOnce();
  ConvertsTwosComplement();
  if (failures == 0) {
    std::printf("All HX711 tests passed\n");
  }
  return failures == 0 ? 0 : 1;
}
