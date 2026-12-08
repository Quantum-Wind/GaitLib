// Copyright (c) 2026 Quantum Wind
// SPDX-License-Identifier: BSD-3-Clause

#pragma once

#include <memory>
#include <optional>

#include <frc/AnalogInput.h>
#include <frc/DutyCycleEncoder.h>
#include <frc/PWM.h>
#include <units/time.h>

namespace gaitlib::hardware {

/**
 * A sensor reading a servo's actual position. Position is normalized: 0 at
 * one end of the servo's travel, 1 at the other.
 */
struct ServoFeedbackConfig {
  /** What kind of sensor it is. */
  enum class Type {
    /** Analog voltage (e.g. a potentiometer) on a roboRIO analog input. */
    kAnalog,
    /** Absolute duty-cycle encoder on a roboRIO DIO. */
    kDutyCycle,
  };

  /**
   * A `type` sensor on `channel` that reads `readingAtMin` at position 0 and
   * `readingAtMax` at position 1. Readings are volts for kAnalog and the
   * encoder's 0..1 output for kDutyCycle.
   */
  ServoFeedbackConfig(Type type, int channel, double readingAtMin,
                      double readingAtMax)
      : type{type},
        channel{channel},
        readingAtMin{readingAtMin},
        readingAtMax{readingAtMax} {}

  /** What kind of sensor it is. */
  Type type;
  /** roboRIO analog input or DIO channel. */
  int channel;
  /** Sensor reading at position 0. */
  double readingAtMin;
  /** Sensor reading at position 1. */
  double readingAtMax;
  /**
   * A reading more than this fraction of the travel past either end means a
   * broken sensor (a pot pinned at a rail), and the servo reports
   * disconnected.
   */
  double outOfRangeMargin = 0.1;
};

/** A servo commanded by PWM pulse width. */
struct ServoConfig {
  /**
   * A servo on PWM `channel` that is at position 0 with `minPulse` and at
   * position 1 with `maxPulse`. Take the pulse range from the servo's
   * datasheet.
   */
  ServoConfig(int channel, units::microsecond_t minPulse,
              units::microsecond_t maxPulse)
      : channel{channel}, minPulse{minPulse}, maxPulse{maxPulse} {}

  /** roboRIO PWM channel. */
  int channel;
  /** Pulse width for position 0. */
  units::microsecond_t minPulse;
  /** Pulse width for position 1. */
  units::microsecond_t maxPulse;
  /**
   * How often pulses are sent. 4X (one every 20.2 ms, 50 Hz) is the standard
   * hobby-servo rate, and what frc::Servo uses; most analog servos jitter at
   * 1X (every 5.05 ms, 200 Hz). Use a faster one only if the servo's datasheet
   * allows it.
   */
  frc::PWM::PeriodMultiplier periodMultiplier = frc::PWM::kPeriodMultiplier_4X;
  /** Position sensor, if the servo has one the roboRIO can read. */
  std::optional<ServoFeedbackConfig> feedback;
};

/**
 * A position servo, with an optional position sensor. Shared by the servo
 * CVTIO and DiscreteIO.
 *
 * Positions are normalized to 0..1 across the servo's travel; commands are
 * clamped to that range. Without a sensor, the commanded position is the
 * only position there is.
 */
class ServoActuator {
 public:
  /**
   * @throws std::invalid_argument if the pulse range or the feedback
   *         readings are empty.
   */
  explicit ServoActuator(const ServoConfig& config);

  /** Moves to `position` (0..1, clamped). */
  void SetPosition(double position);

  /** Stops sending pulses: the servo goes limp where it is. */
  void Disable();

  /** Last commanded position, or nothing before the first command. */
  std::optional<double> GetCommandedPosition() const { return m_commanded; }

  /** Position from the sensor, or nothing without one. */
  std::optional<double> GetMeasuredPosition() const;

  /**
   * Best known position: measured if there's a sensor, otherwise commanded.
   */
  std::optional<double> GetPosition() const;

  /** Whether the servo has a position sensor. */
  bool HasFeedback() const { return m_config.feedback.has_value(); }

  /**
   * False when the sensor isn't responding or reads outside the travel by
   * more than ServoFeedbackConfig::outOfRangeMargin. Always true without a
   * sensor, since a PWM servo can't report anything.
   */
  bool IsConnected() const;

 private:
  /** Raw sensor reading; only called with feedback. */
  double Reading() const;

  ServoConfig m_config;
  frc::PWM m_pwm;
  std::unique_ptr<frc::AnalogInput> m_analog;
  std::unique_ptr<frc::DutyCycleEncoder> m_dutyCycle;
  std::optional<double> m_commanded;
};

}  // namespace gaitlib::hardware
