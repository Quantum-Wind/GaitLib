// Copyright (c) 2026 Quantum Wind
// SPDX-License-Identifier: BSD-3-Clause

#pragma once

#include <optional>
#include <utility>
#include <vector>

#include "gaitlib/hardware/ServoActuator.h"
#include "gaitlib/transmission/DiscreteIO.h"

namespace gaitlib::hardware {

/** A servo-actuated discrete shifter. */
struct DiscreteIOServoConfig {
  /**
   * `servo` selects gear `i` by moving to `gearPositions[i]` (0..1). With a
   * position sensor, a gear counts as engaged while the servo is within
   * `positionTolerance` of its position.
   */
  DiscreteIOServoConfig(ServoConfig servo, std::vector<double> gearPositions,
                        double positionTolerance)
      : servo{std::move(servo)},
        gearPositions{std::move(gearPositions)},
        positionTolerance{positionTolerance} {}

  /** The servo moving the shifter. */
  ServoConfig servo;
  /** Servo position per gear; the index matches the gear ratios. */
  std::vector<double> gearPositions;
  /** How close the measured position has to be to a gear's position. */
  double positionTolerance;
};

/**
 * DiscreteIO for a shifter whose gear is selected by a position servo.
 *
 * With a position sensor, the engaged gear is the one whose servo position
 * the sensor reads. That shows the actuator arrived, not that the gear
 * meshed. Without one, the commanded gear is reported as engaged as soon as
 * it is commanded. Either way, ShiftFeedback::kEncoderEstimate in the
 * DiscreteTransmissionConfig confirms engagement from the encoders instead.
 */
class DiscreteIOServo : public DiscreteIO {
 public:
  /**
   * @throws std::invalid_argument if there are no gears, a position is
   *         outside 0..1, or the tolerance is negative.
   */
  explicit DiscreteIOServo(const DiscreteIOServoConfig& config);

  void UpdateInputs(DiscreteIOInputs& inputs) override;

  /** @throws std::out_of_range if `gear` isn't one of the configured gears. */
  void SetGear(int gear) override;

  void Stop() override;

 private:
  /** Gear whose position `position` is within tolerance of, if any. */
  std::optional<int> GearAt(double position) const;

  std::vector<double> m_gearPositions;
  double m_tolerance;
  ServoActuator m_servo;
  std::optional<int> m_commandedGear;
};

}  // namespace gaitlib::hardware
