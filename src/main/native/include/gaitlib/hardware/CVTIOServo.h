// Copyright (c) 2026 Quantum Wind
// SPDX-License-Identifier: BSD-3-Clause

#pragma once

#include <utility>
#include <vector>

#include "gaitlib/hardware/ServoActuator.h"
#include "gaitlib/transmission/CVTIO.h"

namespace gaitlib::hardware {

/** One measured point of a CVT's ratio across its actuator's travel. */
struct RatioCalibrationPoint {
  /** Servo position (0..1). */
  double position;
  /** CVT ratio at that position (input rotations per output rotation). */
  double ratio;
};

/** A servo-actuated CVT. */
struct CVTIOServoConfig {
  /**
   * `servo` sets the ratio, following `calibration`: at least two points,
   * positions strictly increasing in 0..1, ratios strictly increasing or
   * strictly decreasing. Measure them on the mechanism, since the ratio is
   * rarely linear in actuator position.
   */
  CVTIOServoConfig(ServoConfig servo,
                   std::vector<RatioCalibrationPoint> calibration)
      : servo{std::move(servo)}, calibration{std::move(calibration)} {}

  /** The servo moving the CVT. */
  ServoConfig servo;
  /** Ratio at measured servo positions, interpolated linearly in between. */
  std::vector<RatioCalibrationPoint> calibration;
};

/**
 * CVTIO for a CVT whose ratio is set by a position servo.
 *
 * The reported ratio comes from the servo's position sensor when it has one,
 * and from the commanded position otherwise. Without a sensor that is only
 * what was asked for, so pair it with ShiftFeedback::kEncoderEstimate in the
 * CVTTransmissionConfig. Before the first command (and with no sensor) it
 * reports the highest calibrated ratio, as CVTTransmission assumes.
 */
class CVTIOServo : public CVTIO {
 public:
  /** @throws std::invalid_argument for an invalid calibration. */
  explicit CVTIOServo(const CVTIOServoConfig& config);

  void UpdateInputs(CVTIOInputs& inputs) override;
  void SetRatio(double ratio) override;
  void Stop() override;

  /** Ratio at servo `position`, clamped to the calibrated range. */
  double PositionToRatio(double position) const;

  /** Servo position for `ratio`, clamped to the calibrated range. */
  double RatioToPosition(double ratio) const;

 private:
  ServoActuator m_servo;
  std::vector<double> m_positions;
  std::vector<double> m_ratios;
};

}  // namespace gaitlib::hardware
