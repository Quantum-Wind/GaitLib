// Copyright (c) 2026 Quantum Wind
// SPDX-License-Identifier: BSD-3-Clause

#pragma once

namespace gaitlib {

/** Where a transmission learns which ratio is actually engaged. */
enum class ShiftFeedback {
  /**
   * The IO's own reading: CVTIOInputs::ratio or DiscreteIOInputs::engagedGear.
   * Use it when the actuator has a sensor that reports the ratio or gear.
   */
  kSensor,
  /**
   * TransmissionContext::estimatedRatio, the ratio implied by the drive motor
   * and wheel-side encoders. Use it when the actuator has no sensor of its own
   * (for example an open-loop servo). The estimate only exists while the wheel
   * turns, so below GaitModuleConfig::minRatioEstimationSpeed the transmission
   * has to assume.
   */
  kEncoderEstimate,
};

}  // namespace gaitlib
