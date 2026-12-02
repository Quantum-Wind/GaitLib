// Copyright (c) 2026 Quantum Wind
// SPDX-License-Identifier: BSD-3-Clause

#pragma once

#include <memory>
#include <vector>

#include "gaitlib/control/actuation/CVTActuatorController.h"
#include "gaitlib/transmission/CVTIO.h"
#include "gaitlib/transmission/RatioEstimateFilter.h"
#include "gaitlib/transmission/ShiftFeedback.h"
#include "gaitlib/transmission/ShiftInterlocks.h"
#include "gaitlib/transmission/Transmission.h"

namespace gaitlib {

/** Range and behavior of a continuously variable transmission. */
struct CVTTransmissionConfig {
  /**
   * A CVT with the ratio range [`minRatio`, `maxRatio`], protecting a drive
   * motor limited to `maxMotorSpeed`.
   */
  CVTTransmissionConfig(double minRatio, double maxRatio,
                        units::revolutions_per_minute_t maxMotorSpeed)
      : minRatio{minRatio}, maxRatio{maxRatio}, interlocks{maxMotorSpeed} {}

  /** Ratio at the speed (overdrive) end of the CVT's travel. */
  double minRatio;

  /** Ratio at the torque end of the CVT's travel. */
  double maxRatio;

  /**
   * The CVT counts as engaged once the measured ratio is within this of the
   * setpoint (for engageTime).
   */
  double shiftingTolerance = 0.02;

  /**
   * Once engaged, the CVT only counts as shifting again when the measured
   * ratio is further than this from the setpoint, or the setpoint moves by
   * more than shiftingTolerance. Wider than shiftingTolerance gives the state
   * hysteresis, so a noisy measurement near the edge doesn't flip it every
   * loop. Anything narrower acts as shiftingTolerance.
   */
  double releaseTolerance = 0.02;

  /**
   * The measured ratio has to stay within shiftingTolerance this long before
   * the CVT counts as engaged.
   */
  units::second_t engageTime = 0_s;

  /**
   * kEncoderEstimate: time constant of the low-pass filter on the estimate
   * (RatioEstimateFilter). Zero uses the raw estimate. The filtered ratio also
   * sets the drive command, so a long one makes the drive lag the CVT.
   */
  units::second_t ratioFilterTimeConstant = 0_s;

  /**
   * Where the measured ratio comes from: CVTIOInputs::ratio (kSensor), or the
   * encoder estimate for an actuator without a ratio sensor
   * (kEncoderEstimate). With the estimate, the last known ratio is held while
   * the wheel is too slow to estimate it.
   */
  ShiftFeedback feedback = ShiftFeedback::kSensor;

  /** When the CVT refuses to move. */
  ShiftInterlocks interlocks;
};

/**
 * Continuously variable transmission: any ratio in a continuous range.
 *
 * The drive motor setpoint is always computed through the *measured* ratio,
 * not the setpoint, so the wheel tracks the commanded speed while the
 * actuator is still moving. This is the actuator-lag compensation of
 * Kim & Kim (2000).
 *
 * If the ratio sensor disconnects, the transmission reports kFault, stops
 * moving the actuator, and falls back to the encoder ratio estimate.
 *
 * The ratio loop belongs to the CVTIO by default. SetActuatorController() runs
 * it on the roboRIO instead: once a ratio is requested, the controller runs
 * every Periodic() until Stop().
 */
class CVTTransmission : public Transmission {
 public:
  /** A CVT driven through `io`. */
  CVTTransmission(const CVTTransmissionConfig& config,
                  std::unique_ptr<CVTIO> io);

  void Periodic(const TransmissionContext& context) override;
  void RequestRatio(double ratio) override;
  double GetEffectiveRatio() const override { return m_ratio; }
  double GetRatioSetpoint() const override { return m_setpoint; }
  double GetMinRatio() const override { return m_config.minRatio; }
  double GetMaxRatio() const override { return m_config.maxRatio; }
  std::vector<double> GetAvailableRatios() const override { return {}; }
  /**
   * kShifting while the measured ratio is away from the setpoint (with the
   * hysteresis of shiftingTolerance, releaseTolerance and engageTime); kFault
   * without the ratio sensor.
   */
  ShiftState GetShiftState() const override { return m_state; }
  DriveCommand GetDriveCommand() const override;
  void Stop() override;

  /**
   * Runs the ratio loop in `controller` from now on, or leaves it to the CVTIO
   * if null. The actuator stops until the next RequestRatio().
   *
   * @throws std::invalid_argument if the CVTIO can't take actuator voltage.
   */
  void SetActuatorController(std::unique_ptr<CVTActuatorController> controller);

  /** Latest hardware readings. */
  const CVTIOInputs& GetInputs() const { return m_inputs; }
  /** The configuration this CVT was built with. */
  const CVTTransmissionConfig& GetConfig() const { return m_config; }

  /** Adds the actuator position to the common transmission telemetry. */
  void InitSendable(wpi::SendableBuilder& builder) override;

 private:
  /** Works out m_state from the measured ratio this loop. */
  void UpdateState(units::second_t dt);

  CVTTransmissionConfig m_config;
  std::unique_ptr<CVTIO> m_io;
  std::unique_ptr<CVTActuatorController> m_actuatorController;
  bool m_actuatorLoopActive = false;
  CVTIOInputs m_inputs;
  TransmissionContext m_context;
  double m_ratio;
  double m_setpoint;
  ShiftState m_state = ShiftState::kEngaged;
  /** Setpoint the CVT last engaged at. */
  double m_engagedSetpoint;
  /** How long the measured ratio has been within shiftingTolerance. */
  units::second_t m_withinTime = 0_s;
  RatioEstimateFilter m_estimateFilter;
};

}  // namespace gaitlib
