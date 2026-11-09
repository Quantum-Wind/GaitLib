// Copyright (c) 2026 Quantum Wind
// SPDX-License-Identifier: BSD-3-Clause

#pragma once

#include <vector>

#include "gaitlib/transmission/Transmission.h"

namespace gaitlib {

/**
 * A transmission that never shifts.
 *
 * Use it for conventional fixed-ratio modules, such as the SDS MK5n baseline
 * the Gait module is tested against, so they run through exactly the same
 * GaitModule/GaitDrive code. It has no hardware (in simulation, set the
 * sim::SimGearbox ratio to match).
 */
class FixedTransmission : public Transmission {
 public:
  /** A transmission locked at `ratio`. */
  explicit FixedTransmission(double ratio = 1.0) : m_ratio{ratio} {}

  void Periodic(const TransmissionContext&) override {}
  void RequestRatio(double) override {}
  double GetEffectiveRatio() const override { return m_ratio; }
  double GetRatioSetpoint() const override { return m_ratio; }
  double GetMinRatio() const override { return m_ratio; }
  double GetMaxRatio() const override { return m_ratio; }
  std::vector<double> GetAvailableRatios() const override { return {m_ratio}; }
  /** Always kEngaged. */
  ShiftState GetShiftState() const override { return ShiftState::kEngaged; }
  DriveCommand GetDriveCommand() const override {
    return {DriveMode::kTrack, m_ratio};
  }
  void Stop() override {}

 private:
  double m_ratio;
};

}  // namespace gaitlib
