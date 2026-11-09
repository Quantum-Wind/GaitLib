// Copyright (c) 2026 Quantum Wind
// SPDX-License-Identifier: BSD-3-Clause

#pragma once

#include <memory>

#include <units/time.h>

#include "gaitlib/sim/SimGearbox.h"
#include "gaitlib/transmission/CVTIO.h"
#include "gaitlib/transmission/CVTTransmission.h"

namespace gaitlib::sim {

/** Actuator dynamics for CVTIOSim. */
struct CVTIOSimConstants {
  /** First-order time constant of the ratio actuator. */
  units::second_t timeConstant = 0.15_s;

  /** Simulation step; must match GaitModuleConfig::loopPeriod. */
  units::second_t loopPeriod = 20_ms;
};

/**
 * Simulated CVT actuator: the ratio follows the setpoint with a first-order
 * lag and is written to the shared SimGearbox for ModuleIOSim. Starts at the
 * torque end. Each UpdateInputs() call advances one loopPeriod.
 */
class CVTIOSim : public CVTIO {
 public:
  /** A simulated actuator for a CVT with `config`, driving `gearbox`. */
  CVTIOSim(const CVTTransmissionConfig& config,
           std::shared_ptr<SimGearbox> gearbox,
           const CVTIOSimConstants& constants = {});

  void UpdateInputs(CVTIOInputs& inputs) override;
  void SetRatio(double ratio) override;
  void Stop() override;

  /** Simulates the ratio sensor dropping out. */
  void SetConnected(bool connected) { m_connected = connected; }

 private:
  CVTTransmissionConfig m_config;
  std::shared_ptr<SimGearbox> m_gearbox;
  CVTIOSimConstants m_constants;
  double m_ratio;
  double m_setpoint;
  bool m_connected = true;
};

}  // namespace gaitlib::sim
