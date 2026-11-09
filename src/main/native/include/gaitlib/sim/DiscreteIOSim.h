// Copyright (c) 2026 Quantum Wind
// SPDX-License-Identifier: BSD-3-Clause

#pragma once

#include <memory>
#include <optional>

#include <units/time.h>

#include "gaitlib/sim/SimGearbox.h"
#include "gaitlib/transmission/DiscreteIO.h"
#include "gaitlib/transmission/DiscreteTransmission.h"

namespace gaitlib::sim {

/** Actuator timing for DiscreteIOSim. */
struct DiscreteIOSimConstants {
  /** Time from SetGear() to the new gear engaging. */
  units::second_t shiftTime = 60_ms;

  /** Simulation step; must match GaitModuleConfig::loopPeriod. */
  units::second_t loopPeriod = 20_ms;
};

/**
 * Simulated discrete shifter: SetGear() drops into neutral, and the new gear
 * engages shiftTime later. The engaged ratio (or neutral) is written to the
 * shared SimGearbox for ModuleIOSim. Starts in config.initialGear. Each
 * UpdateInputs() call advances one loopPeriod.
 */
class DiscreteIOSim : public DiscreteIO {
 public:
  /** A simulated shifter with the gears in `config`, driving `gearbox`. */
  DiscreteIOSim(const DiscreteTransmissionConfig& config,
                std::shared_ptr<SimGearbox> gearbox,
                const DiscreteIOSimConstants& constants = {});

  void UpdateInputs(DiscreteIOInputs& inputs) override;
  void SetGear(int gear) override;
  void Stop() override {}

  /** Simulates a missed shift: the commanded gear never engages. */
  void SetFailToEngage(bool fail) { m_failToEngage = fail; }

  /** Simulates the gear sensor dropping out. */
  void SetConnected(bool connected) { m_connected = connected; }

 private:
  void Publish();

  DiscreteTransmissionConfig m_config;
  std::shared_ptr<SimGearbox> m_gearbox;
  DiscreteIOSimConstants m_constants;
  std::optional<int> m_engaged;
  int m_target;
  units::second_t m_shiftElapsed = 0_s;
  bool m_failToEngage = false;
  bool m_connected = true;
};

}  // namespace gaitlib::sim
