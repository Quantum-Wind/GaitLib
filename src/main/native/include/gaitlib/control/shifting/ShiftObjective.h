// Copyright (c) 2026 Quantum Wind
// SPDX-License-Identifier: BSD-3-Clause

#pragma once

namespace gaitlib {

/**
 * What the ratio is chosen for: the cost a ShiftPolicy minimizes, separate
 * from how the policy minimizes it.
 *
 * Each loop costs speedWeight * (wheel-speed tracking error, ft/s)^2 plus
 * energyWeight * (electrical energy, ft-lbf). GaitDrive picks the objective
 * from its GaitMode and passes it to the policy in ShiftContext::objective.
 *
 * Model-based policies (RatioSearchPolicy, MPCPolicy) minimize this
 * cost. Rule-based ones (PowerBandPolicy, SpeedThresholdPolicy,
 * NeuralNetworkPolicy) always aim for speed and ignore it.
 */
struct ShiftObjective {
  /** Cost per (ft/s)^2 of wheel-speed tracking error, each loop. */
  double speedWeight = 1.0;
  /** Cost per ft-lbf of electrical energy. */
  double energyWeight = 0.0;

  /** Performance: track the commanded speed, whatever it costs. */
  static constexpr ShiftObjective Speed() { return {1.0, 0.0}; }

  /** Battery saving: give up some acceleration for less energy. */
  static constexpr ShiftObjective Efficiency() { return {1.0, 4.38}; }
};

}  // namespace gaitlib
