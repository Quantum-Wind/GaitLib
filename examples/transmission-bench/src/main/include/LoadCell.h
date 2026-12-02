// Copyright (c) 2026 Quantum Wind
// SPDX-License-Identifier: BSD-3-Clause

#pragma once

#include <memory>

#include <units/force.h>
#include <units/length.h>
#include <units/torque.h>

#include "BenchConstants.h"
#include "LoadCellIO.h"

/**
 * A load cell on a lever arm, read through a LoadCellIO.
 *
 * force = (reading - tare) * scale, torque = force * arm. Tare with no load on
 * the arm; calibrate by hanging a known weight at the load cell. That works
 * whatever the cell's microcontroller sends: raw ADC counts, or a force it
 * already scaled (tare and scale then just correct it).
 */
class LoadCell {
 public:
  /**
   * A cell read through `io`, `armLength` from the shaft axis, with an
   * initial `scale` (force per raw count) and `fullScale` (largest raw
   * magnitude that isn't a saturated or faulty reading).
   */
  LoadCell(std::unique_ptr<LoadCellIO> io, units::inch_t armLength,
           pounds_per_count_t scale, double fullScale);

  /** Reads the hardware. Call once per loop, before the getters. */
  void Update();

  /**
   * Zeroes the reading at the current (unloaded) reading. Returns false, and
   * does nothing, while disconnected.
   */
  bool Tare();

  /**
   * Sets the scale so the current reading equals `knownForce`. Tare first.
   * Returns false, and does nothing, while disconnected or if the reading
   * hasn't moved off the tare.
   */
  bool Calibrate(units::force::pound_t knownForce);

  /**
   * Uses `tare` as the zero-force reading and `scale` as the force per count,
   * for example from a LoadCellCalibrator run.
   */
  void SetCalibration(double tare, pounds_per_count_t scale) {
    m_tare = tare;
    m_scale = scale;
  }

  /** Latest raw reading. */
  double GetReading() const { return m_inputs.reading; }

  /** Force on the cell. */
  units::force::pound_t GetForce() const;

  /** Torque about the shaft: force times arm. */
  units::torque::foot_pound_t GetTorque() const;

  /**
   * False when readings stopped arriving, or the reading is at full scale
   * (a saturated ADC or a broken cell wire).
   */
  bool IsConnected() const;

  /** Force per raw count in use. */
  pounds_per_count_t GetScale() const { return m_scale; }
  /** Raw reading treated as zero force. */
  double GetTare() const { return m_tare; }

 private:
  std::unique_ptr<LoadCellIO> m_io;
  LoadCellIOInputs m_inputs;
  units::inch_t m_arm;
  pounds_per_count_t m_scale;
  double m_fullScale;
  double m_tare = 0.0;
};
