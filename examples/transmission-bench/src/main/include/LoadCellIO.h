// Copyright (c) 2026 Quantum Wind
// SPDX-License-Identifier: BSD-3-Clause

#pragma once

/** Everything a LoadCell reads from its hardware each loop. */
struct LoadCellIOInputs {
  /** False when no reading has arrived recently. */
  bool connected = false;

  /**
   * Latest raw reading, in the sensor's own units (ADC counts, or whatever
   * the load cell's microcontroller sends). LoadCell tares and scales it.
   */
  double reading = 0.0;
};

/**
 * Hardware that reads the load cell. LoadCellIOSerial reads the Pico on the
 * cell; LoadCellIOSim is the simulation. Another link (I2C, CAN) is another
 * implementation.
 */
class LoadCellIO {
 public:
  virtual ~LoadCellIO() = default;

  /** Refreshes the inputs from hardware. Called once per loop. */
  virtual void UpdateInputs(LoadCellIOInputs& inputs) = 0;
};
