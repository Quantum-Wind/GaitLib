// Copyright (c) 2026 Quantum Wind
// SPDX-License-Identifier: BSD-3-Clause

#pragma once

#include "LoadCellIO.h"

/** Simulated load cell: BenchSim sets the reading it reports. */
class LoadCellIOSim : public LoadCellIO {
 public:
  void UpdateInputs(LoadCellIOInputs& inputs) override {
    inputs.connected = m_connected;
    inputs.reading = m_reading;
  }

  /** Raw reading reported from the next UpdateInputs(). */
  void SetReading(double reading) { m_reading = reading; }
  /** Simulates the cell (or its link) dropping out. */
  void SetConnected(bool connected) { m_connected = connected; }

 private:
  double m_reading = 0.0;
  bool m_connected = true;
};
