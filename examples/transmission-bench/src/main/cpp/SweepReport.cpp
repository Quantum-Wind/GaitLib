// Copyright (c) 2026 Quantum Wind
// SPDX-License-Identifier: BSD-3-Clause

#include "SweepReport.h"

#include <system_error>

#include <fmt/format.h>

#include "FileTimestamp.h"

namespace {
/** A ratio or efficiency, or "-" when there isn't one. */
std::string Optional(const std::optional<double>& value, int decimals) {
  return value ? fmt::format("{:.{}f}", *value, decimals) : "-";
}

/** A point's input command: its voltage, or its speed setpoint. */
std::string Input(const OperatingPoint& point) {
  return point.inputVoltage
             ? fmt::format("{:>6.2f} V  ", point.inputVoltage->value())
             : fmt::format("{:>6.0f} rpm", point.inputSpeed.value());
}
}  // namespace

SweepReport::SweepReport(std::string_view mechanism,
                         const std::filesystem::path& directory)
    : m_mechanism{mechanism} {
  std::error_code error;
  std::filesystem::create_directories(directory, error);
  m_path = directory / fmt::format("{}-{}.csv", mechanism, FileTimestamp());
  m_file.open(m_path);
  m_file << "mechanism,point,measured,failed phase,commanded ratio,"
            "commanded voltage (V),measured ratio,slip,input speed (rpm),output speed (rpm),"
            "load setpoint (ft-lb),input torque (ft-lb),output torque (ft-lb),"
            "input power (hp),output power (hp),output power std dev (hp),"
            "efficiency,electrical power (hp),system efficiency,samples\n";
  m_file.flush();
}

void SweepReport::Add(const FinishedPoint& point,
                      const EfficiencyResult& result) {
  m_file << fmt::format(
      "{},{},{},{},{:.4f},{},{},{},{:.1f},{:.1f},{:.3f},{:.4f},{:.4f},{:.5f},{:.5f},"
      "{:.5f},{},{:.5f},{},{}\n",
      m_mechanism, point.index, point.measured, point.failedPhase,
      point.point.ratio,
      point.point.inputVoltage
          ? fmt::format("{:.3f}", point.point.inputVoltage->value())
          : "",
      Optional(result.measuredRatio, 4),
      Optional(result.slip, 4), result.inputSpeed.value(), result.outputSpeed.value(),
      point.point.loadTorque.value(), result.inputTorque.value(),
      result.outputTorque.value(), result.inputPower.value(),
      result.outputPower.value(), result.outputPowerStdDev.value(),
      Optional(result.efficiency, 4), result.electricalPower.value(),
      Optional(result.systemEfficiency, 4), result.samples);
  m_file.flush();  // keep what's measured if the sweep is cut short

  m_lines.push_back(
      point.measured
          ? fmt::format("{:>3}  ratio {:>5.2f} (meas {:>6}, slip {:>6})  "
                        "{}  {:>6.0f} rpm  {:>5.2f} ft-lb  efficiency {:>6}  "
                        "system {:>6}",
                        point.index, point.point.ratio,
                        Optional(result.measuredRatio, 3),
                        Optional(result.slip, 3), Input(point.point),
                        result.inputSpeed.value(),
                        point.point.loadTorque.value(),
                        Optional(result.efficiency, 3),
                        Optional(result.systemEfficiency, 3))
          : fmt::format("{:>3}  ratio {:>5.2f}  {}  {:>5.2f} ft-lb  "
                        "skipped: {} timed out",
                        point.index, point.point.ratio, Input(point.point),
                        point.point.loadTorque.value(), point.failedPhase));
}

std::string SweepReport::FormatTable() const {
  std::string table = fmt::format("{} efficiency sweep\n", m_mechanism);
  for (const auto& line : m_lines) {
    table += line + "\n";
  }
  return table;
}
