// Copyright (c) 2026 Quantum Wind
// SPDX-License-Identifier: BSD-3-Clause

#include "TractionReport.h"

#include <system_error>

#include <fmt/format.h>

#include "FileTimestamp.h"

namespace {
/** A number, or "-" when there isn't one. */
std::string Optional(const std::optional<double>& value, int decimals) {
  return value ? fmt::format("{:.{}f}", *value, decimals) : "-";
}

std::optional<double> FootPounds(
    const std::optional<units::torque::foot_pound_t>& torque) {
  return torque ? std::optional{torque->value()} : std::nullopt;
}
}  // namespace

TractionReport::TractionReport(std::string_view mechanism,
                               const std::filesystem::path& directory)
    : m_mechanism{mechanism} {
  std::error_code error;
  std::filesystem::create_directories(directory, error);
  m_path = directory / fmt::format("traction-limit-{}-{}.csv", mechanism,
                                   FileTimestamp());
  m_file.open(m_path);
  m_file << "mechanism,point,outcome,failed phase,commanded ratio,"
            "input speed (rpm),reference ratio,slip load (ft-lb),"
            "peak load (ft-lb),max load (ft-lb),slipping measured ratio,"
            "slipping slip,slipping input power (hp),"
            "slipping output power (hp),slipping efficiency\n";
  m_file.flush();
}

void TractionReport::Add(const TractionResult& result,
                         const std::optional<EfficiencyResult>& slipping) {
  auto measured = slipping ? slipping->measuredRatio : std::nullopt;
  auto slip = slipping ? slipping->slip : std::nullopt;
  auto efficiency = slipping ? slipping->efficiency : std::nullopt;
  auto inputPower = slipping ? std::optional{slipping->inputPower.value()}
                             : std::nullopt;
  auto outputPower = slipping ? std::optional{slipping->outputPower.value()}
                              : std::nullopt;
  m_file << fmt::format(
      "{},{},{},{},{:.4f},{:.1f},{},{},{:.4f},{:.4f},{},{},{},{},{}\n",
      m_mechanism, result.index, TractionOutcomeName(result.outcome),
      result.failedPhase, result.point.ratio, result.point.inputSpeed.value(),
      Optional(result.referenceRatio, 4), Optional(FootPounds(result.slipLoad), 4),
      result.peakLoad.value(), result.point.maxLoad.value(),
      Optional(measured, 4), Optional(slip, 4), Optional(inputPower, 5),
      Optional(outputPower, 5), Optional(efficiency, 4));
  m_file.flush();  // keep what's measured if the sweep is cut short

  std::string detail;
  switch (result.outcome) {
    case TractionOutcome::kSlipped:
      detail = fmt::format("slipped at {} ft-lb (efficiency {})",
                           Optional(FootPounds(result.slipLoad), 3),
                           Optional(efficiency, 3));
      break;
    case TractionOutcome::kHeld:
      detail = fmt::format("held {:.3f} ft-lb without slipping",
                           result.peakLoad.value());
      break;
    case TractionOutcome::kInputSlowed:
      detail = fmt::format("input slowed at {:.3f} ft-lb",
                           result.peakLoad.value());
      break;
    case TractionOutcome::kSkipped:
      detail = fmt::format("skipped: {} timed out or gave no reference",
                           result.failedPhase);
      break;
  }
  m_lines.push_back(fmt::format("{:>3}  ratio {:>5.2f} (ref {:>6})  {:>6.0f} rpm  {}",
                                result.index, result.point.ratio,
                                Optional(result.referenceRatio, 3),
                                result.point.inputSpeed.value(), detail));
}

std::string TractionReport::FormatTable() const {
  std::string table = fmt::format("{} traction limit\n", m_mechanism);
  for (const auto& line : m_lines) {
    table += line + "\n";
  }
  return table;
}
