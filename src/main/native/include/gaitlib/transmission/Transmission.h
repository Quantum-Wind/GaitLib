// Copyright (c) 2026 Quantum Wind
// SPDX-License-Identifier: BSD-3-Clause

#pragma once

#include <optional>
#include <string_view>
#include <vector>

#include <units/angular_velocity.h>
#include <units/current.h>
#include <units/time.h>
#include <wpi/sendable/Sendable.h>
#include <wpi/sendable/SendableHelper.h>

namespace gaitlib {

/** What a transmission is doing right now. */
enum class ShiftState {
  /** A ratio is engaged and holding. */
  kEngaged,
  /** Moving toward a new ratio. */
  kShifting,
  /** No ratio engaged; the wheel is decoupled from the drive motor. */
  kNeutral,
  /** Sensor lost or a shift failed. The transmission holds its ratio. */
  kFault,
};

/** Human-readable name of a ShiftState, for telemetry. */
std::string_view ToString(ShiftState state);

/** Module measurements a transmission gets every loop. */
struct TransmissionContext {
  /** Drive motor rotor velocity. */
  units::revolutions_per_minute_t driveMotorVelocity = 0_rpm;
  /** Wheel-side (transmission output) velocity. */
  units::revolutions_per_minute_t wheelVelocity = 0_rpm;
  /** Drive motor stator current. */
  units::ampere_t driveCurrent = 0_A;
  /** Ratio implied by the encoders (see EstimateRatio()), when measurable. */
  std::optional<double> estimatedRatio;
  /** Time since the previous loop. */
  units::second_t dt = 20_ms;
};

/** How the module should run the drive motor this loop. */
enum class DriveMode {
  /** Track the commanded wheel speed through `ratio`. */
  kTrack,
  /**
   * Spin the motor to match the *measured* wheel speed through `ratio`, so
   * the next gear can engage without a speed mismatch.
   */
  kRevMatch,
  /** Cut drive torque: the drive motor coasts (ModuleIO::SetDriveNeutral()). */
  kNeutral,
};

/** A transmission's instruction to the module for the drive motor. */
struct DriveCommand {
  /** What the drive motor does. */
  DriveMode mode = DriveMode::kTrack;
  /** Ratio the drive motor setpoint is computed through. */
  double ratio = 1.0;
};

/**
 * The common interface every Gait shifting mechanism implements.
 *
 * GaitModule only talks to this interface, so the same module and drive code
 * runs a CVT (CVTTransmission), a discrete shifter (DiscreteTransmission), or
 * a fixed-ratio baseline (FixedTransmission). Ratios use the GaitLib
 * convention (input rotations per output rotation; see GaitModuleConfig).
 *
 * Per loop, GaitModule calls Periodic(), then RequestRatio() with what the
 * ShiftPolicy wants, then GetDriveCommand() to decide what the drive motor
 * does while the mechanism gets there.
 */
class Transmission : public wpi::Sendable,
                     public wpi::SendableHelper<Transmission> {
 public:
  ~Transmission() override = default;

  /** Reads the transmission's sensors and advances any shift in progress. */
  virtual void Periodic(const TransmissionContext& context) = 0;

  /**
   * Asks for a ratio. The mechanism decides how (and whether) to get there:
   * a CVT moves toward it continuously, a discrete shifter picks a gear, and
   * either may refuse while an interlock is active.
   */
  virtual void RequestRatio(double ratio) = 0;

  /** Ratio the drive is actually running through right now. */
  virtual double GetEffectiveRatio() const = 0;

  /** Ratio the mechanism is moving to. */
  virtual double GetRatioSetpoint() const = 0;

  /** Speed (overdrive) end of the range. */
  virtual double GetMinRatio() const = 0;

  /** Torque end of the range. */
  virtual double GetMaxRatio() const = 0;

  /** Every selectable ratio; empty for a continuously variable mechanism. */
  virtual std::vector<double> GetAvailableRatios() const = 0;

  /** What the mechanism is doing right now. */
  virtual ShiftState GetShiftState() const = 0;

  /** What the drive motor should do this loop. */
  virtual DriveCommand GetDriveCommand() const = 0;

  /** Neutral the shifting actuator. */
  virtual void Stop() = 0;

  /** Clamps a ratio into [GetMinRatio(), GetMaxRatio()]. */
  double ClampRatio(double ratio) const;

  /**
   * Publishes ratio, setpoint, and shift state. Implementations add their
   * own properties on top.
   */
  void InitSendable(wpi::SendableBuilder& builder) override;
};

}  // namespace gaitlib
