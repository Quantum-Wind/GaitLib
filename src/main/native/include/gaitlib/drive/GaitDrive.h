// Copyright (c) 2026 Quantum Wind
// SPDX-License-Identifier: BSD-3-Clause

#pragma once

#include <array>
#include <memory>
#include <optional>
#include <string_view>

// SwerveDriveOdometry passes a not-yet-constructed member to its base by
// reference (only stored, never read), which newer GCCs flag.
#if defined(__GNUC__) && !defined(__clang__)
#pragma GCC diagnostic push
#pragma GCC diagnostic ignored "-Wmaybe-uninitialized"
#endif
#include <frc/estimator/SwerveDrivePoseEstimator.h>
#if defined(__GNUC__) && !defined(__clang__)
#pragma GCC diagnostic pop
#endif
#include <frc/geometry/Pose2d.h>
#include <frc/geometry/Translation2d.h>
#include <frc/kinematics/ChassisSpeeds.h>
#include <frc/kinematics/SwerveDriveKinematics.h>
#include <units/energy.h>
#include <units/time.h>
#include <units/velocity.h>
#include <units/voltage.h>
#include <wpi/array.h>
#include <wpi/sendable/Sendable.h>
#include <wpi/sendable/SendableHelper.h>

#include "gaitlib/control/shifting/ShiftObjective.h"
#include "gaitlib/control/shifting/ShiftPolicy.h"
#include "gaitlib/drive/GaitModule.h"
#include "gaitlib/drive/GyroIO.h"

namespace gaitlib {

/** What GaitDrive picks the drivetrain's ratio for. */
enum class GaitMode {
  /** Speed mode while the battery is healthy, efficiency mode once it sags. */
  kAuto,
  /** The policy aims for GaitDriveConfig::speedObjective. */
  kSpeed,
  /** The policy aims for GaitDriveConfig::efficiencyObjective. */
  kEfficiency,
  /** No policy: the ratio set with SetManualRatio(). */
  kManual,
};

/** Human-readable name of a GaitMode, for telemetry. */
std::string_view ToString(GaitMode mode);

/** Drivetrain geometry and mode settings. */
struct GaitDriveConfig {
  /**
   * Module positions relative to robot center, in the same order as the
   * modules passed to GaitDrive (default: FL, FR, BL, BR on a 24" square).
   */
  std::array<frc::Translation2d, 4> moduleLocations{
      frc::Translation2d{1_ft, 1_ft}, frc::Translation2d{1_ft, -1_ft},
      frc::Translation2d{-1_ft, 1_ft}, frc::Translation2d{-1_ft, -1_ft}};

  /** Module speeds are desaturated to this. */
  units::feet_per_second_t maxModuleSpeed = 16.4_fps;

  /** Objective for GaitMode::kSpeed. */
  ShiftObjective speedObjective = ShiftObjective::Speed();

  /** Objective for GaitMode::kEfficiency. */
  ShiftObjective efficiencyObjective = ShiftObjective::Efficiency();

  /** In kAuto, efficiency mode takes over below this battery voltage. */
  units::volt_t autoEfficiencyVoltage = 11_V;

  /** Period between Periodic()/Drive() calls. */
  units::second_t loopPeriod = 20_ms;
};

/**
 * A four-module Gait drivetrain: kinematics, pose estimation, and
 * coordinated shifting.
 *
 * Every loop, one ratio is picked for the whole drivetrain (from the fastest
 * module's speed) and requested of every module, so all four transmissions
 * shift together instead of fighting each other in different ratios.
 *
 * The GaitMode decides what the ratio is for (a ShiftObjective) and the
 * ShiftPolicy decides how to get it, so one policy serves every mode. Use a
 * model-based policy (RatioSearchPolicy or MPCPolicy) for efficiency
 * mode to do anything: rule-based policies always aim for speed.
 *
 *   drive.Periodic();
 *   drive.Drive(speeds, true);
 */
class GaitDrive : public wpi::Sendable,
                  public wpi::SendableHelper<GaitDrive> {
 public:
  /**
   * @param gyro May be null; heading then comes from module kinematics.
   * @param policy How the ratio is picked in kSpeed and kEfficiency.
   * @throws std::invalid_argument if a module or the policy is null.
   */
  GaitDrive(const GaitDriveConfig& config,
            std::array<std::unique_ptr<GaitModule>, 4> modules,
            std::unique_ptr<GyroIO> gyro, std::unique_ptr<ShiftPolicy> policy);

  /** Reads every module and the gyro, and updates the pose estimate. */
  void Periodic();

  /** Drives at chassis speeds, field- or robot-relative. */
  void Drive(const frc::ChassisSpeeds& speeds, bool fieldRelative);

  /** Applies module states (desaturated), with one shared ratio. */
  void SetModuleStates(wpi::array<frc::SwerveModuleState, 4> states);

  /** Neutral every module. */
  void Stop();

  /** Selects how the drivetrain ratio is chosen. Defaults to kAuto. */
  void SetGaitMode(GaitMode mode) { m_mode = mode; }
  /** The selected mode (possibly kAuto). */
  GaitMode GetGaitMode() const { return m_mode; }

  /** The mode in effect after resolving kAuto. */
  GaitMode GetActiveMode() const;

  /** The objective in effect, or nullopt in kManual. */
  std::optional<ShiftObjective> GetActiveObjective() const;

  /** Ratio used in GaitMode::kManual. Defaults to 1. */
  void SetManualRatio(double ratio) { m_manualRatio = ratio; }

  /**
   * Replaces the policy picking the ratio in kSpeed and kEfficiency, for
   * example to compare policies on the same robot.
   * @throws std::invalid_argument if `policy` is null; the old one is kept.
   */
  void SetShiftPolicy(std::unique_ptr<ShiftPolicy> policy);

  /** The policy picking the ratio (for its telemetry). */
  ShiftPolicy& GetShiftPolicy() { return *m_policy; }

  /** Estimated field pose. */
  frc::Pose2d GetPose() const;
  /** Resets the pose estimate to `pose`. */
  void ResetPose(const frc::Pose2d& pose);
  /** Fuses a vision pose measured at `timestamp` (FPGA time) into the estimate.
   */
  void AddVisionMeasurement(const frc::Pose2d& pose, units::second_t timestamp);

  /** Heading from the gyro, or from kinematics when it is disconnected. */
  frc::Rotation2d GetHeading() const;

  /** Measured robot-relative chassis speeds. */
  frc::ChassisSpeeds GetChassisSpeeds() const;

  /**
   * The module states last sent by Drive() or SetModuleStates(), after
   * desaturation. All zero until the first command.
   */
  const wpi::array<frc::SwerveModuleState, 4>& GetDesiredModuleStates() const {
    return m_desiredStates;
  }

  /** Total drive energy of all four modules. */
  units::energy::foot_pound_t GetEnergy() const;

  /** Last battery voltage read. */
  units::volt_t GetBatteryVoltage() const { return m_batteryVoltage; }

  /** Module `index`, in construction order. */
  GaitModule& GetModule(size_t index) { return *m_modules.at(index); }
  /** Kinematics built from GaitDriveConfig::moduleLocations. */
  const frc::SwerveDriveKinematics<4>& GetKinematics() const {
    return m_kinematics;
  }
  /** Latest gyro readings. */
  const GyroIOInputs& GetGyroInputs() const { return m_gyroInputs; }

  /** Publishes mode, ratio, pose, heading, battery voltage, and energy. */
  void InitSendable(wpi::SendableBuilder& builder) override;

 private:
  wpi::array<frc::SwerveModulePosition, 4> GetModulePositions() const;
  wpi::array<frc::SwerveModuleState, 4> GetModuleStates() const;

  GaitDriveConfig m_config;
  std::array<std::unique_ptr<GaitModule>, 4> m_modules;
  std::unique_ptr<GyroIO> m_gyro;
  std::unique_ptr<ShiftPolicy> m_policy;
  double m_manualRatio = 1.0;
  GaitMode m_mode = GaitMode::kAuto;

  GyroIOInputs m_gyroInputs;
  frc::Rotation2d m_kinematicHeading;
  wpi::array<frc::SwerveModulePosition, 4> m_lastPositions;
  wpi::array<frc::SwerveModuleState, 4> m_desiredStates{wpi::empty_array};
  units::volt_t m_batteryVoltage = 12_V;

  frc::SwerveDriveKinematics<4> m_kinematics;
  frc::SwerveDrivePoseEstimator<4> m_poseEstimator;
};

}  // namespace gaitlib
