# Getting started {#getting_started}

GaitLib runs a Gait module: a swerve module whose drive ratio can change mid-match. This page wires
up one simulated drivetrain end to end. The other guides cover each piece in depth:

- @ref transmissions covers the two shifting mechanisms and how a shift runs.
- @ref shift_policies covers how the wanted ratio is chosen.
- @ref writing_io covers connecting real hardware.
- @ref drive_control covers the optional LQI drive velocity loop.
- @ref drive_cycle_analysis covers comparing ratios against the MK5n baseline.

## Install

Add `GaitLib.json` from the latest GitHub release to the robot project's `vendordeps/`. For CTRE
hardware, also add `GaitLibPhoenix6.json` from the same release (it requires Phoenix 6).

## The layers

```
GaitDrive          four modules, kinematics, pose estimation, one shared ratio
  GaitModule       steer + drive for one module
    ModuleIO       drive/steer hardware (ModuleIOTalonFX, sim::ModuleIOSim, or your own)
    Transmission   the shifting mechanism (CVTTransmission, DiscreteTransmission, FixedTransmission)
      CVTIO / DiscreteIO   the shifting actuator's hardware
  ShiftObjective   what the ratio is for (speed or energy), picked by the GaitMode
  ShiftPolicy      how the ratio is computed: ratio search, MPC, power band, neural network, ...
```

Every mechanism implements the same `gaitlib::Transmission` interface, so `GaitModule` and
`GaitDrive` don't change when the mechanism does. The discrete and continuous designs can be
developed side by side and swapped with one line.

## A simulated drivetrain

```cpp
#include <gaitlib/control/shifting/RatioSearchPolicy.h>
#include <gaitlib/drive/GaitDrive.h>
#include <gaitlib/sim/CVTIOSim.h>
#include <gaitlib/sim/ModuleIOSim.h>
#include <gaitlib/transmission/CVTTransmission.h>

using namespace gaitlib;

std::unique_ptr<GaitModule> MakeSimModule(const GaitModuleConfig& config,
                                          const CVTTransmissionConfig& cvt) {
  // The gearbox links the transmission sim to the drive sim.
  auto gearbox = std::make_shared<sim::SimGearbox>();
  return std::make_unique<GaitModule>(
      config, std::make_unique<sim::ModuleIOSim>(config, gearbox),
      std::make_unique<CVTTransmission>(
          cvt, std::make_unique<sim::CVTIOSim>(cvt, gearbox)));
}

GaitModuleConfig config;        // fill in from CAD
CVTTransmissionConfig cvt{/*minRatio=*/0.5, /*maxRatio=*/2.0,  // from CAD
                          /*maxMotorSpeed=*/6000_rpm};        // from your motor

std::array<std::unique_ptr<GaitModule>, 4> modules;
for (auto& module : modules) {
  module = MakeSimModule(config, cvt);
}

// How the ratio is picked; the GaitMode decides what it's picked for.
// The model describes your hardware; GaitLib assumes none.
DriveModel model{config, frc::DCMotor::KrakenX60(1), /*massPerModule=*/28.75_lb,
                 /*currentLimit=*/80_A};
RatioSearchPolicyConfig search{
    model, RatioSearchPolicyConfig::RatioSweep(cvt.minRatio, cvt.maxRatio, 16)};

GaitDrive drive{GaitDriveConfig{}, std::move(modules), /*gyro=*/nullptr,
                std::make_unique<RatioSearchPolicy>(search)};

// Every robot loop:
drive.Periodic();
drive.Drive(speeds, /*fieldRelative=*/true);
```

To try the discrete shifter instead, build each module's transmission from a
`DiscreteTransmission` and `sim::DiscreteIOSim`. Nothing else changes.

## Modes

`GaitDrive::SetGaitMode()` picks what the ratio is chosen for. The policy stays the same; the mode
changes the objective it's given (see @ref shift_policies):

| Mode | Ratio comes from |
|---|---|
| `kAuto` (default) | `kSpeed`, switching to `kEfficiency` when the battery drops below `GaitDriveConfig::autoEfficiencyVoltage` |
| `kSpeed` | the policy, aiming for `GaitDriveConfig::speedObjective` |
| `kEfficiency` | the policy, aiming for `GaitDriveConfig::efficiencyObjective` |
| `kManual` | `GaitDrive::SetManualRatio()` (the policy isn't used) |

A driver button that toggles `kSpeed`/`kEfficiency` is the simplest way to give the drive team the
mid-match choice the Gait module was designed for.

## Telemetry and logs

`GaitDrive`, `GaitModule`, and every `Transmission` are `wpi::Sendable`. Publish them with
`frc::SmartDashboard::PutData()`, then call `frc::DataLogManager::Start()` in `RobotInit()` to log
everything (ratios, shift states, current, energy) for test analysis.

## Running the example in simulation

`examples/gait-drive` is a full robot program. In simulation it runs **every combination** of
transmission (CVT, geared two-speed) and shift policy (ratio search, MPC, power band, speed
threshold, neural network, fixed manual ratio) at once: 12 drivetrains, each in its own lane down
the field. Each module is a `sim::ModuleIOSim` carrying a quarter of the robot's mass, at the same
current limit the drive-cycle tool uses, so speeds and acceleration line up with
@ref drive_cycle_analysis. A real robot runs one drivetrain: the CVT with ratio search.

1. Start it:

   ```bash
   ./gradlew prepareExample                         # from the repo root
   cd examples/gait-drive && ./gradlew simulateNative
   ```

2. In AdvantageScope, choose **File > Import Layout** and pick
   `examples/gait-drive/advantagescope/GaitDrive.json`. Then choose **File > Connect to Simulator**.
   The layout's tabs:
   - **Race:** all 12 robots on the 2026 field, with CVTs in blue bumpers (the top six lanes) and
     geared ones in orange.
   - **One tab per combination**, for example `CVT · MPC`: wheel speed against the command and
     drive current (left axis), the ratio against its setpoint (right axis), and the shift state.
   - **Energy:** every combination's energy use on one graph.
3. In the sim GUI, pick the test on **NetworkTables > SmartDashboard > Auto Test**, then enable
   **Autonomous** in the driver station. Every drivetrain drives the same distance at full
   throttle, then brakes at the same rate (15 ft/s²) to rest on the line, so they all finish in
   the same place:
   - **Speed (40 ft)**, in speed mode: compare the time to cover it.
   - **Efficiency (10 ft)**, in efficiency mode: compare the energy it took.

   Each one's `Auto/Distance (ft)`, `Auto/Time (s)`, `Auto/Energy (ft-lb)` and `Auto/Finished` are
   published live. When the last one finishes, the robot program prints a ranked results table to
   the terminal running `simulateNative`. Time and energy are taken once each one is at rest on
   the line, so braking counts. The energy meter counts power used to brake as spent (it sums
   |volts × amps|).

   The model has no rolling resistance or transmission losses, so energy at the line is mostly the
   robot's kinetic energy. The efficiency test separates policies by how hard they accelerate, not
   by losses. Run the release build (`simulateNative`'s default): in a debug build, MPC misses its
   solve deadline and falls behind.
4. The other modes:
   - **Teleop** to drive them all with one stick: the left stick translates (field-relative), the
     right stick turns, and A, B, and X select speed, efficiency, and auto mode for all of them.
     Without a gamepad, drag **Keyboard 0** onto Joystick 0 in the sim GUI's Joysticks panel.
   - **Test** for the bench test, which alternates between the ends of the ratio range.

`./gradlew check` in the example runs both tests under simulated time and checks that every
combination covers the distance and reports its time and energy.

Each combination publishes under `/Gait/<Mechanism>/<Policy>/` (for example `/Gait/CVT/MPC/`), and
everything also goes into the `.wpilog` under `examples/gait-drive/logs/`:

| Topic | Type |
|---|---|
| `Pose` | `Pose2d` |
| `MeasuredStates`, `DesiredStates` | `SwerveModuleState[]` |
| `Speed (ft-s)`, `Commanded Speed (ft-s)` | number |
| `Ratio`, `Ratio Setpoint` | number |
| `Current (A)` (mean of the four modules), `Motor Speed (RPM)` | number |
| `Energy (ft-lb)` | number |
| `Mode`, `Shift State` | string |
| `Auto/Distance (ft)`, `Auto/Time (s)`, `Auto/Energy (ft-lb)` | number |
| `Auto/Finished` | boolean |

Each combination's `GaitDrive` is also on SmartDashboard as a Sendable, for example
`Drive (CVT, MPC)`.

## Measuring a transmission's efficiency

`examples/transmission-bench` is the robot program for the efficiency test bench:
- one Falcon 500 drives the transmission input;
- a second Falcon 500 loads the output;
- a load cell on a reaction arm measures the output torque;
- a servo shifts the transmission through GaitLib's own transmission logic (`gaitlib::hardware`
  servo IO, with the ratio confirmed from the encoders).

Test mode sweeps ratio × input speed × load torque and writes efficiency at each point to a CSV.
Its README covers wiring, load cell calibration, and running it in simulation against a bench
with a known efficiency.
