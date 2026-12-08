# GaitLib

C++ vendordep for running Quantum Wind's FRC-legal Gait module: a swerve module whose drive ratio
changes mid-match. It drives either of the shifting concepts in development, a continuously
variable transmission or a discrete transmission, through one common `Transmission` interface. The
drive code doesn't change when the mechanism does.

It targets WPILib 2026 on every platform WPILib ships (roboRIO, Linux x86-64/ARM32/ARM64, Windows
x86-64/ARM64, macOS universal) and uses the standard WPILib swerve types
(`frc::SwerveModuleState`, `frc::SwerveModulePosition`), so modules drop straight into
`frc::SwerveDriveKinematics` and the pose estimators.

**Guides:** [getting started](docs/getting-started.md) · [transmissions](docs/transmissions.md) ·
[shift policies](docs/shift-policies.md) · [connecting hardware](docs/writing-io.md) ·
[drive control (LQI)](docs/drive-control.md) · [drive-cycle analysis](docs/drive-cycle-analysis.md).
The API reference is published at
https://quantum-wind.github.io/GaitLib/docs (or run `doxygen` locally; output in `build/docs/html`).

## Layout

```
src/main/native/include/gaitlib/   public headers (what robot code includes), one package per directory
  drive/          GaitDrive (four modules, pose estimation, coordinated shifting, GaitMode),
                  GaitModule, GaitModuleConfig, Kinematics, EnergyMeter, DriveOutput (volts or
                  torque current), and the ModuleIO / GyroIO hardware interfaces
  transmission/   Transmission (the common interface every transmission implements),
                  CVTTransmission + CVTIO, DiscreteTransmission + DiscreteIO, FixedTransmission,
                  ShiftInterlocks, ShiftFeedback (actuator sensor or encoder estimate)
  hardware/       WPILib-only implementations of the shifting IO: CVTIOServo and DiscreteIOServo
                  (PWM servo with an optional analog or duty-cycle position sensor), ServoActuator
  control/shifting/   what outputs a ratio: ShiftObjective (what the ratio is for: speed vs
                  energy, picked by GaitMode), ShiftPolicy (how the ratio is computed) and its
                  implementations: RatioSearchPolicy and MPCPolicy (model-based, plan with
                  DriveModel and follow the objective), PowerBandPolicy, SpeedThresholdPolicy,
                  NeuralNetworkPolicy (after ANNOC), ManualPolicy
  control/actuation/  what outputs volts or amps, as optional roboRIO-side loops:
                  DriveVelocityController + LQIDriveVelocityController (gain-scheduled on the
                  engaged ratio), CVTActuatorController (CVT actuator)
  sim/            physics simulation (ModuleIOSim, CVTIOSim, DiscreteIOSim, SimGearbox),
                  DriveCycleSim (sprint time/energy against the MK5n baseline), and
                  DriveProfileSim (match-like driving: energy, tracking, ratio travel)
src/main/native/cpp/                the implementation, in the same packages
src/phoenix6/native/                gaitlib-phoenix6 (gaitlib/phoenix6/): ModuleIOTalonFX, GyroIOPigeon2
src/test/native/cpp/                GoogleTest unit tests, mirroring src/main/native/cpp
src/test/phoenix6/cpp/              GoogleTest unit tests against simulated CTRE devices
tools/drive-cycle/                  desktop analysis tool for the engineering report (not shipped)
tools/policy-detail/                desktop tool that logs each shift policy's internals for AdvantageScope (not shipped)
examples/gait-drive/                example robot program: either mechanism, sim or hardware, bench test
examples/transmission-bench/        efficiency test bench: two Falcons, a load cell, either mechanism
docs/                               guides (also rendered into the API reference)
consumer/                           vendordep descriptor templates
```

Packages are directories only: everything is in namespace `gaitlib` (simulation in `gaitlib::sim`,
servo IO in `gaitlib::hardware`, CTRE implementations in `gaitlib::phoenix6`), as WPILib does with `frc/kinematics/` and friends.

Core GaitLib has no motor-controller vendor dependencies. Hardware is accessed through
`gaitlib::ModuleIO`, `gaitlib::CVTIO`/`gaitlib::DiscreteIO`, and `gaitlib::GyroIO`, which the robot
project implements with whatever controllers the module uses. GaitLib provides the logic and assumes no
particular hardware: anything model-based takes the motor, mass, and limits as required constructor
arguments. The drive motor can be commanded in
volts or, where the hardware supports it, in torque current (FOC). For CTRE hardware, the optional
`gaitlib-phoenix6` library implements `ModuleIO` (TalonFX + CANcoders, voltage or torque current)
and `GyroIO` (Pigeon 2). For a servo-actuated mechanism, `gaitlib::hardware` implements `CVTIO` and
`DiscreteIO` on any PWM servo with WPILib alone.

Wheel distance has to come from a sensor on the transmission output: with a variable ratio, motor
rotations don't map to wheel distance. `ModuleIOInputs::wheelPosition` is wheel-side for this
reason.

## Building

Requires JDK 17 (the one bundled with the WPILib installer works; Gradle 8.14 does not run on newer
JDKs) and a host C++ compiler for desktop builds.

```bash
./gradlew build                     # all installed cross toolchains + desktop, runs unit tests
./gradlew build -Ponlylinuxathena   # roboRIO only
./gradlew installRoboRioToolchain installArm32Toolchain installArm64Toolchain   # one-time
```

Cross targets whose toolchain isn't installed are skipped. Windows and macOS binaries can only be
built on those OSes, which CI handles. Warnings are errors.

## Tests

Each test tree mirrors its source tree one-to-one: `src/main/native/cpp/sim/ModuleIOSim.cpp` is
tested by `src/test/native/cpp/sim/ModuleIOSimTest.cpp`, and
`src/phoenix6/native/cpp/ModuleIOTalonFX.cpp` by `src/test/phoenix6/cpp/ModuleIOTalonFXTest.cpp`.
`./gradlew check` (and so `build`) fails on a missing or orphaned test file. `main.cpp` is the
only extra test file in each tree, plus header-only helpers.

CI requires 100% line, function, and branch coverage of `src/main/native` and `src/phoenix6/native`.
To run the same gate locally (Linux, needs [gcovr](https://gcovr.com)):

```bash
./gradlew coverage                  # report: build/reports/coverage/index.html
```

CI also builds the API reference with Doxygen (failing on any undocumented public symbol) and
builds the example robot project against the commit.

## Drive-cycle analysis

```bash
./gradlew installDriveCycleLinuxx86-64ReleaseExecutable
build/install/driveCycle/linuxx86-64/release/DriveCycle out/ 40   # tables + CSVs per run
```

This compares the MK5n R3 baseline, fixed Gait ratios, the CVT under each policy, and a two-speed
shifter over a 40 ft sprint, then over a match-like drive profile (sprint, stop, reverse, creep)
for energy, speed tracking, and ratio travel. See [drive-cycle analysis](docs/drive-cycle-analysis.md) for what
the model covers and what it leaves out.

## How the vendordep is distributed

GaitLib is a normal WPILib vendordep whose Maven artifacts live in a public, static Maven repo:
the `maven` branch of this repo, served by GitHub Pages at `https://quantum-wind.github.io/GaitLib`.
Anyone can download from it without credentials.

- **Pull requests** build and test every platform, check coverage and docs, and build the example.
  Nothing is published.
- **Every push to `main`** publishes `com.quantumwind:gaitlib-cpp` and
  `com.quantumwind:gaitlib-phoenix6-cpp` at `<gaitlibVersionBase>.<CI run number>` (e.g. `0.2.57`)
  to the `maven` branch, updates the API docs there, and creates a GitHub release `v0.2.57` with the
  matching `GaitLib.json` and `GaitLibPhoenix6.json`. Bump `gaitlibVersionBase` in
  `gradle.properties` for breaking changes.
- **Local builds** are versioned `<gaitlibVersionBase>-local` and never published by CI.

`gaitlib-phoenix6-cpp` is built for the platforms Phoenix 6 supports (roboRIO, Linux x86-64/ARM64,
Windows x86-64, macOS), as a static library against Phoenix's headers. The robot program links
Phoenix itself from CTRE's vendordep, which `GaitLibPhoenix6.json` requires.

## Using GaitLib in a robot project

1. Download `GaitLib.json` from the latest GitHub release into the robot project's `vendordeps/`.
   For CTRE hardware, also download `GaitLibPhoenix6.json` and install Phoenix 6. To upgrade later,
   grab a newer release's JSONs (or edit the `version` fields).
2. Optional: GradleRIO checks WPI's vendor mirror first, which doesn't carry GaitLib. If dependency
   resolution is slow, turn that off in the robot project's `build.gradle`:

   ```groovy
   wpi.maven.useFrcMavenVendorCache = false
   ```

3. Build the drivetrain. [Getting started](docs/getting-started.md) has a complete example, and
   `examples/gait-drive` is a full robot program.

### Trying unreleased changes

Run `./gradlew publishToMavenLocal` here, set the `version` fields in the robot project's GaitLib
JSONs to `<gaitlibVersionBase>-local` (e.g. `0.2-local`), and add `repositories { mavenLocal() }`
to the robot project's `build.gradle`. Undo both before committing robot code.

`./gradlew prepareExample` does exactly that for `examples/gait-drive`, so it builds against your
checkout:

```bash
./gradlew prepareExample
cd examples/gait-drive && ./gradlew simulateNative
```

To bump the WPILib version, change `wpilibVersion` in `gradle.properties`, the plugin versions in
`build.gradle` and `examples/gait-drive/build.gradle`, and `frcYear` in both `consumer/*.json`.
Keep it in step with the robot project's GradleRIO. To bump Phoenix 6, change `phoenix6Version` in
`gradle.properties` and refresh `examples/gait-drive/vendordeps/Phoenix6-frc2026-latest.json`.

Command (where)
What it does
./gradlew check (in examples/gait-drive)
Runs both tests on all 12 drivetrains under simulated time
./gradlew build (repo root)
Builds the library for every platform and runs its unit tests
./gradlew installDriveCycleLinuxx86-64ReleaseExecutable (repo root)
Builds the drive-cycle analysis tool
build/install/driveCycle/linuxx86-64/release/DriveCycle out/ 40 (repo root)
Runs the sprint and match-cycle comparisons; writes CSVs to out/