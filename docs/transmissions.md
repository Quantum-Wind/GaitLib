# Transmissions {#transmissions}

A `gaitlib::Transmission` owns a shifting mechanism. Every loop the module calls, in order:

1. `Periodic(context)`: read the mechanism's sensors and advance any shift. The context carries
   the module's motor and wheel velocities, drive current, and the encoder ratio estimate.
2. `RequestRatio(ratio)`: what the `ShiftPolicy` wants. The mechanism decides how, and whether,
   to get there.
3. `GetDriveCommand()`: what the drive motor should do meanwhile (`DriveMode`):
   - `kTrack`: hold the commanded wheel speed through the given ratio;
   - `kRevMatch`: spin the motor to match the *measured* wheel speed through the next ratio;
   - `kNeutral`: coast (`ModuleIO::SetDriveNeutral()`), cutting torque without braking.

All ratios are reductions (motor-side rotations per wheel-side rotation), so bigger means more
torque. The total reduction is `GaitModuleConfig::fixedReduction × ratio`.

## CVTTransmission (continuous ratios)

Any ratio in a continuous range.

- `RequestRatio()` clamps to `[minRatio, maxRatio]` and forwards to `CVTIO::SetRatio()`.
- The drive setpoint always goes through the *measured* ratio, so the wheel tracks the command
  while the actuator is still moving (actuator-lag compensation).
- `kEngaged` once the measured ratio has stayed within `shiftingTolerance` of the setpoint for
  `engageTime`. It goes back to `kShifting` when the measured ratio is more than `releaseTolerance`
  from the setpoint, or the setpoint moves by more than `shiftingTolerance`. A `releaseTolerance`
  wider than `shiftingTolerance` gives the state hysteresis, so a noisy measurement near the edge
  doesn't flip it every loop. The defaults (equal tolerances, no `engageTime`) switch on every
  loop's measurement.
- Losing the ratio sensor gives `kFault`. The actuator then holds and the encoder estimate
  (`EstimateRatio()`) takes over.
- The ratio loop belongs to the `CVTIO` by default. `SetActuatorController()` runs it on the roboRIO
  instead, through a `CVTActuatorController` that outputs actuator volts. This needs a `CVTIO` that
  implements `SetActuatorVoltage()`. The controller starts with the first `RequestRatio()`, keeps
  running while an interlock refuses new setpoints, and stops on `Stop()` or a lost ratio sensor.

## DiscreteTransmission (discrete ratios)

A fixed set of ratios (gears), with no ratio engaged partway through a shift. A requested ratio
maps to the nearest gear, with `hysteresis` so a ratio near the midpoint doesn't hunt between gears. A shift then runs:

| Phase | Drive motor | Ends when |
|---|---|---|
| torque cut | coasts, so the transmission is unloaded | `torqueCutTime` has passed; the actuator is told the new gear |
| engaging | rev-matched to the wheel through the new gear | `DiscreteIO` reports the new gear engaged |
| engaged | tracks the commanded speed | — |

If the new gear doesn't engage within `engagementTimeout`, the shift is abandoned: the fault count
goes up, the previous gear is re-engaged, and shifting locks out for `faultLockoutTime`
(`kFault`). If the mechanism pops out of gear while engaged, it is driven back in (`kNeutral`
while that happens). Shifts are at least `minTimeBetweenShifts` apart.

## Shift feedback (both mechanisms)

A transmission has to know which ratio is really engaged. `ShiftFeedback` in either config picks the source:

- `kSensor` (default): the IO reports it, as `CVTIOInputs::ratio` or `DiscreteIOInputs::engagedGear`.
  Use it when the actuator has a sensor that sees the ratio or gear.
- `kEncoderEstimate`: the ratio implied by the drive motor and wheel-side encoders
  (`TransmissionContext::estimatedRatio`). Use it for an actuator with no sensor of its own, such
  as an open-loop servo. The estimate only exists while the wheel turns
  (`GaitModuleConfig::minRatioEstimationSpeed`).

A CVT on the estimate tracks it while the wheel turns and holds the last value while it doesn't.

The estimate divides two encoder speeds, so it is noisy. `ratioFilterTimeConstant` in either
config runs it through a first-order low-pass filter (`RatioEstimateFilter`) before the
transmission uses it; zero (the default) uses it raw. The filter starts over whenever the estimate
drops out, and a discrete shifter also restarts it at every shift, so the old gear's ratio never
carries into the new one. Keep it well under `verifyTime`. On a CVT the filtered ratio also sets
the drive command, so a long time constant makes the drive lag the ratio.

A discrete shifter can't confirm engagement from the encoders while it is rev-matched: the motor
turns at the new gear's ratio whether or not the gear is in. So with `kEncoderEstimate` the shift
gets one more phase:

| Phase | Drive motor | Ends when |
|---|---|---|
| torque cut | coasts | `torqueCutTime` has passed |
| engaging | rev-matched through the new gear | `actuatorTravelTime` has passed |
| verifying | tracks the commanded speed through the new gear | after `verifyTime`: engaged if the estimate is within `engagementTolerance` of the new ratio, otherwise a failed shift |

A gear that isn't in lets the motor run away from the wheel under drive, which fails the check.
When the wheel is too slow to estimate, the gear is assumed engaged and checked once the module
moves: while engaged, an estimate that disagrees with the gear for `verifyTime` counts as having
popped out, and the gear is driven back in. On its first loop, the shifter also commands its
initial gear, since nothing reports where the actuator is.

## Interlocks (both mechanisms)

`ShiftInterlocks` refuses a shift while the drive current exceeds `maxShiftCurrent`. It also
refuses any downshift that would push the drive motor past `maxMotorSpeed`; a CVT is capped at the
highest safe ratio instead. `maxMotorSpeed` is a required argument of the transmission's config,
because it depends on your motor. `maxShiftCurrent` is off by default.

## FixedTransmission

A ratio that never changes, used for the MK5n baseline and for comparing against a fixed Gait
ratio. It has no IO. In simulation, set `sim::SimGearbox::engagedRatio` to its ratio.

## Writing a new mechanism

Implement `Transmission` directly when neither built-in mechanism fits, for example an IVT with a
reverse range. Keep the contract: report the ratio the drive is *actually* running through from
`GetEffectiveRatio()`, and use `GetDriveCommand()` to protect the mechanism during a shift.
