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
- `kShifting` while the measured ratio is more than `shiftingTolerance` from the setpoint.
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
