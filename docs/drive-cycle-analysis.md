# Drive-cycle analysis {#drive_cycle_analysis}

`sim::RunDriveCycle()` sprints one simulated module from rest over a distance (40 ft by default,
the cycle-time test in the project's technical specifications). It reports time, whole-robot drive
energy, peak current, and top speed. Run the same cycle on different transmissions and policies to
compare them with the SDS MK5n baseline (`sim::Mk5nR3Config()` with `FixedTransmission{1.0}`).

The robot is modeled by the inertia it puts on each wheel: use `sim::RobotInertiaPerWheel()` for
`ModuleIOSimConstants::wheelInertia`, and set `driveCurrentLimit` to the stator limit the robot will
run.

## The drive-cycle tool

`tools/drive-cycle` runs a standard comparison: the MK5n baseline, a sweep of fixed Gait ratios,
the CVT under each policy (the model-based ones under both the speed and efficiency objectives),
and a two-speed shifter.

```bash
./gradlew installDriveCycleLinuxx86-64ReleaseExecutable
build/install/driveCycle/linuxx86-64/release/DriveCycle out/ 40
```

It also runs the CVT with the LQI drive loop. The
`policy ms` column is the measured compute time per loop (a release build gives meaningful
numbers). It prints a table, and with an output directory it writes one CSV per run (time, distance, speed,
ratio, current, energy) for the report's plots. Edit the parameters at the top of
`tools/drive-cycle/main.cpp` (robot mass, current limit, Gait geometry, gear ratios) to match CAD.

## Match cycle

A sprint shows the launch and the top speed, but a match is mostly driving: braking, reversing, and
running below full speed, which is where shift policies differ most. `sim::RunDriveProfile()` drives
a module through a list of `sim::DriveProfileSegment`s (a wheel speed held for a time), and
`sim::MatchCycleProfile()` builds a repeatable one scaled to a top speed. Each 6 s cycle sprints out
at full speed, cruises at 60%, stops, sprints back, creeps at 15% (lining up to score), and stops
again.

It reports:

- **energy** and **peak current**, as for the sprint
- **RMS speed error**, which is how far the wheel speed was from the command. The commands are
  steps, so much of this error is acceleration no drivetrain can deliver. Compare configurations
  with it rather than reading it as an absolute number.
- **ratio travel**, the total change in ratio over the profile. It's 0 for a fixed ratio, and
  higher means the transmission moved more, which means more wear and more chances to slip.

After the sprint table, the drive-cycle tool runs every configuration through three match cycles at
the Gait module's top speed. With an output directory it writes `<run>-match.csv` next to each
sprint CSV, with a `commanded_fps` column to plot against `speed_fps`.

Read energy together with RMS error. A ratio that never reaches the commanded speed uses little
energy because it isn't doing what was asked.

## Caveats

- When a CVT's ratio changes, the wheel speed carries through and the motor speed follows, because
  the wheel carries the robot's inertia. A shift doesn't add speed by itself.
- The model is the motor, the reflected inertia, and the current limit. It leaves out wheel slip,
  rolling resistance, transmission losses, and battery sag. Use it to compare configurations, and
  measure absolute numbers on the test rig.
- The MK5n R3 ratio (5.27:1) comes from community ratio tables. Check it against SDS's
  documentation before quoting results.
- A full-field cycle also includes braking and turning. The sprint captures the acceleration and
  top-speed tradeoff that the ratio controls.
- The match cycle drives in a straight line only. One simulated module carries a quarter of the
  robot's mass along its own direction, so it can't represent a turn or a change of heading.
