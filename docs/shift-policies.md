# Shift policies {#shift_policies}

Picking a ratio is split into two parts:

- **The objective**: what the ratio is for. A `gaitlib::ShiftObjective` weighs wheel-speed
  tracking against electrical energy. In a `GaitDrive`, the `GaitMode` picks it:
  `GaitDriveConfig::speedObjective` in `kSpeed`, `efficiencyObjective` in `kEfficiency`.
- **The method**: how the ratio is computed. A `gaitlib::ShiftPolicy` turns a `ShiftContext`
  (commanded and measured wheel speed, current ratio, battery voltage, loop period, and the
  objective) into the ratio the robot wants.

Changing modes changes the objective, not the policy, so one policy serves every mode. The policy
doesn't know the mechanism either: the transmission clamps the ratio, and a discrete shifter picks
the nearest gear. The same policy runs a CVT or a two-speed.

In a `GaitDrive`, the policy picks one ratio for all four modules from the fastest module's speed,
so the modules shift together. `kManual` skips the policy and uses `SetManualRatio()`. A lone
`GaitModule` uses its own policy, with the objective from `SetShiftObjective()`. Without one it holds
its current ratio.

## Objectives

Each loop costs `speedWeight` × (speed error in ft/s)² + `energyWeight` × (electrical energy in ft·lbf).

| Preset | Weights (speed, energy) | Effect in the drive-cycle sprint |
|---|---|---|
| `ShiftObjective::Speed()` | 1, 0 | the fastest launch the method can find |
| `ShiftObjective::Efficiency()` | 1, 4.38 | about 0.05–0.2 s slower over 40 ft, 10–20% less energy |

Set your own weights in `GaitDriveConfig`. Raising `energyWeight` trades more speed for energy.

## Methods

Model-based methods minimize the objective. Rule-based ones always aim for speed and ignore it,
so in a `GaitDrive` they make `kEfficiency` behave like `kSpeed`.

| Policy | Uses the objective | How it picks |
|---|---|---|
| `RatioSearchPolicy` | yes | scores each candidate ratio held over a short horizon, using the motor, battery, and current-limit model (`DriveModel`), and takes the cheapest |
| `MPCPolicy` | yes | optimizes a ratio *plan* over the horizon with Sleipnir, also modeling the actuator lag and ratio rate limit, and takes its first step |
| `PowerBandPolicy` | no (speed) | the closed-form ratio that holds the drive motor at `targetMotorSpeed` |
| `SpeedThresholdPolicy` | no (speed) | from a list by wheel speed, with hysteresis at each shift point (classic discrete shift points) |
| `NeuralNetworkPolicy` | no (speed) | power band plus a correction from a 2-3-1 network trained online on the measured motor-speed error; robust to model errors (wrong reduction, tire wear, a ratio that differs from the one reported) |
| `ManualPolicy` | no | whatever you set (for a lone module; `GaitDrive` has `kManual`) |

`RatioSearchPolicy` is the default choice for a `GaitDrive`. It works on either mechanism (use the
gear list as `candidateRatios` for a discrete shifter), handles both modes, and is cheap.
`MPCPolicy` adds planning around a lagging CVT actuator.

Both model-based methods sum the objective over their horizon (10 loops by default), so the same
weights trade speed for energy about the same way in each.

## Compute cost

The policies run every loop, so their cost matters on a roboRIO. On a desktop (release build, from
the drive-cycle tool), the rule-based policies and the neural network take a few microseconds per
call, and `RatioSearchPolicy` about 10 µs with 16 candidates. `MPCPolicy` averages about 2 ms
with a 10-step horizon and peaks around 4 ms. A roboRIO is several times slower than a desktop and
hasn't been measured. Before relying on MPC there, check `GetLastSolveTime()` and
`GetLastSolveSucceeded()` on the robot. Shorten `horizon` or run the drivetrain on a Linux
coprocessor if solves don't fit the loop. A solve that times out holds the current ratio.

## Tuning

- **DriveModel** (both model-based methods): pass `module` from CAD, the drive `motor`,
  `massPerModule` as the robot's mass over four, and `currentLimit` as the stator limit the robot
  runs. None of these has a default, because they describe your hardware.
- **RatioSearchPolicy:** use `RatioSweep()` over a CVT's range for `candidateRatios`. Increase
  `voltageHeadroom` if the robot feels sluggish when it needs to accelerate from a cruise. The
  model counts copper losses only, so in efficiency mode expect it to favor high ratios at low
  load.
- **MPCPolicy:** set `actuatorTimeConstant` and `maxRatioRate` from the real actuator (measure
  the step response); modeling the lag is most of what makes it fast. `horizon` × the loop period
  is how far it looks ahead (0.2 s by default). `ratioRateWeight` smooths the plan.
- **PowerBandPolicy:** start `targetMotorSpeed` near the motor's peak-power speed (about half its
  free speed), then raise it for snappier response or lower it for efficiency.
- **SpeedThresholdPolicy:** put each shift speed where the next gear can deliver the same wheel
  force (where the two gears' wheel-force curves cross). Widen the hysteresis if it shifts back
  and forth under driver noise.
- **NeuralNetworkPolicy:** the feedforward is a `PowerBandPolicy`, so tune `targetMotorSpeed`
  first. `learningRate` sets how fast it adapts (too high and it oscillates with the CVT's lag), and
  `maxCorrection` caps how far it can move the ratio from the feedforward. It only trains near steady
  state (`maxTrainingSpeedError`), so hard acceleration doesn't teach it a wrong correction. It
  follows the ANNOC idea of Ariyono et al. (2007) of an online-trained 2-3-1 network holding the
  motor at a target speed. The exact inputs and training signal here are GaitLib's own (see the
  class documentation).

Use @ref drive_cycle_analysis to compare candidate settings before putting them on the robot. For
the drive motor's own velocity loop, see @ref drive_control.
