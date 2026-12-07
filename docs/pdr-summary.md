# PDR summary {#pdr_summary}

What each part of GaitLib does and why it is built the way it is, for the preliminary design
review. The other guides cover how to use each part: @ref getting_started, @ref transmissions,
@ref shift_policies, @ref writing_io, @ref drive_control, @ref drive_cycle_analysis.

## 1. Overview and requirements

GaitLib is a C++ WPILib vendordep that runs the Gait module: an FRC-legal swerve module whose drive ratio changes mid-match. Two shifting concepts are being developed side by side, a continuously variable transmission (CVT) and a discrete (two-speed) transmission. GaitLib drives both through one `Transmission` interface, so robot code does not change when the mechanism choice is made.

The repository also contains an example robot program, a transmission efficiency test bench with its load-cell firmware, and a desktop drive-cycle analysis tool for the engineering report.

| Requirement | How GaitLib meets it |
| --- | --- |
| Mechanism still undecided | One `Transmission` interface; CVT, discrete and fixed implementations swap with one line |
| Any hardware | Core has no vendor dependencies. Hardware sits behind `ModuleIO`, `CVTIO`/`DiscreteIO` and `GyroIO`. Motor, mass, limits and ratios are required constructor arguments, never defaults |
| Fits existing robot code | Uses `frc::SwerveModuleState`/`SwerveModulePosition`, so modules drop into `frc::SwerveDriveKinematics` and the pose estimators |
| Every WPILib 2026 platform | roboRIO, Linux x86-64/ARM32/ARM64, Windows x86-64/ARM64, macOS universal, all built in CI |
| Driver choice of speed or efficiency | `GaitMode` (`kAuto`, `kSpeed`, `kEfficiency`, `kManual`) changes the objective the shift policy optimises |
| Evidence for the design review | Simulation, drive-cycle comparison against the SDS MK5n, and a physical efficiency bench |

All units are imperial (ft, ft/s, lb, lb*ft^2, ft-lbf, RPM), with volts, amps and seconds as the only exceptions. All math uses WPILib unit types rather than primitive types.

## 2. Architecture

GaitLib is layered so that each layer depends only on interfaces below it, and hardware is reached only through small IO interfaces.

```
GaitDrive                four modules, pose estimate, GaitMode
  ShiftPolicy            picks one shared ratio
  GyroIO*                heading for odometry
  GaitModule x 4         steer, drive, mechanism
    DriveVelocityController   LQI drive loop, optional
    ModuleIO*            motors and encoders
    Transmission         CVT, discrete or fixed
      CVTIO* / DiscreteIO*    the shifting actuator

* IO interface, implemented by gaitlib-phoenix6 (TalonFX, CANcoder, Pigeon 2),
  gaitlib::hardware (PWM servo, optional sensor) or gaitlib::sim (physics models)
```

The same `GaitModule` and `GaitDrive` code runs against real hardware, against the physics simulation, and inside unit tests, because each is only a different implementation of the IO interfaces.

**Design rules applied throughout.**

- **Hardware-agnostic logic:** no motor, mass, limit or ratio is a default. Each is a required constructor argument, so the library never silently assumes the team's hardware.
- **Single-responsibility packages:** `control/shifting` outputs a ratio; `control/actuation` outputs volts or amps; `transmission` owns a mechanism; `drive` coordinates modules.
- **Mechanism-neutral wording:** transmissions are described only as continuous or discrete ratios, so the code and docs stay valid whichever mechanism is chosen.
- **WPILib conventions:** namespace `gaitlib` with directories as packages (as in `frc/kinematics/`), one file per class, capitalised acronyms (`CVTIO`, `MPCPolicy`).

**Alternatives considered.** Putting CTRE calls directly in the module would have been less code, but it would tie every team to one vendor and make the logic untestable without hardware. A separate class per mechanism at the drive level would have doubled the drive code and forced a rewrite when the mechanism is chosen.

## 3. Drive (gaitlib/drive/)

The drive package turns chassis speeds into four module commands and one shared ratio. It keeps the variable ratio out of odometry.

| Class | What it does | Why it is built this way |
| --- | --- | --- |
| `GaitDrive` | Four modules, pose estimation, coordinated shifting, `GaitMode` | The policy picks **one** ratio for all four modules from the fastest module's speed. Modules that shift together never fight each other through the chassis |
| `GaitModule` | Steer, drive and transmission for one module | It uses only the `Transmission` interface, so the mechanism is a constructor argument. It speaks `frc::SwerveModuleState`, so it works with stock WPILib kinematics |
| `GaitModuleConfig` | Geometry and fixed reduction | The total reduction is `fixedReduction * ratio`. A transmission reports only its variable part |
| `Kinematics` | Motor speed to and from wheel speed at a given ratio | One place for the conversion that every policy, sim and transmission needs |
| `EnergyMeter` | Integrates abs(V * I) per motor | It counts regenerative braking as spent, so energy figures are a conservative upper bound |
| `DriveOutput` | Volts or torque current (FOC) | Torque current holds the current limit through a launch instead of tapering with back-EMF. Volts work on any motor controller |
| `ModuleIO`, `GyroIO` | Hardware interfaces | They keep the logic vendor-free and let simulation and unit tests use the same code path as the robot |

**Wheel-side odometry.** `ModuleIOInputs::wheelPosition` must come from a sensor after the transmission. With a variable ratio, motor rotations no longer map to wheel distance, and a ratio error would otherwise corrupt the pose estimate.

**Modes.** `kAuto` runs in speed mode and switches to efficiency mode when the battery falls below `autoEfficiencyVoltage`. A driver button that toggles speed and efficiency is the intended mid-match control.

**Telemetry.** `GaitDrive`, `GaitModule` and every `Transmission` are `wpi::Sendable`, so `DataLogManager` logs ratios, shift states, current and energy without extra code.

## 4. Transmission (gaitlib/transmission/)

Every mechanism implements `Transmission`, which is the decision that lets the CVT and the two-speed be developed in parallel. Each loop the module calls `Periodic(context)`, then `RequestRatio(ratio)`, then `GetDriveCommand()`. The mechanism, not the policy, decides how and whether it reaches the requested ratio. It also decides what the drive motor does meanwhile: track the command (`kTrack`), rev-match the measured wheel speed (`kRevMatch`), or coast (`kNeutral`).

Ratios are always reductions (motor rotations per wheel rotation), so a bigger ratio means more torque.

| Class | Behaviour | Design reason |
| --- | --- | --- |
| `CVTTransmission` | Clamps to `[minRatio, maxRatio]`. The drive setpoint always goes through the **measured** ratio | The wheel tracks the command while the actuator is still moving (actuator-lag compensation). `engageTime` plus a wider `releaseTolerance` give hysteresis, so noise near the edge does not flip the state every loop |
| `DiscreteTransmission` | Nearest gear with hysteresis, then torque cut, then rev-match, then engaged | Coasting unloads the mechanism before it moves, and rev-matching makes engagement gentle. A gear that fails to engage within `engagementTimeout` is abandoned: the previous gear is re-engaged and shifting locks out for `faultLockoutTime` |
| `FixedTransmission` | One ratio, no IO | The MK5n baseline, and a fixed Gait ratio to compare against |
| `ShiftInterlocks` | Refuses shifts above `maxShiftCurrent`, and any downshift that would over-speed the motor | It protects the mechanism and the motor independently of the policy. `maxMotorSpeed` is a required argument because it depends on the motor |
| `ShiftFeedback` | `kSensor` or `kEncoderEstimate` | An open-loop servo cannot report its position, so the ratio can instead be confirmed from the drive-motor and wheel encoders |
| `RatioEstimateFilter` | First-order low-pass on the encoder estimate | The estimate divides two encoder speeds and is noisy. The filter restarts whenever the estimate drops out and at every discrete shift, so the old gear's ratio never carries into the new one |

## 5. Shift policies (gaitlib/control/shifting/)

Choosing a ratio is split into the **objective** (what the ratio is for) and the **method** (how it is computed). Changing `GaitMode` changes only the objective, so one policy serves every mode. Policies also do not know the mechanism: the transmission clamps a CVT and a discrete shifter picks the nearest gear, so the same policy runs either design.

### 5.1 The problem a policy solves

A ratio is a trade between wheel force and top speed. A bigger ratio (more reduction) gives more wheel force per amp, which is what a launch needs while the current limit is the constraint. A smaller ratio lets the motor reach a higher wheel speed before back-EMF uses up the battery voltage, which is what the top end needs. No fixed ratio is right for a whole sprint, and the drive-cycle tool shows it. In the 40 ft sprint (115 lb robot, 80 A stator limit), the fastest fixed Gait ratio (0.75) takes 2.20 s. In speed mode the CVT takes 2.04-2.08 s under every policy, because it launches at the torque end and finishes at the speed end. The policy decides where on that path the ratio should be at each moment.

### 5.2 What every policy sees and returns

Each loop, `GaitDrive` builds one `ShiftContext` and asks the policy for one ratio:

- **Commanded wheel speed** of the fastest module, so the module that needs the most speed sets the ratio and all four shift together.
- **Measured wheel speed** and **drive-motor velocity**, for policies that close a loop on what actually happened.
- **Current ratio**, **battery voltage** and **loop period**.
- **The objective** for the current `GaitMode`.

A policy returns a ratio in the GaitLib convention and nothing else. It may be outside the mechanism's range, or infinite (the torque end, when stopped). The transmission clamps it for a CVT or picks the nearest gear for a discrete shifter, and the shift interlocks can still refuse it. So a policy never needs to know which mechanism it is driving, and a policy bug cannot over-speed the motor or shift under load.

### 5.3 The objective

Each loop costs `speedWeight * (speed error in ft/s)^2 + energyWeight * (electrical energy in ft-lbf)`, summed over the policy's horizon.

- **Squared speed error** makes a large shortfall cost much more than a small one, so the policy chases big errors hard and does not fuss over small ones.
- **Linear energy** keeps the energy term in plain units, so the weight reads as "how many (ft/s)^2 of tracking error one ft-lbf is worth". Energy is V * I, so regeneration counts as negative energy here. (The `EnergyMeter` that reports energy counts it as spent, which keeps reported figures conservative.)
- **Summed over the same horizon** (10 loops, 0.2 s, by default) in both model-based policies, so a given weight means about the same thing in each.

`ShiftObjective::Speed()` is (1, 0): track the command whatever it costs. `ShiftObjective::Efficiency()` is (1, 4.38): give up some acceleration for less energy. In the sprint, efficiency mode costs ratio search 0.06 s for 9% less energy, and MPC 0.20 s for 22% less energy.

Only the model-based policies use the objective. The rule-based ones always aim for speed, so in `kEfficiency` they behave like `kSpeed`. That is the main reason a model-based policy is the default.

### 5.4 RatioSearchPolicy (the default)

**How it works.** For each candidate ratio (16 evenly spaced across the CVT range, or the gear list for a discrete shifter), it predicts the next 10 loops with the ratio held fixed. Each predicted loop:

1. Finds the current that would reach the commanded speed in one loop, plus rolling resistance, and clamps it to the current limit.
2. Finds the voltage that current needs (I * R plus back-EMF at that ratio) and clamps it to the battery voltage minus `voltageHeadroom` (20%).
3. Recomputes the current that voltage can actually push, and from it the wheel force, acceleration and next speed.

It adds up the objective over the 10 loops and returns the cheapest candidate, breaking ties by lower energy. That is 160 one-line predictions per loop.

**Why.** The predictions include the constraints that decide which ratio is best: the current limit at launch (where a bigger ratio wins), back-EMF and battery voltage at speed (where a smaller ratio wins), and the real battery voltage, so the choice shifts as the battery sags. It honours both objectives. It has no solver and no failure mode: it always returns a candidate in a fixed, short time. It works unchanged on a discrete shifter by searching the gear list. The approach follows Lee et al. (2018).

**Limits.** It assumes the ratio is held over the horizon, so it does not plan a ratio change or model actuator lag. The model counts copper losses only (I^2 * R), so in efficiency mode it leans toward big ratios at low load. Resolution is set by the candidate count.

**Evidence.** Sprint: 2.04 s in speed mode (tied fastest with MPC, 12.8% faster than the MK5n) and 2.10 s in efficiency mode at 1043 ft-lbf. Compute is about 0.011 ms per loop on a desktop. Unit tests check that it launches at the torque end, cruises at the cheapest ratio within the headroom, backs off on a low battery and trades speed for energy as the weight rises.

### 5.5 MPCPolicy

**How it works.** Every loop it solves a small nonlinear program with Sleipnir, WPILib's optimiser. Over 10 steps the decision variables are the commanded ratio, the motor voltage and the next wheel speed. The model is:

- **The actuator:** the ratio the drive actually runs through follows the command with a first-order lag (`actuatorTimeConstant`, 0.15 s by default), discretised exactly.
- **The motor:** the same DC motor and rolling-resistance model as ratio search.

The constraints are the ratio range, a command rate limit (`maxRatioRate`), +/- battery voltage and +/- the current limit. The cost is the objective plus `ratioRateWeight` * (ratio change)^2, which smooths the plan. Each solve is warm-started from the previous plan shifted one step. Only the first planned ratio is sent. If a solve fails or passes `solveTimeout` (15 ms), the current ratio is held.

**Why.** A CVT cannot jump to a new ratio, and a policy that ignores that is always behind. MPC knows the lag, so it leads the actuator: it commands past the ratio it wants so the real ratio arrives in time (the lag-compensation problem of Kim & Kim, 2000). It chooses voltage and ratio together, so the speed-versus-energy trade is explicit rather than a side effect. That gives the best efficiency result of any policy: in efficiency mode it sprints 4.3% faster than the MK5n while using 5% less energy, and over three match cycles it matches the MK5n's energy (+0.7%) with a lower RMS speed error (6.65 ft/s) than the MK5n (7.25 ft/s) or any other policy on the default drive loop.

**Limits.** Compute: on a desktop a solve averages 1.3-2.6 ms and peaked at 6.6 ms in this run. A roboRIO is several times slower and has not been measured. The model is nonlinear, so the solver finds a local optimum. Its advantage depends on measured actuator constants, which do not exist until the mechanism is built. On a discrete shifter it plans a continuous ratio and the transmission rounds it to a gear, so the lag model does not describe the real shift.

**Evidence.** Unit tests check that it heads for the torque end at the rate limit, backs off when the motor runs out of voltage, leads a lagging actuator, warm-starts, follows the objective, and holds the ratio on a timeout or an infeasible problem.

### 5.6 PowerBandPolicy

**How it works.** Closed form: ratio = `targetMotorSpeed` / (motor speed the commanded wheel speed needs at 1:1). Stopped returns infinity, which the transmission clamps to the torque end.

**Why.** It is the classic CVT strategy: hold the motor near its peak-power speed (about half its free speed for a DC motor) and let the ratio absorb the change in wheel speed. It needs only the module geometry, has no state and is easy to explain and check by hand. It is also the feedforward inside `NeuralNetworkPolicy`.

**Limits.** It knows nothing about the current limit, the battery or the objective. It sets the ratio from the commanded speed, not the measured one, and holding peak power is not the same as accelerating hardest once the current limit is the constraint.

**Evidence.** Sprint: 2.08 s (11.1% faster than the MK5n), about 0.04 s behind the model-based policies.

### 5.7 SpeedThresholdPolicy

**How it works.** A list of ratios from the torque end to the speed end, and the wheel speed at which to move between each pair. A hysteresis band (1 ft/s by default) is centred on each shift speed, and the policy can move several ratios in one loop if the speed jumps.

**Why.** It is what FRC two-speed gearboxes use today, so it is the baseline a discrete Gait has to beat. Drivers can predict it, and its tuning is physical: put each shift speed where the two gears' wheel-force curves cross. Hysteresis stops it shifting back and forth when the driver holds a speed near a shift point.

**Limits.** It ignores the objective, the current limit and the battery. It is only as good as its hand-tuned shift speeds. It is in the example robot's lanes but not yet in the drive-cycle tool's table (the tool's two-speed row uses power band), so there is no drive-cycle number for it yet.

### 5.8 NeuralNetworkPolicy

**How it works.** ratio = power-band ratio + `maxCorrection` * network output. The network is 2-3-1 with tanh units. Its inputs are the motor-speed error (target - measured, normalised so 954.9 RPM, which is 100 rad/s, is 1) and the change in that error since the last loop. Every loop it is trained by one backpropagation step on the error its previous output produced. A bigger ratio raises motor speed at a given wheel speed, so the gradient of e^2/2 with respect to the output is -e times a positive plant gain. With no error it learns nothing.

Training runs only near steady state: the wheel above 0.98 ft/s and within 0.82 ft/s of the command. During a launch the motor is off target because the robot is still catching up, not because the feedforward is wrong, and learning from that would carry a bad correction into cruise. Weights start from a fixed seed so runs are repeatable, and the correction is capped at +/-0.5.

**Why.** Every other policy trusts its model. If the fixed reduction in the config is wrong, the tires have worn, or the CVT's real ratio differs from the reported one, they keep making the same mistake. This policy measures that mistake and learns a correction for it, following the ANNOC approach of Ariyono et al. (2007).

**Limits.** It ignores the objective. It adapts over many loops, so it cannot help during a launch. Its learned weights are lost on reboot. A learning controller is harder to verify than a fixed one, which the correction cap, the training gate and the fixed seed are there to contain.

**Evidence.** In simulation the model is exact, so there is nothing to learn: the sprint matches power band (2.08 s). Its value shows under model error, which a unit test checks: with a wrong reduction in the config it learns a correction that moves the motor back toward its target. Other tests check the correction cap, that it learns nothing at zero error, and that it does not train while creeping or accelerating.

### 5.9 ManualPolicy

It returns whatever ratio was last set. It is for testing one module on the bench or on blocks. `GaitDrive` has its own `kManual` mode, so a full robot does not need it.

### 5.10 Comparison and choice

| Policy | Objective | Plans around lag | Sprint time (speed / efficiency) | Sprint energy (speed / efficiency) | Desktop compute | Main risk |
| --- | --- | --- | --- | --- | --- | --- |
| `RatioSearchPolicy` | Yes | No | 2.04 s / 2.10 s | 1151 / 1043 ft-lbf | ~0.011 ms | Copper-loss-only energy model |
| `MPCPolicy` | Yes | Yes | 2.04 s / 2.24 s | 1119 / 876 ft-lbf | 1.3-2.6 ms avg, 6.6 ms max | roboRIO compute unmeasured |
| `PowerBandPolicy` | No | No | 2.08 s | 1232 ft-lbf | < 0.001 ms | Ignores current limit and battery |
| `SpeedThresholdPolicy` | No | No | not yet in drive-cycle tool | n/a | < 0.001 ms | Hand-tuned shift speeds |
| `NeuralNetworkPolicy` | No | No | 2.08 s | 1211 ft-lbf | < 0.01 ms | Harder to verify; adapts slowly |
| MK5n baseline | n/a | n/a | 2.34 s | 925 ft-lbf | n/a | n/a |

Numbers are from one desktop run of `tools/drive-cycle` (40 ft sprint, 115 lb robot, 80 A stator limit, CVT unless noted). Use them to compare policies, not as absolute predictions.

**Why ratio search is the default.** It is as fast as MPC in speed mode, honours the efficiency objective, needs over 100 times less compute, never fails to return, and runs both mechanisms unchanged. MPC wins on efficiency and is the planned upgrade for the CVT, once two things are measured: its solve time on a roboRIO (check `GetLastSolveTime()`) and the real actuator's time constant. The rule-based policies stay as baselines and fallbacks, and `NeuralNetworkPolicy` is the option if the real module turns out not to match its model.

## 6. Actuation (gaitlib/control/actuation/)

This package holds optional roboRIO-side loops that output volts or amps. By default the motor controller's onboard velocity loop holds the drive setpoint.

### 6.1 Why the drive loop is a problem on Gait

On a normal swerve module the drive motor controller runs its own velocity loop at 1 kHz with fixed PID gains, and GaitLib uses that by default. Fixed gains work because a fixed-ratio module's plant never changes. On Gait it does.

The inertia the drive motor has to spin up is its own rotor plus the robot's share of inertia, reflected back through the total reduction:

`J = J_motor + J_wheel / (fixedReduction * ratio)^2`

The reflected term falls with the square of the ratio, so doubling the ratio cuts the robot's inertia as the motor sees it by a factor of four. Across a CVT's range that is a several-fold change. During a discrete shift it is more extreme: while the motor rev-matches, no gear is engaged and the motor spins only its own rotor, which is far lighter than the robot.

Gains tuned at one ratio are wrong at another. Tuned for a heavy plant, they overshoot and oscillate on a light one, which matters most during a rev-match, where the motor has to land on the new gear's speed quickly and cleanly. Tuned for a light plant, they are sluggish under the robot's full inertia and leave a large speed error under load. The CVT control work reviewed in the proposal solved this with classical PID and about 100 gain-scheduled points, all hand-tuned, which have to be retuned whenever the hardware changes.

### 6.2 LQR and LQI in brief

**LQR** (linear-quadratic regulator) starts from a model of the plant in state-space form, `x' = A x + B u`, and finds the feedback gain `K` for `u = -K x` that minimises a running cost of state error and control effort. The cost has two weights: `Q` (how much each state error matters) and `R` (how much effort costs). WPILib's `LinearQuadraticRegulator` computes `K` by solving the discrete algebraic Riccati equation (DARE) at the loop period, so the gains already account for running at 50 Hz.

**Bryson's rule** sets the weights from physical limits instead of guesswork: each weight is one over the square of the largest acceptable value. Tuning therefore comes down to three plain numbers: the velocity error you would accept, the accumulated error you would accept, and the most voltage (or current) available.

**LQI** (LQR with integral action) adds a second state: the integral of velocity error. A plain LQR with feedforward leaves a steady error whenever something the model does not include pushes back, such as carpet friction, battery sag or a wrong inertia. The integral state grows until that error is gone, the same job the I term does in PID, but its gain is chosen by the same optimisation as the rest.

**Why this fits Gait.** `K` is computed from the model, and the only part of the model that changes with the ratio is `J`. When the ratio moves, GaitLib recomputes `K` for the new `J`. That is gain scheduling without a table: the schedule comes from the physics, and a hardware change means editing a mass or a ratio, not retuning 100 points.

### 6.3 The model and the control law

`LQIDriveVelocityController` models one drive motor (from WPILib's `DCMotor`) turning `J`.

- **Voltage output (default):** `dw/dt = a * w + b * V`, with `a = -Kt / (R * Kv * J)` and `b = Kt / (R * J)`. The `a` term is back-EMF, which slows the motor down as it speeds up.
- **Torque-current output:** `dw/dt = (Kt / J) * I`. Current sets torque directly, so back-EMF drops out (`a = 0`).

The state is `[velocity error, integral of velocity error]`, and the control law is:

`u = feedforward - K * [error, integral]`

- **Feedforward:** in volts it is `setpoint / Kv`, the back-EMF voltage at the target speed, so feedback only corrects what the model misses. In amps it is zero, because holding a speed needs no current in the model, and the integrator finds whatever current the real load needs.
- **Output limit:** `u` is clamped to `maxVoltage` (12 V by default) or `maxCurrent`. The same number is the LQR's effort weight, so the gains are sized to the effort actually available.
- **Anti-windup:** the integral only accumulates while the output is inside its limit. Otherwise the integral would build during a saturated launch and overshoot once the robot reached speed.
- **Default tolerances:** 191 RPM (20 rad/s) of velocity error and 0.3183 motor revolutions (2 rad) of accumulated error.

**Scheduling.** Gains are recomputed when the engaged ratio moves more than `rescheduleTolerance` (0.01), and whenever the drive switches between engaged and neutral. A CVT therefore does one small 2 x 2 DARE solve every few loops while it shifts, and none while the ratio holds. A discrete shift does two: one into the rotor-only gains for the rev-match and one back for the new gear.

### 6.4 Voltage or torque current

Voltage output works on any motor controller. Its weakness is back-EMF: as the motor speeds up, the same voltage pushes less current, so acceleration tapers off before the current limit is reached. Torque-current output (TalonFX `TorqueCurrentFOC`, which needs Phoenix Pro) commands amps directly, so the motor holds the current limit through the whole launch. `GaitModule` checks `SupportsDriveCurrent()` when the controller is set and refuses a torque-current controller on IO that cannot do it, so the mismatch is caught at startup, not mid-match.

### 6.5 Alternatives considered

| Option | Why not the default |
| --- | --- |
| Onboard PID, fixed gains | It is the default when it is good enough. It cannot follow the plant across the ratio range or into neutral. |
| Gain-scheduled PID table | It worked in prior CVT work, but needed about 100 hand-tuned points that must be redone whenever the hardware changes. |
| LQR without integral action | It leaves a steady speed error under any load the model does not include. |
| LQI (chosen) | Gains come from the model and three physical tolerances, and the schedule follows the ratio automatically. |

### 6.6 Trade-offs and evidence

**Loop rate.** The roboRIO loop runs at 50 Hz, against 1 kHz onboard. With the robot's inertia on the wheel the plant is slow compared with 20 ms, so 50 Hz is enough. The light rotor-only plant during a rev-match is the hard case. That is why it gets its own gains, which the DARE computes for the 20 ms period.

**Drive-cycle results** (power-band policy, 40 ft sprint and three match cycles):

| Drive loop | Sprint time | Sprint energy | Match-cycle RMS speed error |
| --- | --- | --- | --- |
| Onboard, volts | 2.08 s | 1232 ft-lbf | 7.15 ft/s |
| LQI, volts | 2.08 s | 1273 ft-lbf | 7.09 ft/s |
| Onboard, torque current | 2.04 s | 1377 ft-lbf | 6.64 ft/s |
| LQI, torque current | 2.02 s | 1402 ft-lbf | 6.63 ft/s |

In simulation the output type matters more than the controller: torque current is 0.04-0.06 s faster for 10-12% more energy. LQI adds little over the onboard loop here, because the simulated onboard loop runs on the same exact model, so a fixed gain is never wrong for it. LQI's real advantage, holding the same response across the ratio range and through rev-matches on real hardware, has to be shown on the bench or the robot. Until it is, LQI stays optional: if the onboard gains are good at every ratio, keep them.

**Tests.** Unit tests check that the gains change with the engaged ratio, that it tracks in neutral, that it rejects a constant load in both output modes, that it saturates without windup, that it reschedules only when the ratio moves, and that `Reset()` clears the integral.

### 6.7 CVTActuatorController

`CVTActuatorController` is an interface for closing the CVT's ratio loop on the roboRIO, for an actuator with no loop of its own. `CVTTransmission` calls it every loop with the ratio setpoint, the measured ratio and the drive state, and sends its output to `CVTIO::SetActuatorVoltage()`. GaitLib has no built-in implementation yet, because the actuator has not been chosen. The servo IO used today positions itself.

## 7. Hardware IO (gaitlib/hardware/, gaitlib-phoenix6)

The logic stays vendor-free, and IO implementations are thin adapters that only read in `UpdateInputs()` and only write in setters.

| Library | Classes | Design reason |
| --- | --- | --- |
| Core `gaitlib::hardware` | `CVTIOServo`, `DiscreteIOServo`, `ServoActuator` | Any PWM servo, with WPILib only. An optional position sensor can be analog (potentiometer) or an absolute duty-cycle encoder. Without one, the IO reports what it commanded, and `ShiftFeedback::kEncoderEstimate` confirms the ratio instead |
| `gaitlib-phoenix6` (optional) | `ModuleIOTalonFX`, `GyroIOPigeon2` | Drive in `VelocityVoltage` or `VelocityTorqueCurrentFOC` (or `VoltageOut`/`TorqueCurrentFOC` under LQI). Steer `PositionVoltage` with a remote CANcoder. Torque cut is `CoastOut` |

**Rules every IO follows.** Wheel distance comes from a sensor after the transmission. `SetDriveNeutral()` must coast, because commanding 0 V brakes a brushless motor and fights the discrete torque cut. `connected` is reported honestly so that a lost sensor faults instead of guessing. Torque-current support is opt-in (`SupportsDriveCurrent()`), and `GaitModule` refuses a torque-current controller on IO that lacks it at setup time rather than mid-match.

**Why Phoenix is a separate, static-only library.** Teams that do not use CTRE carry no CTRE dependency. The library compiles against Phoenix headers only; the robot project's own Phoenix vendordep supplies the hardware or simulation binaries, so GaitLib never has to choose between them. It is built only for the platforms Phoenix ships (roboRIO, Linux x86-64/ARM64, Windows x86-64, macOS).

## 8. Simulation and drive-cycle analysis (gaitlib/sim/, tools/drive-cycle)

Simulation supplies the numbers for the engineering report before hardware exists, and it drives the example robot.

- **`ModuleIOSim`, `CVTIOSim`, `DiscreteIOSim`** are physics models of the module and each mechanism. They are linked by a shared **`SimGearbox`** that holds the engaged ratio, or neutral, where the wheel coasts and the motor spins freely. The robot is represented by the inertia it puts on each wheel (`RobotInertiaPerWheel()`).
- **`RunDriveCycle()`** sprints one module 40 ft from rest, the cycle-time test from the technical specifications. It reports time, whole-robot energy, peak current and top speed against the SDS MK5n baseline (`Mk5nR3Config()` with `FixedTransmission{1.0}`).
- **`RunDriveProfile()` / `MatchCycleProfile()`** run a repeatable 6 s match-like cycle: sprint, cruise at 60%, stop, sprint back, creep at 15%, stop. It adds RMS speed error and *ratio travel*, a proxy for wear and slip risk.
- **`tools/drive-cycle`** is a desktop tool, never shipped. It runs the baseline, a sweep of fixed Gait ratios, the CVT under every policy and both objectives, the two-speed and the CVT with LQI. It prints a table with per-loop policy compute time and writes one CSV per run for the report's plots.

**Model limits.** The model includes the motor, reflected inertia and current limit. It leaves out wheel slip, rolling resistance, transmission losses and battery sag, and it drives in a straight line only. It is for comparing configurations; absolute numbers come from the test bench. The MK5n R3 ratio (5.27:1) comes from community ratio tables and should be checked against SDS documentation before it is quoted.

## 9. Example robot program (examples/gait-drive)

The example is a complete robot program. In simulation it races **12 drivetrains** at once, one per lane: {CVT, two-speed} x {ratio search, MPC, power band, speed threshold, neural network, fixed manual ratio}. A real robot runs one drivetrain, the CVT with ratio search.

- **Speed test (40 ft)** in speed mode compares time. **Efficiency test (10 ft)** in efficiency mode compares energy. Every lane drives the same distance and brakes at 15 ft/s^2 to rest on the line, so braking energy is counted.
- Each combination publishes under `/Gait/<Mechanism>/<Policy>/`, with an AdvantageScope layout (`advantagescope/GaitDrive.json`) and `.wpilog` logs.
- Teleop drives all 12 with one stick. Test mode alternates between the ends of the ratio range.
- `./gradlew check` runs both auto tests under simulated time (`frc::sim::PauseTiming`/`StepTiming`), so they are deterministic and independent of machine speed.

**Why it exists.** It is the integration test of the public API, it is built in CI against every commit, and it is the demonstration for reviewers. It also makes the claim "swap the mechanism with one line" visible.

## 10. Transmission efficiency bench (examples/transmission-bench)

The bench measures how much of the power into a transmission comes out, across ratio, speed and load. It produces the absolute numbers that simulation cannot.

**Hardware.** One Falcon 500 drives the input (`VelocityTorqueCurrentFOC`, Phoenix Pro). A second Falcon 500 brakes the output (`TorqueCurrentFOC`). A load cell on a reaction arm measures output torque, read by a Raspberry Pi Pico 2 that streams readings to the roboRIO over USB. A servo shifts the mechanism through GaitLib's own `CVTTransmission` or `DiscreteTransmission` with `gaitlib::hardware` servo IO. The servo has no sensor, so the ratio is confirmed from the two Falcons' encoders (`kEncoderEstimate`).

**Why it reuses GaitLib.** Running the real transmission logic on the bench tests the shifting code and the mechanism together. Servo IO was added to the library first, rather than written into the bench, so the robot gets the same tested code.

| Quantity | Source |
| --- | --- |
| Input torque | Input Falcon torque current * Falcon 500 FOC kT * input coupling |
| Output torque | (Load cell reading - tare) * scale * arm length |
| Efficiency | mean(torque_out * speed_out) / mean(torque_in * speed_in) over the measurement window |
| System efficiency | Output power / input Falcon electrical power (V * I) |
| Measured ratio, slip | mean speed_in / mean speed_out; slip = 1 - set ratio / measured ratio |

**Modes.** Teleop runs one operating point from the dashboard with a live efficiency reading. Test sweeps ratio x input speed x load torque and writes a CSV. Autonomous runs a spin-up check, a single-ratio sweep on the fixed ratio (no servo needed), or a traction-limit sweep that finds the load at which each ratio and speed slips. Load-cell calibration runs while disabled, records a point only once the reading settles, and prints the constants to paste into code.

**Safety.** `BenchSafety` trips on shaft overspeed, input stall against the load, a lost load cell or a transmission fault. A trip latches until the bench is re-enabled. Each motor is capped at 60 A stator and 40 A supply, so the pair fits a 12 V, 1500 W supply. The braking motor regenerates onto the bus, so the bench runs from a battery, or a battery in parallel with a supply that has reverse-current blocking.

**Load-cell firmware (pico/).** Native C++ on the Pico SDK reads the HX711 and prints one raw count per line. Non-numeric lines are ignored, a saturated reading counts as disconnected, a 2 s watchdog reboots a stalled Pico, and the roboRIO reopens an unplugged port automatically. The HX711 driver has host-side unit tests that need no SDK.

**Measurement caveats.** Input torque relies on the Falcon's datasheet kT and includes coupling losses; a second load cell on the input would remove both. Efficiency is a ratio of mean powers, so a point that is not at steady state reads wrong (check the CSV's output-power standard deviation). Slip is only meaningful once the servo calibration matches the real transmission.