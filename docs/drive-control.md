# Drive control (LQI) {#drive_control}

By default `GaitModule` sends velocity setpoints to the motor controller (`ModuleIO::SetDriveMotorVelocity()`),
and the controller's onboard loop holds them. Those gains are fixed, but the Gait module's plant isn't. The inertia
the drive motor sees is its rotor plus the robot's inertia reflected through the total reduction:

    J = J_motor + J_wheel / (fixedReduction × ratio)²

so it changes several-fold across a CVT's range. During a discrete shift's rev-match it drops to the bare rotor,
because no ratio is engaged. Gains tuned at one ratio are sluggish or oscillatory at another. This is why classical
PID needed around 100 gain-scheduled points in the CVT work the proposal reviews.

## LQIDriveVelocityController

`gaitlib::LQIDriveVelocityController` runs the drive velocity loop on the roboRIO instead:

- **Model-based gains.** An LQR (WPILib's `frc::LinearQuadraticRegulator`, a DARE solve) is computed for the plant
  at the engaged ratio, or for the rotor alone while rev-matching. Gains are recomputed only when the ratio moves by
  more than `rescheduleTolerance`, so a CVT costs one small DARE solve every few loops.
- **Integral action.** The state is augmented with the integral of velocity error, so steady loads (carpet, battery
  sag, model error) are rejected without steady-state error.
- **Anti-windup.** The integrator stops while the output is saturated.

```cpp
gaitlib::LQIDriveVelocityControllerConfig lqi{
    moduleConfig, frc::DCMotor::KrakenX60(1), /*motorInertia=*/gaitlib::pound_square_foot_t{0.00237},
    gaitlib::sim::RobotInertiaPerWheel(115_lb, 4, moduleConfig.wheelRadius),
    /*maxCurrent=*/80_A};
module.SetDriveVelocityController(std::make_unique<gaitlib::LQIDriveVelocityController>(lqi));
```

The module then commands `ModuleIO::SetDriveVoltage()` (`VoltageOut` with gaitlib-phoenix6). Pass `nullptr` to go
back to onboard control.

### Torque-current output

Set `lqi.output = gaitlib::DriveOutput::kTorqueCurrent` to command amps instead (`ModuleIO::SetDriveCurrent()`,
`TorqueCurrentFOC` with gaitlib-phoenix6). The plant model switches with it. In volts, back-EMF damps the motor
(`dω/dt = a·ω + b·V`, feedforward `setpoint / Kv`). In amps, current sets torque directly (`dω/dt = Kt·I / J`), so
there's no feedforward and the integrator picks up the load. `maxCurrent` is the limit; keep it at or under the
motor controller's torque-current limit. `SetDriveVelocityController()` throws if the module's `ModuleIO` can't do
torque current.

Over the drive-cycle sprint, torque current is faster than voltage: it holds the current limit through the launch
instead of tapering off as the motor speeds up. It also uses a bit more energy. Torque current needs Phoenix Pro on
TalonFX.

## Tuning

Tuning uses Bryson's rule: `velocityTolerance` is the velocity error you'd accept, `integralTolerance` the accumulated
error (revolutions of the motor), and `maxVoltage` (or `maxCurrent`) the effort. Shrink a tolerance to make that state matter more.
Get `wheelInertia` from the robot's mass (`sim::RobotInertiaPerWheel()`) and `motorInertia` from the motor
datasheet.

## Tradeoffs

The roboRIO loop runs at 50 Hz, while the motor controller's runs at 1 kHz. With the robot's inertia on the wheel,
the drive is slow enough that 50 Hz control works well; the unit tests and the drive-cycle tool exercise it. The
light rotor-only plant while rev-matching is the hard case, which is why its gains are computed separately. If the
onboard loop is already good enough at every ratio, keep it: `SetDriveVelocityController()` is optional. A custom
`DriveVelocityController` can replace LQI with anything else that uses the ratio.
