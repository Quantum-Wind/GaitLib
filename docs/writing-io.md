# Connecting hardware {#writing_io}

Core GaitLib has no vendor dependencies. Hardware is reached through three small interfaces,
implemented in the robot project or taken from `gaitlib-phoenix6`:

| Interface | Hardware | Phoenix 6 implementation |
|---|---|---|
| `ModuleIO` | drive motor, steer motor, steering encoder, wheel-side encoder | `phoenix6::ModuleIOTalonFX` |
| `CVTIO` or `DiscreteIO` | the shifting actuator and its sensor | — (depends on the chosen actuator) |
| `GyroIO` | IMU | `phoenix6::GyroIOPigeon2` |

## Rules every implementation follows

- **Wheel distance comes from a sensor after the transmission.** With a variable ratio, motor
  rotations don't map to wheel distance, so `ModuleIOInputs::wheelPosition` and `wheelVelocity`
  must be wheel-side.
- **`SetDriveNeutral()` coasts.** The discrete shifter's torque cut depends on it. Commanding 0 V
  instead brakes a brushless motor and fights the shift.
- **Report `connected` honestly.** A transmission that loses its sensor faults and holds its ratio
  rather than guessing.
- **Torque-current control is optional.** If the motor controller can command stator current
  (field-oriented), override `SupportsDriveCurrent()` to return true and implement
  `SetDriveCurrent()`. Otherwise leave both alone: `GaitModule` refuses a torque-current drive
  controller on that IO when it's set, instead of failing mid-match.
- **Units:** everything is imperial: feet, inches, ft/s, pounds, lb·ft², ft·lbf, and horsepower. Motor and wheel
  rotation is RPM and revolutions, and heading rates are deg/s. Volts, amps, and seconds have no imperial version. WPILib types such as `frc::SwerveModuleState`
  store meters internally, so assign to and read them through `units::feet_per_second_t` and `units::foot_t`.
  Convert vendor units inside the IO, and calculate with the unit types, keeping `.value()` for calls
  into libraries that only take plain numbers.
- `UpdateInputs()` is called once per loop and should only read. Writes happen in the setters.

## Using gaitlib-phoenix6

```cpp
#include <gaitlib/phoenix6/ModuleIOTalonFX.h>

gaitlib::phoenix6::ModuleIOTalonFXConfig io;
io.driveMotorId = 1;
io.steerMotorId = 2;
io.steerEncoderId = 3;
io.wheelEncoderId = 4;        // CANcoder on the transmission output
io.steerEncoderOffset = 0.137_tr;
io.canBus = ctre::phoenix6::CANBus{"drivetrain"};

auto moduleIo = std::make_unique<gaitlib::phoenix6::ModuleIOTalonFX>(io);
```

Drive runs `VelocityVoltage` on the rotor, steer runs `PositionVoltage` with the steering CANcoder
as a remote sensor, the torque cut is `CoastOut`, and `Stop()` is `NeutralOut`. Tune the gains in
`ModuleIOTalonFXConfig` with Phoenix Tuner.

### Voltage or torque current

TalonFX drive motors can be commanded in volts or in amps of torque current (FOC), and
`ModuleIOTalonFX` does both:

| | Voltage (`DriveOutput::kVoltage`) | Torque current (`DriveOutput::kTorqueCurrent`) |
|---|---|---|
| Onboard velocity loop (`driveVelocityOutput`) | `VelocityVoltage` | `VelocityTorqueCurrentFOC` |
| roboRIO loop (`LQIDriveVelocityControllerConfig::output`) | `VoltageOut` | `TorqueCurrentFOC` |
| Gains (`driveKP`, `driveKS`, `driveKV`) | volts per rotor rotation/s | amps per rotor rotation/s |

```cpp
io.driveVelocityOutput = gaitlib::DriveOutput::kTorqueCurrent;
io.driveKP = 5.0;   // amps per rotation/s
io.driveKV = 0.0;   // holding speed takes only the load's current
```

Torque current sets the motor's torque directly, so acceleration doesn't fade as back-EMF rises or
the battery sags, until the motor runs out of voltage near top speed. Its peak is
`driveStatorCurrentLimit`. It needs a Phoenix Pro license on the drive motor. `useFOC` is a
separate setting: FOC commutation on the voltage requests (also Pro), which adds peak power but
still commands volts. The two settings are independent.

For simulation, `sim::ModuleIOSim` supports both: set `ModuleIOSimConstants::driveVelocityOutput`
to match the robot, and use `frc::DCMotor::KrakenX60FOC()` for `driveMotor` if the real motor runs
FOC.

## A shifting actuator

### Servos (`gaitlib::hardware`)

For a mechanism moved by a PWM servo, `CVTIOServo` and `DiscreteIOServo` need nothing beyond
WPILib. Both take a `ServoConfig`: the PWM channel, the pulse widths at either end of the travel
(from the servo's datasheet), and optionally a `ServoFeedbackConfig` for a position sensor, either
an analog voltage (a potentiometer) or an absolute duty-cycle encoder. Positions are 0..1 across the
travel.

```cpp
#include <gaitlib/hardware/CVTIOServo.h>
#include <gaitlib/hardware/DiscreteIOServo.h>

using namespace gaitlib;

// CVT: the ratio at measured servo positions, interpolated in between.
hardware::CVTIOServoConfig cvtIo{hardware::ServoConfig{0, 1000_us, 2000_us},
                                 {{0.0, 2.0}, {0.5, 1.1}, {1.0, 0.5}}};
CVTTransmissionConfig cvt{0.5, 2.0, 6000_rpm};
cvt.feedback = ShiftFeedback::kEncoderEstimate;  // no ratio sensor
auto cvtTransmission = std::make_unique<CVTTransmission>(
    cvt, std::make_unique<hardware::CVTIOServo>(cvtIo));

// Discrete: one servo position per gear.
hardware::ServoConfig servo{1, 1000_us, 2000_us};
servo.feedback = hardware::ServoFeedbackConfig{
    hardware::ServoFeedbackConfig::Type::kAnalog, 0, 0.5, 4.5};  // volts at 0 and 1
hardware::DiscreteIOServoConfig shifterIo{servo, {0.2, 0.8}, 0.05};
```

With a sensor, the IO reports the measured position: the ratio through the calibration, or the gear
whose position it is within tolerance of. Without one, a PWM servo can't report anything, so the IO
reports what it commanded. Set `ShiftFeedback::kEncoderEstimate` in the transmission config so the
encoders confirm the ratio instead (see @ref transmissions). A position sensor only shows that the
actuator arrived. If the mechanism can fail to engage with the actuator in place, use the estimate
even with a sensor.

### Other actuators

Implement `CVTIO` or `DiscreteIO` directly. `UpdateInputs()` reads, `SetRatio()`/`SetGear()`
command, `Stop()` neutrals. If a CVT actuator has no loop of its own, also implement
`SupportsActuatorVoltage()` and `SetActuatorVoltage()`, then give the transmission a
`CVTActuatorController` (see @ref transmissions).
