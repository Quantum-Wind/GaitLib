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

`DiscreteIO` for a servo actuator with a gear sensor, as a sketch:

```cpp
class DiscreteIOServo : public gaitlib::DiscreteIO {
 public:
  void UpdateInputs(gaitlib::DiscreteIOInputs& inputs) override {
    inputs.connected = true;
    inputs.actuatorPosition = m_servo.GetPosition();
    // Engaged once the gear sensor confirms the commanded gear.
    inputs.engagedGear = m_gearSensor.Get() == m_commanded
                             ? std::optional<int>{m_commanded}
                             : std::nullopt;
  }
  void SetGear(int gear) override {
    m_commanded = gear;
    m_servo.SetPosition(gear == 0 ? 0.2 : 0.8);
  }
  void Stop() override { m_servo.SetDisabled(); }
  // ...
};
```

`CVTIO` follows the same pattern, but with `SetRatio(double)` and a measured `ratio`. If the actuator
has no loop of its own, also implement `SupportsActuatorVoltage()` and `SetActuatorVoltage()`, then give the
transmission a `CVTActuatorController` (see @ref transmissions).
