# Class diagrams {#class_diagrams}

Generated from the code by [clang-uml](https://github.com/bkryza/clang-uml) using the root
`.clang-uml` config. GitHub renders the Mermaid below. For other formats, the same diagrams are in
`docs/uml/` as Mermaid (`.mmd`, open in [mermaid.live](https://mermaid.live)) and PlantUML (`.puml`,
open in the [PlantUML server](https://www.plantuml.com/plantuml) or CLion's PlantUML Integration
plugin), where they can be edited or exported as SVG or PNG.

To regenerate after the code changes, from the repo root:

```bash
./gradlew rootCompileCommands
clang-uml -g mermaid -g plantuml   # nix-shell -p clang-uml on NixOS
python3 docs/uml/abridge.py         # names-only overview and its scoped views
python3 docs/uml/embed.py           # refreshes this page from docs/uml/*.mmd
```

## GaitLib overview (abridged)

Every class and interface with its relationships, without members. `<<interface>>` classes have
only pure virtual methods and are realized (dashed arrow); `<<abstract>>` ones have some default
behavior and are extended. Filled diamonds are ownership (composition, labeled with the field and
its multiplicity); plain arrows are shared references. `docs/uml/overview.puml` is the same diagram
with every member.
The sections after it split this diagram into smaller scoped views with the same notation.

```mermaid
classDiagram
    class CVTActuatorController
    class CVTIO
    class CVTTransmission
    class DiscreteIO
    class DiscreteTransmission
    class DriveVelocityController
    class EnergyMeter
    class FixedTransmission
    class GaitDrive
    class GaitModule
    class GyroIO
    class LQIDriveVelocityController
    class MPCPolicy
    class ManualPolicy
    class ModuleIO
    class NeuralNetworkPolicy
    class PowerBandPolicy
    class RatioSearchPolicy
    class ShiftPolicy
    class SpeedThresholdPolicy
    class Transmission
    namespace hardware {
        class CVTIOServo
        class DiscreteIOServo
        class ServoActuator
    }
    namespace phoenix6 {
        class GyroIOPigeon2
        class ModuleIOTalonFX
    }
    namespace sim {
        class CVTIOSim
        class DiscreteIOSim
        class ModuleIOSim
        class SimGearbox
    }
    <<interface>> CVTActuatorController
    <<abstract>> CVTIO
    <<interface>> DiscreteIO
    <<interface>> DriveVelocityController
    <<interface>> GyroIO
    <<abstract>> ModuleIO
    <<interface>> ShiftPolicy
    <<abstract>> Transmission
    GaitModule *-- "1" ModuleIO : io
    GaitModule *-- "1" Transmission : transmission
    GaitModule *-- "0..1" ShiftPolicy : policy
    GaitModule *-- "0..1" DriveVelocityController : driveVelocityController
    GaitModule *-- "1" EnergyMeter : energy
    GaitDrive *-- "4" GaitModule : modules
    GaitDrive *-- "0..1" GyroIO : gyro
    GaitDrive *-- "1" ShiftPolicy : policy
    CVTTransmission *-- "1" CVTIO : io
    CVTTransmission *-- "0..1" CVTActuatorController : actuatorController
    Transmission <|-- CVTTransmission
    DiscreteTransmission *-- "1" DiscreteIO : io
    Transmission <|-- DiscreteTransmission
    ShiftPolicy <|.. PowerBandPolicy
    NeuralNetworkPolicy *-- "1" PowerBandPolicy : feedforward
    ShiftPolicy <|.. NeuralNetworkPolicy
    ShiftPolicy <|.. SpeedThresholdPolicy
    ShiftPolicy <|.. MPCPolicy
    ShiftPolicy <|.. RatioSearchPolicy
    ShiftPolicy <|.. ManualPolicy
    DriveVelocityController <|.. LQIDriveVelocityController
    CVTIOServo *-- "1" ServoActuator : servo
    CVTIO <|-- CVTIOServo
    DiscreteIOServo *-- "1" ServoActuator : servo
    DiscreteIO <|.. DiscreteIOServo
    ModuleIOSim --> "1" SimGearbox : gearbox
    ModuleIO <|-- ModuleIOSim
    CVTIOSim --> "1" SimGearbox : gearbox
    CVTIO <|-- CVTIOSim
    DiscreteIOSim --> "1" SimGearbox : gearbox
    DiscreteIO <|.. DiscreteIOSim
    GyroIO <|.. GyroIOPigeon2
    ModuleIO <|-- ModuleIOTalonFX
    Transmission <|-- FixedTransmission
```

## Overview: drive structure

What `GaitDrive` and each `GaitModule` own, and the interfaces they hold.

```mermaid
classDiagram
    class DriveVelocityController
    class EnergyMeter
    class GaitDrive
    class GaitModule
    class GyroIO
    class LQIDriveVelocityController
    class ModuleIO
    class ShiftPolicy
    class Transmission
    <<interface>> DriveVelocityController
    <<interface>> GyroIO
    <<abstract>> ModuleIO
    <<interface>> ShiftPolicy
    <<abstract>> Transmission
    GaitModule *-- "1" ModuleIO : io
    GaitModule *-- "1" Transmission : transmission
    GaitModule *-- "0..1" ShiftPolicy : policy
    GaitModule *-- "0..1" DriveVelocityController : driveVelocityController
    GaitModule *-- "1" EnergyMeter : energy
    GaitDrive *-- "4" GaitModule : modules
    GaitDrive *-- "0..1" GyroIO : gyro
    GaitDrive *-- "1" ShiftPolicy : policy
    DriveVelocityController <|.. LQIDriveVelocityController
```

## Overview: transmissions

The `Transmission` implementations and the IO and actuator interfaces they own.

```mermaid
classDiagram
    class CVTActuatorController
    class CVTIO
    class CVTTransmission
    class DiscreteIO
    class DiscreteTransmission
    class FixedTransmission
    class Transmission
    <<interface>> CVTActuatorController
    <<abstract>> CVTIO
    <<interface>> DiscreteIO
    <<abstract>> Transmission
    CVTTransmission *-- "1" CVTIO : io
    CVTTransmission *-- "0..1" CVTActuatorController : actuatorController
    Transmission <|-- CVTTransmission
    DiscreteTransmission *-- "1" DiscreteIO : io
    Transmission <|-- DiscreteTransmission
    Transmission <|-- FixedTransmission
```

## Overview: shift policies

The `ShiftPolicy` implementations.

```mermaid
classDiagram
    class MPCPolicy
    class ManualPolicy
    class NeuralNetworkPolicy
    class PowerBandPolicy
    class RatioSearchPolicy
    class ShiftPolicy
    class SpeedThresholdPolicy
    <<interface>> ShiftPolicy
    ShiftPolicy <|.. PowerBandPolicy
    NeuralNetworkPolicy *-- "1" PowerBandPolicy : feedforward
    ShiftPolicy <|.. NeuralNetworkPolicy
    ShiftPolicy <|.. SpeedThresholdPolicy
    ShiftPolicy <|.. MPCPolicy
    ShiftPolicy <|.. RatioSearchPolicy
    ShiftPolicy <|.. ManualPolicy
```

## Overview: hardware IO

The real-hardware IO implementations (`hardware`, `phoenix6`) and the interfaces they implement.

```mermaid
classDiagram
    class CVTIO
    class DiscreteIO
    class GyroIO
    class ModuleIO
    namespace hardware {
        class CVTIOServo
        class DiscreteIOServo
        class ServoActuator
    }
    namespace phoenix6 {
        class GyroIOPigeon2
        class ModuleIOTalonFX
    }
    <<abstract>> CVTIO
    <<interface>> DiscreteIO
    <<interface>> GyroIO
    <<abstract>> ModuleIO
    CVTIOServo *-- "1" ServoActuator : servo
    CVTIO <|-- CVTIOServo
    DiscreteIOServo *-- "1" ServoActuator : servo
    DiscreteIO <|.. DiscreteIOServo
    GyroIO <|.. GyroIOPigeon2
    ModuleIO <|-- ModuleIOTalonFX
```

## Overview: simulation IO

The simulated IO implementations (`sim`) and the interfaces they implement.

```mermaid
classDiagram
    class CVTIO
    class DiscreteIO
    class ModuleIO
    namespace sim {
        class CVTIOSim
        class DiscreteIOSim
        class ModuleIOSim
        class SimGearbox
    }
    <<abstract>> CVTIO
    <<interface>> DiscreteIO
    <<abstract>> ModuleIO
    ModuleIOSim --> "1" SimGearbox : gearbox
    ModuleIO <|-- ModuleIOSim
    CVTIOSim --> "1" SimGearbox : gearbox
    CVTIO <|-- CVTIOSim
    DiscreteIOSim --> "1" SimGearbox : gearbox
    DiscreteIO <|.. DiscreteIOSim
```

## Transmission interface and implementations

```mermaid
classDiagram
    class C_0009421807783621436568["ShiftState"]
    class C_0009421807783621436568 {
        <<enumeration>>
        kEngaged
        kShifting
        kNeutral
        kFault
    }
    class C_0014003702716085773731["TransmissionContext"]
    class C_0014003702716085773731 {
        +driveCurrent : units::ampere_t
        +driveMotorVelocity : units::revolutions_per_minute_t
        +dt : units::second_t
        +estimatedRatio : std::optional&lt;double&gt;
        +wheelVelocity : units::revolutions_per_minute_t
    }
    class C_0004077349236543295699["DriveMode"]
    class C_0004077349236543295699 {
        <<enumeration>>
        kTrack
        kRevMatch
        kNeutral
    }
    class C_0015837996321441997272["DriveCommand"]
    class C_0015837996321441997272 {
        +mode : DriveMode
        +ratio : double
    }
    class C_0011852140718747551270["Transmission"]
    class C_0011852140718747551270 {
        <<abstract>>
        +~Transmission() [default,constexpr] void
        +ClampRatio(double ratio) [const] double
        +GetAvailableRatios() [const] std::vector&lt;double&gt;*
        +GetDriveCommand() [const] DriveCommand*
        +GetEffectiveRatio() [const] double*
        +GetMaxRatio() [const] double*
        +GetMinRatio() [const] double*
        +GetRatioSetpoint() [const] double*
        +GetShiftState() [const] ShiftState*
        +InitSendable(wpi::SendableBuilder & builder) void
        +Periodic(const TransmissionContext & context) void*
        +RequestRatio(double ratio) void*
        +Stop() void*
    }
    class C_0012016228994989940722["CVTIO"]
    class C_0012016228994989940722 {
        <<abstract>>
        +~CVTIO() [default,constexpr] void
        +SetActuatorVoltage(units::volt_t voltage) void
        +SetRatio(double ratio) void*
        +Stop() void*
        +SupportsActuatorVoltage() [const] bool
        +UpdateInputs(CVTIOInputs & inputs) void*
    }
    class C_0006881622521738374881["CVTTransmission"]
    class C_0006881622521738374881 {
        +CVTTransmission(const CVTTransmissionConfig & config, std::unique_ptr&lt;CVTIO&gt; io) void
        +GetAvailableRatios() [const] std::vector&lt;double&gt;
        +GetConfig() [const] const CVTTransmissionConfig &
        +GetDriveCommand() [const] DriveCommand
        +GetEffectiveRatio() [const] double
        +GetInputs() [const] const CVTIOInputs &
        +GetMaxRatio() [const] double
        +GetMinRatio() [const] double
        +GetRatioSetpoint() [const] double
        +GetShiftState() [const] ShiftState
        +InitSendable(wpi::SendableBuilder & builder) void
        +Periodic(const TransmissionContext & context) void
        +RequestRatio(double ratio) void
        +SetActuatorController(std::unique_ptr&lt;CVTActuatorController&gt; controller) void
        +Stop() void
    }
    class C_0016706311312758869484["DiscreteIO"]
    class C_0016706311312758869484 {
        <<abstract>>
        +~DiscreteIO() [default,constexpr] void
        +SetGear(int gear) void*
        +Stop() void*
        +UpdateInputs(DiscreteIOInputs & inputs) void*
    }
    class C_0011117516447594686485["DiscreteTransmission"]
    class C_0011117516447594686485 {
        +DiscreteTransmission(const DiscreteTransmissionConfig & config, std::unique_ptr&lt;DiscreteIO&gt; io) void
        +GetAvailableRatios() [const] std::vector&lt;double&gt;
        +GetConfig() [const] const DiscreteTransmissionConfig &
        +GetDriveCommand() [const] DriveCommand
        +GetEffectiveRatio() [const] double
        +GetFaultCount() [const] int
        +GetGear() [const] int
        +GetInputs() [const] const DiscreteIOInputs &
        +GetMaxRatio() [const] double
        +GetMinRatio() [const] double
        +GetRatioSetpoint() [const] double
        +GetShiftState() [const] ShiftState
        +GetTargetGear() [const] int
        +InitSendable(wpi::SendableBuilder & builder) void
        +Periodic(const TransmissionContext & context) void
        +RequestRatio(double ratio) void
        +SelectGear(double ratio) [const] int
        +Stop() void
    }
    class C_0005617945646946178935["hardware::CVTIOServo"]
    class C_0005617945646946178935 {
        +CVTIOServo(const CVTIOServoConfig & config) void
        +PositionToRatio(double position) [const] double
        +RatioToPosition(double ratio) [const] double
        +SetRatio(double ratio) void
        +Stop() void
        +UpdateInputs(CVTIOInputs & inputs) void
    }
    class C_0013600807764210510607["hardware::DiscreteIOServo"]
    class C_0013600807764210510607 {
        +DiscreteIOServo(const DiscreteIOServoConfig & config) void
        +SetGear(int gear) void
        +Stop() void
        +UpdateInputs(DiscreteIOInputs & inputs) void
    }
    class C_0005537634494594325382["sim::CVTIOSim"]
    class C_0005537634494594325382 {
        +CVTIOSim(const CVTTransmissionConfig & config, std::shared_ptr&lt;SimGearbox&gt; gearbox, const CVTIOSimConstants & constants = &lbrace;&rbrace;) void
        +SetConnected(bool connected) void
        +SetRatio(double ratio) void
        +Stop() void
        +UpdateInputs(CVTIOInputs & inputs) void
    }
    class C_0003206045368873116021["sim::DiscreteIOSim"]
    class C_0003206045368873116021 {
        +DiscreteIOSim(const DiscreteTransmissionConfig & config, std::shared_ptr&lt;SimGearbox&gt; gearbox, const DiscreteIOSimConstants & constants = &lbrace;&rbrace;) void
        +SetConnected(bool connected) void
        +SetFailToEngage(bool fail) void
        +SetGear(int gear) void
        +Stop() void
        +UpdateInputs(DiscreteIOInputs & inputs) void
    }
    C_0015837996321441997272 o-- C_0004077349236543295699 : +mode
    C_0011852140718747551270 ..> C_0014003702716085773731 : 
    C_0011852140718747551270 ..> C_0009421807783621436568 : 
    C_0011852140718747551270 ..> C_0015837996321441997272 : 
    C_0006881622521738374881 ..> C_0015837996321441997272 : 
    C_0006881622521738374881 o-- C_0012016228994989940722 : -m_io
    C_0006881622521738374881 o-- C_0014003702716085773731 : -m_context
    C_0006881622521738374881 o-- C_0009421807783621436568 : -m_state
    C_0011852140718747551270 <|-- C_0006881622521738374881 : 
    C_0011117516447594686485 ..> C_0009421807783621436568 : 
    C_0011117516447594686485 ..> C_0015837996321441997272 : 
    C_0011117516447594686485 o-- C_0016706311312758869484 : -m_io
    C_0011117516447594686485 o-- C_0014003702716085773731 : -m_context
    C_0011852140718747551270 <|-- C_0011117516447594686485 : 
    C_0012016228994989940722 <|-- C_0005617945646946178935 : 
    C_0016706311312758869484 <|-- C_0013600807764210510607 : 
    C_0012016228994989940722 <|-- C_0005537634494594325382 : 
    C_0016706311312758869484 <|-- C_0003206045368873116021 : 

%% Generated with clang-uml, version 0.6.2
%% LLVM version clang version 21.1.8
```

## Shift policies and objectives

```mermaid
classDiagram
    class C_0015069239303976373168["ShiftObjective"]
    class C_0015069239303976373168 {
        +Efficiency() [constexpr] ShiftObjective$
        +Speed() [constexpr] ShiftObjective$
        +energyWeight : double
        +speedWeight : double
    }
    class C_0004087311108528475648["ShiftContext"]
    class C_0004087311108528475648 {
        +batteryVoltage : units::volt_t
        +currentRatio : double
        +dt : units::second_t
        +measuredWheelSpeed : units::feet_per_second_t
        +motorVelocity : units::revolutions_per_minute_t
        +objective : ShiftObjective
        +wheelSpeed : units::feet_per_second_t
    }
    class C_0001048500855546650542["ShiftPolicy"]
    class C_0001048500855546650542 {
        <<abstract>>
        +~ShiftPolicy() [default,constexpr] void
        +Calculate(const ShiftContext & context) double*
    }
    class C_0001524359149416430667["PowerBandPolicy"]
    class C_0001524359149416430667 {
        +PowerBandPolicy(const GaitModuleConfig & module, units::revolutions_per_minute_t targetMotorSpeed) void
        +Calculate(const ShiftContext & context) double
    }
    class C_0012192509740049652294["NeuralNetworkPolicy"]
    class C_0012192509740049652294 {
        +NeuralNetworkPolicy(const NeuralNetworkPolicyConfig & config) void
        +Calculate(const ShiftContext & context) double
        +Evaluate(double error, double errorChange) [const] double
        +GetCorrection() [const] double
        +GetTrainingSteps() [const] int
        +Reset() void
    }
    class C_0002265015963417612779["SpeedThresholdPolicy"]
    class C_0002265015963417612779 {
        +SpeedThresholdPolicy(std::vector&lt;double&gt; ratios, std::vector&lt;units::feet_per_second_t&gt; shiftSpeeds, units::feet_per_second_t hysteresis = 0.98_fps) void
        +Calculate(const ShiftContext & context) double
    }
    class C_0003200153033467554164["DriveModel"]
    class C_0003200153033467554164 {
        +DriveModel(const GaitModuleConfig & module, const frc::DCMotor & motor, units::pound_t massPerModule, units::ampere_t currentLimit) void
        +currentLimit : units::ampere_t
        +massPerModule : units::pound_t
        +module : GaitModuleConfig
        +motor : frc::DCMotor
        +rollingResistance : double
    }
    class C_0018172010363647351770["MPCPolicy"]
    class C_0018172010363647351770 {
        +MPCPolicy(const MPCPolicyConfig & config) void
        +Calculate(const ShiftContext & context) double
        +GetLastSolveSucceeded() [const] bool
        +GetLastSolveTime() [const] units::second_t
        +GetPlan() [const] const std::vector&lt;double&gt; &
    }
    class C_0001914898064711282023["RatioSearchPolicy"]
    class C_0001914898064711282023 {
        +RatioSearchPolicy(const RatioSearchPolicyConfig & config) void
        +Calculate(const ShiftContext & context) double
        +Predict(double ratio, units::feet_per_second_t speed, units::feet_per_second_t target, units::volt_t available, units::second_t dt) [const] RatioPrediction
    }
    class C_0007369747830745294624["ManualPolicy"]
    class C_0007369747830745294624 {
        +ManualPolicy(double ratio = 1.0) void
        +Calculate(const ShiftContext & context) double
        +GetRatio() [const] double
        +SetRatio(double ratio) void
    }
    C_0004087311108528475648 o-- C_0015069239303976373168 : +objective
    C_0001048500855546650542 ..> C_0004087311108528475648 : 
    C_0001524359149416430667 ..> C_0004087311108528475648 : 
    C_0001048500855546650542 <|-- C_0001524359149416430667 : 
    C_0012192509740049652294 ..> C_0004087311108528475648 : 
    C_0012192509740049652294 o-- C_0001524359149416430667 : -m_feedforward
    C_0001048500855546650542 <|-- C_0012192509740049652294 : 
    C_0002265015963417612779 ..> C_0004087311108528475648 : 
    C_0001048500855546650542 <|-- C_0002265015963417612779 : 
    C_0018172010363647351770 ..> C_0004087311108528475648 : 
    C_0001048500855546650542 <|-- C_0018172010363647351770 : 
    C_0001914898064711282023 ..> C_0004087311108528475648 : 
    C_0001048500855546650542 <|-- C_0001914898064711282023 : 
    C_0007369747830745294624 ..> C_0004087311108528475648 : 
    C_0001048500855546650542 <|-- C_0007369747830745294624 : 

%% Generated with clang-uml, version 0.6.2
%% LLVM version clang version 21.1.8
```

## Drive layers

```mermaid
classDiagram
    class C_0001048500855546650542["ShiftPolicy"]
    class C_0001048500855546650542 {
        <<abstract>>
        +~ShiftPolicy() [default,constexpr] void
        +Calculate(const ShiftContext & context) double*
    }
    class C_0000330374115649321907["DriveVelocityController"]
    class C_0000330374115649321907 {
        <<abstract>>
        +~DriveVelocityController() [default,constexpr] void
        +Calculate(units::revolutions_per_minute_t setpoint, units::revolutions_per_minute_t measured, std::optional&lt;double&gt; ratio) DriveEffort*
        +GetOutputType() [const] DriveOutput*
        +Reset() void*
    }
    class C_0014343893830429439984["EnergyMeter"]
    class C_0014343893830429439984 {
        +GetEnergy() [const] units::energy::foot_pound_t
        +GetPeakCurrent() [const] units::ampere_t
        +GetPeakPower() [const] units::horsepower_t
        +GetPower() [const] units::horsepower_t
        +Reset() void
        +Update(units::volt_t appliedVoltage, units::ampere_t current, units::second_t dt) void
    }
    class C_0007055908530547151002["ModuleIO"]
    class C_0007055908530547151002 {
        <<abstract>>
        +~ModuleIO() [default,constexpr] void
        +SetDriveCurrent(units::ampere_t current) void
        +SetDriveMotorVelocity(units::revolutions_per_minute_t velocity) void*
        +SetDriveNeutral() void*
        +SetDriveVoltage(units::volt_t voltage) void*
        +SetSteerAngle(const frc::Rotation2d & angle) void*
        +Stop() void*
        +SupportsDriveCurrent() [const] bool
        +UpdateInputs(ModuleIOInputs & inputs) void*
    }
    class C_0011852140718747551270["Transmission"]
    class C_0011852140718747551270 {
        <<abstract>>
        +~Transmission() [default,constexpr] void
        +ClampRatio(double ratio) [const] double
        +GetAvailableRatios() [const] std::vector&lt;double&gt;*
        +GetDriveCommand() [const] DriveCommand*
        +GetEffectiveRatio() [const] double*
        +GetMaxRatio() [const] double*
        +GetMinRatio() [const] double*
        +GetRatioSetpoint() [const] double*
        +GetShiftState() [const] ShiftState*
        +InitSendable(wpi::SendableBuilder & builder) void
        +Periodic(const TransmissionContext & context) void*
        +RequestRatio(double ratio) void*
        +Stop() void*
    }
    class C_0002698262088248295497["GaitModule"]
    class C_0002698262088248295497 {
        +GaitModule(const GaitModuleConfig & config, std::unique_ptr&lt;ModuleIO&gt; io, std::unique_ptr&lt;Transmission&gt; transmission, std::unique_ptr&lt;ShiftPolicy&gt; policy = nullptr) void
        +GetConfig() [const] const GaitModuleConfig &
        +GetEnergyMeter() EnergyMeter &
        +GetEnergyMeter() [const] const EnergyMeter &
        +GetEstimatedRatio() [const] std::optional&lt;double&gt;
        +GetInputs() [const] const ModuleIOInputs &
        +GetPosition() [const] frc::SwerveModulePosition
        +GetRatio() [const] double
        +GetRatioSetpoint() [const] double
        +GetShiftObjective() [const] const ShiftObjective &
        +GetState() [const] frc::SwerveModuleState
        +GetTransmission() [const] const Transmission &
        +GetTransmission() Transmission &
        +InitSendable(wpi::SendableBuilder & builder) void
        +Periodic() void
        +SetBatteryVoltage(units::volt_t voltage) void
        +SetDesiredState(frc::SwerveModuleState desiredState) void
        +SetDesiredState(frc::SwerveModuleState desiredState, double ratio) void
        +SetDriveVelocityController(std::unique_ptr&lt;DriveVelocityController&gt; controller) void
        +SetShiftObjective(const ShiftObjective & objective) void
        +Stop() void
    }
    class C_0013502678896896258321["GyroIO"]
    class C_0013502678896896258321 {
        <<abstract>>
        +~GyroIO() [default,constexpr] void
        +UpdateInputs(GyroIOInputs & inputs) void*
    }
    class C_0015882246675630018906["GaitMode"]
    class C_0015882246675630018906 {
        <<enumeration>>
        kAuto
        kSpeed
        kEfficiency
        kManual
    }
    class C_0007254125058809371275["GaitDrive"]
    class C_0007254125058809371275 {
        +GaitDrive(const GaitDriveConfig & config, std::array&lt;std::unique_ptr&lt;GaitModule&gt;,4&gt; modules, std::unique_ptr&lt;GyroIO&gt; gyro, std::unique_ptr&lt;ShiftPolicy&gt; policy) void
        +AddVisionMeasurement(const frc::Pose2d & pose, units::second_t timestamp) void
        +Drive(const frc::ChassisSpeeds & speeds, bool fieldRelative) void
        +GetActiveMode() [const] GaitMode
        +GetActiveObjective() [const] std::optional&lt;ShiftObjective&gt;
        +GetBatteryVoltage() [const] units::volt_t
        +GetChassisSpeeds() [const] frc::ChassisSpeeds
        +GetDesiredModuleStates() [const] const wpi::array&lt;frc::SwerveModuleState,4&gt; &
        +GetEnergy() [const] units::energy::foot_pound_t
        +GetGaitMode() [const] GaitMode
        +GetGyroInputs() [const] const GyroIOInputs &
        +GetHeading() [const] frc::Rotation2d
        +GetKinematics() [const] const frc::SwerveDriveKinematics&lt;4&gt; &
        +GetModule(size_t index) GaitModule &
        +GetPose() [const] frc::Pose2d
        +GetShiftPolicy() ShiftPolicy &
        +InitSendable(wpi::SendableBuilder & builder) void
        +Periodic() void
        +ResetPose(const frc::Pose2d & pose) void
        +SetGaitMode(GaitMode mode) void
        +SetManualRatio(double ratio) void
        +SetModuleStates(wpi::array&lt;frc::SwerveModuleState,4&gt; states) void
        +SetShiftPolicy(std::unique_ptr&lt;ShiftPolicy&gt; policy) void
        +Stop() void
    }
    C_0002698262088248295497 o-- C_0007055908530547151002 : -m_io
    C_0002698262088248295497 o-- C_0011852140718747551270 : -m_transmission
    C_0002698262088248295497 o-- C_0001048500855546650542 : -m_policy
    C_0002698262088248295497 o-- C_0000330374115649321907 : -m_driveVelocityController
    C_0002698262088248295497 o-- C_0014343893830429439984 : -m_energy
    C_0007254125058809371275 o-- C_0002698262088248295497 : -m_modules
    C_0007254125058809371275 o-- C_0013502678896896258321 : -m_gyro
    C_0007254125058809371275 o-- C_0001048500855546650542 : -m_policy
    C_0007254125058809371275 o-- C_0015882246675630018906 : -m_mode

%% Generated with clang-uml, version 0.6.2
%% LLVM version clang version 21.1.8
```
