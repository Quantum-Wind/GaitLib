# Transmission efficiency bench

Robot program for the efficiency test bench. It measures how much of the power going into the
transmission comes out, across ratios, speeds and loads:

- a Falcon 500 drives the transmission input (`VelocityTorqueCurrentFOC`, Phoenix Pro);
- a second Falcon 500 loads the output (`TorqueCurrentFOC`, always braking);
- a load cell on a reaction arm measures the output torque, read by a Raspberry Pi Pico that
  streams its readings to the roboRIO over USB (see [The load cell's Pico](#the-load-cells-pico));
- a servo shifts the transmission, through GaitLib's own `CVTTransmission` or
  `DiscreteTransmission` with `gaitlib::hardware` servo IO. The servo has no sensor, so the
  transmission confirms its ratio from the two Falcons' encoders
  (`ShiftFeedback::kEncoderEstimate`).

Either mechanism runs; pick it on the `Bench/Mechanism` chooser. **Fixed-ratio** runs either one
locked at `kFixedRatio` through GaitLib's `FixedTransmission`: nothing shifts and the servo isn't
used, so it can be left off the bench.

## What it measures

| Quantity | From |
|---|---|
| Input speed ω_in | input Falcon rotor velocity ÷ `kInputCoupling` |
| Input torque τ_in | input Falcon torque current × Falcon 500 FOC kT (`kMotor`) × `kInputCoupling` |
| Output speed ω_out | load Falcon rotor velocity ÷ `kOutputCoupling` |
| Output torque τ_out | (load cell reading − tare) × scale × `kArmLength` |
| Efficiency | mean(τ_out·ω_out) ÷ mean(τ_in·ω_in) over the measurement window |
| System efficiency | output power ÷ the input Falcon's electrical power (V × I) |
| Measured ratio | mean ω_in ÷ mean ω_out |
| Slip | 1 − (the ratio the transmission is set to ÷ measured ratio): the fraction of output speed lost |

**Caveats:**
- The input torque comes from the motor's torque current, so the measured efficiency includes
  the error of the Falcon's datasheet kT and the losses of any coupling between the Falcon and the
  input shaft. A second load cell on the input would remove both.
- The output power is in the load cell's sign convention: if efficiency reads negative, flip
  the sign of the forces in `kLoadCellCalibration`.
- Positive is the transmission turning forward, for both motors. The load motor brakes with a
  **negative** torque current, which is what `Bench/Motors/Load/Torque Current` shows while
  loading. When jogging the load from Phoenix Tuner, a positive current drives the output forward,
  so the arm swings off the load cell; brake with a negative one.
- Slip is measured against the ratio the transmission reports, which comes from the servo
  calibration (`CVTServoConfig()`), so it only means something once that calibration matches the
  real transmission.
- The efficiency is the ratio of mean powers, so a point that isn't at steady state (still
  accelerating) reads wrong. Check `output power std dev` in the CSV.

## Setup

1. Fill in `src/main/include/BenchConstants.h` and `src/main/cpp/BenchConstants.cpp`:
   - CAN IDs and inversions (both motors must read positive turning the transmission forward);
   - couplings, arm length, servo pulse range;
   - the CVT servo calibration (ratio at measured servo positions) or the two-speed gear
     positions;
   - `kSweepRatioCount`, how finely the sweep splits the CVT's ratio range. It's the sweep's
     only setting: the voltages and loads at each ratio are worked out from the bench's limits
     (see **Test** below).

   `kMaxLoadTorque` follows from the current limit and coupling: a directly coupled Falcon 500
   at the 60 A limit holds about 0.85 ft-lb.
2. **Power.** Each motor is capped at 60 A stator (`kCurrentLimit`) and 40 A from the supply
   (`kSupplyCurrentLimit`, the 40 A breaker it's on), so the pair stays within a 12 V, 1500 W
   (125 A) bench supply. The
   load motor brakes, so it pushes power back onto the bus, as does the input motor when it
   slows down. A power supply can't absorb that, and its overvoltage protection trips. Either
   run the bench from a charged FRC battery alone, or put the battery in **parallel** (never in
   series: that makes about 25 V, over the Talon FX's 16 V maximum) with the supply at the main
   breaker's input. In parallel, set the supply at or just below the battery's resting voltage
   (12.0–12.5 V), never above it: a supply without its own current limit would dump its full
   current into the battery to charge it. The supply needs reverse-current blocking (the ORing
   in server supplies, or an ideal-diode module) so the battery can't push current back into it.
   Charge the battery on its own charger.
3. From the repo root: `./gradlew prepareExample`. This publishes GaitLib locally and writes the
   vendordeps.
4. Here: `./gradlew deploy` (or `./gradlew simulateNative` to try it in simulation).
5. Tune the input velocity loop (`kInputKP`, `kInputKI`) on the bench so it settles well within
   `kSettleTime`.

## The load cell's Pico

```
load cell ──E+ E− A+ A−──> HX711 ──DT, SCK──> Pico ──USB cable──> roboRIO USB-A
                                   (firmware in pico/)   (LoadCellIOSerial → LoadCell)
```

A Raspberry Pi Pico 2 reads the load cell's HX711 ADC (the common green module) and streams every reading to the roboRIO
over its USB cable, which also powers it. The robot program reads it through `LoadCellIOSerial`.

### Protocol

- **Format:** one reading per line as a decimal number, `\n` or `\r\n` terminated: `123456`,
  `-4821`. The firmware sends raw HX711 counts; the bench tares and calibrates them (an
  already-scaled force would work too). Lines that aren't a single number (`# …` status lines,
  boot banners) are ignored.
- **Rate:** every HX711 conversion. The green HX711 module ties RATE to ground, so it runs at
  10 samples/s; 80 samples/s (lift the chip's pin 15 off the board and tie it to VCC) tracks
  the load ramps better. With no reading for `kLoadCellTimeout` the bench treats the cell as
  disconnected.
- **Faults:** a reading at `kLoadCellFullScale` or beyond (an HX711 pinned at 2²³ − 1 by
  saturation or a loose cell wire) also counts as disconnected. An unplugged Pico is retried
  every `kLoadCellReopenPeriod`, so it can be plugged back in without restarting the program.

### Wiring

| HX711 | Pico |
|---|---|
| VCC | 3V3(OUT), pin 36 |
| GND | GND, pin 23 |
| DT (DOUT) | GP16, pin 21 |
| SCK (PD_SCK) | GP17, pin 22 |

Power the HX711 from 3V3, not 5 V: on most boards VCC also sets DOUT's logic level, and the
Pico's GPIO aren't 5 V tolerant. Only if the board has separate VCC (analog) and VDD (digital)
pins should VCC go to VBUS (5 V, more signal) and VDD to 3V3. Other GPIO work too: change
`kDataPin`/`kClockPin` in `pico/include/Config.h`. The green module has a single VCC, so it
goes on 3V3.

### Firmware

`pico/` is a native Pico SDK (C++17) project. The CMake build downloads the SDK itself, or set
`PICO_SDK_PATH` to use an existing checkout. It needs `cmake`, `arm-none-eabi-gcc` and
`python3`. On NixOS:

```bash
cd pico
nix-shell -p cmake gcc-arm-embedded picotool python3 gnumake \
  --run "cmake -S . -B build && cmake --build build -j"
```

To flash, hold BOOTSEL while plugging the Pico in and copy `pico/build/load_cell.uf2` onto the
drive that appears, or run `picotool load -x build/load_cell.uf2 -f`.

- It builds for the bench's Pico 2 (RP2350) by default. `-DPICO_BOARD=pico` builds for an
  original Pico; a UF2 for the wrong chip doesn't run. On a Pico W the LED isn't on a GPIO, so
  it doesn't blink, but readings still flow.
- `-DLOAD_CELL_LINK=UART` sends over UART0 (GP0 TX, 115200 baud) instead of USB. Wire GP0 to
  the MXP UART RX and GND to GND, then set `kLoadCellPort = kMXP`. Don't use the onboard RS-232
  port: it runs at ±12 V.
- A watchdog reboots the Pico if its loop ever stalls for 2 s. The bench sees the gap as a
  disconnect and trips safely.

The HX711 driver's host tests don't need the SDK:

```bash
cd pico && cmake -S test -B build-host && cmake --build build-host && ctest --test-dir build-host
```

### Bring-up

1. **Wire it** as in the table above, and flash the firmware.
2. **Check it on a laptop.** Open the Pico's serial port with a monitor such as
   `picocom /dev/ttyACM0`. Numbers should stream and change when you press on the arm, and the
   LED should blink with each reading. `# HX711 not ready` once a second means a power or wiring
   fault.
3. **Check the range.** Hang the heaviest expected load. The reading must stay well inside
   ±8,388,607; if it saturates, the bench trips as disconnected.
4. **Plug it into the roboRIO.** Over `ssh admin@roboRIO-<team>-frc.local`, `ls /dev/ttyACM*`
   should list `/dev/ttyACM0`, and `cat /dev/ttyACM0` should show the stream (Ctrl-C to stop).
5. **Deploy.** `Bench/Load Cell/Connected` should be true, and `Bench/Load Cell/Raw Reading`
   should move with the arm. If it stays disconnected while `cat` works, set
   `kLoadCellPortName = "/dev/ttyACM0"` in `BenchConstants.h` and redeploy.
6. **Calibrate** as below.

If the Pico ends up on another link (I2C, CAN), write another `LoadCellIO` and construct it in
`MakeLoadCellIO()` (`Robot.cpp`). `LoadCell`'s tare, calibration and fault checks stay the same.

## Calibrating the load cell

### Calibration routine

The routine takes a reading for each weight on its own, once the reading settles, and prints the
`kLoadCellCalibration` entries to paste into the code. It runs while **disabled**, so the motors
stay off. Enabling cancels it.

1. Enter the weights you'll hang in `Bench/Calibration/Weights (lbf)`, in the order you'll hang
   them, separated by commas: `2.212` for the aluminum block, or `2.212, 4.424` for two. Don't
   list the empty arm; it's always the first point.
2. Empty the arm and set `Bench/Calibration/Start` to true. `Bench/Calibration/Status` says
   what to do next.
3. Keep your hands off until the reading has held steady for `kCalibrationSteadyTime` (3 s)
   within `kCalibrationSteadyBand`. Status then moves on to "hang ... lbf".
4. Hang each weight at the load cell's position and let go. A point is recorded once the reading
   has settled at least `kCalibrationMinStep` counts from the previous one. Hanging, swinging and
   touching never settle, so they don't count. Set `Bench/Calibration/Cancel` to give up.
5. When it's done:
   - `Bench/Calibration/Code` (and `Code (one line)`) holds the entries to paste into
     `kLoadCellCalibration` in `BenchConstants.h`. The console prints them too.
   - `Bench/Calibration/Points` shows each reading and its standard deviation.
   - `Bench/Calibration/Scale (lbf per count)` is the fitted scale.
   - The CSV is saved at `<operating directory>/bench/load-cell-calibration-<timestamp>.csv`
     (`/home/lvuser/bench/` on the roboRIO). It also has each point's fit error, which shows
     non-linearity once there are three or more points.

   The new scale and the empty-arm zero are used straight away, so `Bench/Load Cell/Force (lbf)`
   should read the last weight while it still hangs. After a restart the program goes back to
   `kLoadCellCalibration`, so paste the entries in and redeploy.

### By hand

While **disabled**, with nothing on the arm:

1. Check `Bench/Load Cell/Connected` and that `Bench/Load Cell/Raw Reading` moves when you
   press on the arm.
2. Set `Bench/Load Cell/Tare` to true. The current reading becomes zero force.
3. Hang a known weight at the load cell's position on the arm, enter it in
   `Bench/Load Cell/Known Force (lbf)`, and set `Bench/Load Cell/Calibrate` to true.
4. To keep it across restarts, add the measurements to `kLoadCellCalibration` in
   `BenchConstants.h`: the empty arm as `{0_lbf, <tare>}` and each weight as
   `{<force>, <raw reading>}`, with the readings averaged over a few seconds. Calibrate
   prints both readings. `kLoadCellScale` is the least-squares slope of force against reading
   over every point, worked out at compile time, so more weights average out noise and
   non-linearity. A table with fewer than two distinct readings doesn't compile.

Tare again before each session; a load cell's zero drifts with temperature. Tare and calibrate
do nothing (and say so) while the cell is disconnected.

## Running

- **Teleop:** runs the operating point on the dashboard: `Bench/Manual/Ratio`,
  `Bench/Manual/Input Speed (rpm)`, `Bench/Manual/Load Torque (ft-lb)`. The live reading under
  `Bench/Live/` updates every `kLiveWindow`. `Bench/Manual/Ratio` starts at 0, which requests no ratio: the
  servo isn't moved until a ratio is typed in. On the CVT, `Bench/Manual/Servo Angle (deg)` (0° at
  `kServoStartPulse` up to `kServoTravel`, 320°, at `kServoEndPulse`) sets the servo directly instead,
  while the motors run at the manual speed and load: read `Bench/Estimated Ratio` at each angle to
  fill in `CVTServoConfig()`. Negative (the default) turns it off and hands back to the ratio.
- **Test:** the efficiency sweep. The input Falcon runs open-loop on a voltage (`VoltageOut` with
  FOC), so there is no velocity loop to tune. The input speed is whatever the motor makes against
  the load, and the CSV records it.

  The ratio is the sweep's ground truth. `SweepRatios()` splits the CVT's range into
  `kSweepRatioCount` ratios (10: 7.3 down to 2.56). At each ratio, the sweep works out when it starts
  what that ratio can reach (`RangeAtRatio()`), and splits it the same number of ways:
  - **Loads:** `kSweepRatioCount` loads, evenly from max/N up to max, with no zero load (it has no
    efficiency). The max is the load Falcon's limit, or what the input Falcon can drive through the
    ratio at `kPlannedEfficiency`, whichever is lower.
  - **Voltages:** `kSweepRatioCount` voltages, evenly from lowest to highest. The highest is the
    voltage whose free speed reaches the input or output shaft limit, capped at
    `kMaxInputVoltage`. The lowest still turns the input at `kMinLoadedSpeed` under the heaviest
    load.

  All the limits have `kSweepHeadroom` applied. With N = 10 that's 1,000 points on the CVT, and
  every one is inside the limits. The console prints each ratio's range when the sweep starts. For
  a directly coupled Falcon, that's 2.3–10.6 V at 7.3 and 3.0–10.6 V at 2.56, all up to
  0.77 ft-lb. Across this range the load Falcon's limit sets the load, not the input motor. A
  two-speed gets N × N points at each gear.

  At each point it:
  1. unloads and shifts, waiting for the transmission to report engaged and the input speed to
     hold within `kSpeedTolerance` for `kSteadyTime`;
  2. ramps the load up and settles for `kSettleTime`;
  3. measures for `kMeasureTime`.

  A phase that takes longer than `kPhaseTimeout` skips the point. Each point takes about 4.5 s, so
  the full CVT sweep runs for about **75 minutes**. Shorten `kSettleTime` and `kMeasureTime`, or
  lower `kSweepRatioCount`, to make it quicker. Either motor going over `kMaxMotorTemperature`
  trips the bench and ends the sweep. Every finished row is already in the CSV, so let the motors
  cool before running the sweep again. Results go to
  `<operating directory>/bench/<mechanism>-<timestamp>.csv`, which is `/home/lvuser/bench/` on
  the roboRIO. A summary is printed when the sweep ends; disabling early prints what was finished.

- **Autonomous:** runs the routine picked on `Bench/Auto Routine`. It starts on **Do nothing**
  every boot, so enabling autonomous does nothing until a routine is picked. The spin-up check and
  single-ratio sweep switch to the fixed-ratio mechanism at `kFixedRatio`, so nothing shifts and
  the servo isn't needed. They run like a Test-mode sweep: the same phases, safety, CSV and
  printed summary.
  - **Spin-up check:** steps the input through `SpinUpSpeeds()` (300, 1500, 3000, 4500 rpm) with
    no load. It checks the input motor and its velocity loop, with or without a transmission
    coupled. Points that time out spinning up mean the loop needs tuning (`kInputKP`,
    `kInputKI`).
  - **Single-ratio sweep:** the Test-mode efficiency sweep at `kFixedRatio` alone:
    `kSweepRatioCount` voltages × `kSweepRatioCount` loads over that ratio's range.
    It's the first efficiency test for a transmission pinned at one ratio. The
    measured ratio in the results checks `kFixedRatio`.

  - **Traction limit:** finds the load each ratio and speed starts to slip at, on the mechanism
    picked on `Bench/Mechanism`. For every `SweepRatios()` × `TractionSpeeds()` point it shifts
    and spins up unloaded, settles for `kSettleTime`, and measures the no-load ratio for
    `kMeasureTime` as the reference. Then it ramps the load at `kTractionRampRate` and watches the
    slip against that reference (filtered with `kTractionRatioFilterTime`). The point ends when the
    slip stays past `kSlipThreshold` for `kSlipHoldTime` (the load where it first crossed is the
    limit), the load reaches what the motors can do, or the input can't hold its speed. The load
    ramps back off before the next point. `Bench/Traction/` shows the phase, slip and last
    result.

  - **Shift test (two-speed):** the input Falcon and the servo alone: no load motor and no load
    cell, so neither is read or commanded, and the load-cell safety check is off (input overspeed,
    stall and temperature still trip it). It always starts by sending the servo home to low gear
    (`kTwoSpeedLowGearAngle`, the servo home position: 160°, 1500 µs) with the input off for `kShiftTestHomeTime` (1.5 s). Then the
    input runs open-loop at `Bench/Shift Test/Input Voltage (V)` (default `kShiftTestVoltage`, 3 V,
    capped at `kMaxInputVoltage`) in low gear for `Bench/Shift Test/Hold Time (s)` (default
    `kShiftTestHoldTime`, 3 s, at least 1 s), upshifts, holds high gear as long, downshifts, and
    holds low gear again. Each shift is a torque cut: the input coasts while the servo turns to
    the new gear (92° back toward the start of its travel to `kTwoSpeedHighGearAngle`, 68°, or
    back to home), and after
    `Bench/Shift Test/Torque Cut (s)` (default `kShiftTestTorqueCutTime`, 0.5 s) the voltage comes
    back. With no output speed there's no rev-match or gear check. `Bench/Shift Test/Step` shows
    where it is. When it ends it prints the input's speed and current in each gear, and how long
    the input took after each shift to get back to 95% of its speed in the gear before.

  - **Servo home / Servo start (0 deg) / Servo end (320 deg):** move the servo (PWM
    `kServoChannel`) to the middle of its travel (`kServoHomePosition`, halfway between
    `kServoStartPulse` and `kServoEndPulse`), or to the start of its travel (0°,
    `kServoStartPulse`, 2500 µs: the CVT's lowest ratio, 2.56) or the end (320°,
    `kServoEndPulse`, 500 µs: its highest, 7.3). The servo holds there until disabled, with both
    motors stopped. They switch to the fixed-ratio mechanism so the routine owns the servo; the
    next teleop or test builds the mechanism picked on `Bench/Mechanism`
    again. Use them to set the servo horn and to check the CVT's travel.

  Results go to `<operating directory>/bench/spin-up-check-<timestamp>.csv`,
  `single-ratio-sweep-<timestamp>.csv` or `traction-limit-<mechanism>-<timestamp>.csv`. The
  traction CSV has the reference ratio, the slip load, the peak load, and the measured ratio, slip
  and efficiency averaged over the time the point was slipping.

### Watching it in AdvantageScope

Choose **File > Import Layout** and pick `advantagescope/TransmissionBench.json`. Then connect
to the roboRIO (**File > Connect to Robot**), or to the simulator, or open a `.wpilog` from the
roboRIO's USB stick or `/home/lvuser/logs`. Every line graph has the trip, sweep phase and shift
state underneath it.

| Tab | Shows |
|---|---|
| Speed | input and output shaft speed against the manual setpoint and the commanded speed; the sweep's input voltage and point |
| Ratio | encoder-estimated ratio, the transmission's ratio and setpoint, each point's measured ratio, and the actuator position |
| Torque & power | input and output torque against the manual load; live input and output power |
| Efficiency | live and last-sweep-point efficiency and system efficiency |
| Load cell | force, torque and raw reading; connected; the calibration status |
| Motors | both motors' stator, torque and supply currents, the load's torque current setpoint, applied and supply voltage; the drive mode |
| Motor Temperature | both motors' temperature |
| Traction | slip (traction sweep and live), the commanded load and the load cell torque; the traction phase and last outcome |

The tabs below plot the same pairs of signals as the charts in the first CVT run's report, for
reading those trends in any log:

| Tab | Shows |
|---|---|
| Slip vs load | load cell torque against the live measured ratio: the ratio climbing with load is slip |
| Efficiency vs load | load cell torque against live efficiency |
| Stick-slip | output speed against the estimated ratio: output dropouts show up as ratio spikes |
| Speed vs efficiency | input and output speed against live efficiency |
| No-load drag | both shaft speeds against input and output torque: input torque with no output torque is drag |
| Shift chatter | both shaft speeds and output torque, with the shift state underneath |

Every enabled mode stops the bench if a shaft overspeeds, the input stalls (on a voltage: below
`kStallFraction` of the speed that voltage makes unloaded), a motor goes over
`kMaxMotorTemperature`, the load cell stops reporting or reads full scale, or the transmission
faults. `Bench/Trip` shows why. Re-enable to clear it.

## Simulation

`BenchSim` couples the two simulated Falcons through the ratio the servo selects, with a known
efficiency (90%). It slips past 0.6 ft-lb at the output (`tractionTorque`), so the traction-limit
sweep has something to find. The tests in `src/test/cpp/RobotTest.cpp` run the whole program against it in
real time and check that the bench measures that efficiency back, for both mechanisms and for the
first points of a sweep. They take about a minute because Phoenix's simulation runs on wall-clock
time.
