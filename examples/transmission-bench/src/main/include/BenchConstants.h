// Copyright (c) 2026 Quantum Wind
// SPDX-License-Identifier: BSD-3-Clause

// Every hardware value of the efficiency bench. All are placeholders: fill
// them in from the bench's CAD and wiring.

#pragma once

#include <array>
#include <string_view>
#include <vector>

#include <frc/SerialPort.h>
#include <frc/system/plant/DCMotor.h>
#include <gaitlib/drive/GaitModuleConfig.h>
#include <gaitlib/hardware/CVTIOServo.h>
#include <gaitlib/hardware/DiscreteIOServo.h>
#include <gaitlib/transmission/CVTTransmission.h>
#include <gaitlib/transmission/DiscreteTransmission.h>
#include <units/angle.h>
#include <units/angular_velocity.h>
#include <units/current.h>
#include <units/force.h>
#include <units/length.h>
#include <units/temperature.h>
#include <units/time.h>
#include <units/torque.h>
#include <units/voltage.h>

#include "LoadCellCalibration.h"

/** Torque ramp rate for the load motor. */
using foot_pounds_per_second_t = units::unit_t<units::compound_unit<
    units::torque::foot_pounds, units::inverse<units::seconds>>>;

/**
 * Which transmission is on the bench. kFixed is either one locked at
 * bench::kFixedRatio: nothing shifts and the servo isn't used.
 */
enum class Mechanism { kCVT, kTwoSpeed, kFixed };

/** Short name of a Mechanism, for telemetry and the results file. */
std::string_view MechanismName(Mechanism mechanism);

namespace bench {

// --- CAN and roboRIO wiring ---

/** Falcon 500 driving the transmission input. */
inline constexpr int kInputMotorId = 1;
/** Falcon 500 loading the transmission output. */
inline constexpr int kLoadMotorId = 2;
/** CAN bus both motors are on ("" is the roboRIO's bus). */
inline constexpr std::string_view kCanBus = "";
/** PWM channel of the shifting servo. */
inline constexpr int kServoChannel = 0;
/**
 * Serial port the load cell's Pico is on: kUSB1 for its USB cable, or
 * kOnboard/kMXP if its UART is wired to the roboRIO's. USB1 and USB2 follow
 * the order devices enumerate in, not which socket is used.
 */
inline constexpr frc::SerialPort::Port kLoadCellPort = frc::SerialPort::kUSB1;
/**
 * Device path to open instead of detecting kLoadCellPort's, if detection
 * doesn't find the Pico: "/dev/ttyACM0" (check with `ls /dev/ttyACM*` on the
 * roboRIO). Empty detects it.
 */
inline constexpr std::string_view kLoadCellPortName = "";
/** UART baud rate; must match the Pico's firmware (unused over USB). */
inline constexpr int kLoadCellBaudRate = 115200;

// --- Motor setup ---

/**
 * Both motors, under FOC (TorqueCurrentFOC and VelocityTorqueCurrentFOC).
 * Its Kt converts torque current to torque.
 */
inline constexpr frc::DCMotor kMotor = frc::DCMotor::Falcon500FOC(1);

/** Inversions so that both motors read positive turning the transmission forward. */
inline constexpr bool kInputInverted = false;
inline constexpr bool kLoadInverted = true;
/** Stator and torque-current limit on each motor. */
inline constexpr units::ampere_t kCurrentLimit = 60_A;
/**
 * Most current each motor draws from the supply: the 40 A breaker each one is
 * on. Two of them stay within a 12 V, 1500 W (125 A) bench supply.
 */
inline constexpr units::ampere_t kSupplyCurrentLimit = 40_A;
/** Input velocity loop (VelocityTorqueCurrentFOC): amps per rotor rotation/s. */
inline constexpr double kInputKP = 10.0;
/** Input velocity loop: amps per rotor rotation of accumulated error. */
inline constexpr double kInputKI = 10.0;

// --- Mechanical layout ---

/**
 * Fixed reductions between each motor and the transmission shaft it turns
 * (motor rotations per shaft rotation); 1 for a direct coupling.
 */
inline constexpr double kInputCoupling = 1.0;
inline constexpr double kOutputCoupling = 1.0;

/**
 * Below this transmission output speed the ratio isn't estimated from the
 * encoders (it would be noise over noise).
 */
inline constexpr units::revolutions_per_minute_t kMinRatioEstimationSpeed =
    60_rpm;

// --- Load cell ---

/**
 * Lever arm from the output shaft axis to the load cell, so torque =
 * force * arm.
 */
inline constexpr units::inch_t kArmLength = 4_in;
/**
 * Known forces hung at the load cell on the arm, and the raw reading the Pico
 * sent with each (averaged over several seconds). Include the empty arm as
 * 0 lbf. Forces are positive in the direction the load pulls the arm. Add a
 * point per weight; see "Calibrating the load cell" in the README.
 *
 * Measured 2026-11-30, 10 s averages, with the empty arm before and after the
 * block: the zero drifted ~1,000 counts while the Pico warmed up, and keeping
 * both lets the fit average it out. Fit: -3.756e-5 lbf per count, 5.7% below
 * 2026-11-29's. The block is 6061 aluminum,
 * 127.89 x 75.5 x 38.49 mm: 371.65 cm^3 at 2.70 g/cm^3 = 1003.4 g = 2.212 lbf.
 */
inline constexpr std::array kLoadCellCalibration{
    LoadCellCalibrationPoint{0_lbf, 309182.7},      // empty arm
    LoadCellCalibrationPoint{2.212_lbf, 249787.1},  // aluminum block
    LoadCellCalibrationPoint{0_lbf, 308153.2},      // empty arm, block removed
};
/**
 * Force per raw count the Pico sends, fitted to kLoadCellCalibration. The
 * dashboard's Calibrate overrides it until the program restarts.
 */
inline constexpr pounds_per_count_t kLoadCellScale =
    FitLoadCellScale(kLoadCellCalibration);

// The dashboard calibration routine (Bench/Calibration/..., see README).

/** Weights it asks for by default, in lbf after the empty arm. */
inline constexpr std::string_view kCalibrationWeights = "2.212";
/**
 * A point is recorded once the reading has stayed inside
 * kCalibrationSteadyBand for kCalibrationSteadyTime: 30 readings at 10 Hz.
 */
inline constexpr units::second_t kCalibrationSteadyTime = 3_s;
/**
 * Spread (max - min, counts) a settled reading stays inside. The noise is
 * about 45 counts RMS, so its spread over 30 readings is about 200; a
 * swinging weight is thousands.
 */
inline constexpr double kCalibrationSteadyBand = 400.0;
/**
 * Smallest change (counts) from the last point that counts as the next
 * weight: about 0.08 lbf here, so a weight that hasn't been hung yet (or a
 * light touch) isn't mistaken for one. The 2.212 lbf block moves the
 * reading about 55,500.
 */
inline constexpr double kCalibrationMinStep = 2000.0;
/**
 * A raw reading at or beyond this magnitude is a fault: a 24-bit load cell
 * ADC (such as an HX711) pins at its full scale of 2^23 - 1 when saturated or
 * when a cell wire comes off. Raise it if the firmware sends something else.
 */
inline constexpr double kLoadCellFullScale = 8388607.0;
/**
 * Without a reading from the Pico for this long, the load cell counts as
 * disconnected. Longer than the slowest sample period (an HX711 at 10 Hz).
 */
inline constexpr units::second_t kLoadCellTimeout = 0.3_s;
/** How often to retry opening the Pico's port while it's unplugged. */
inline constexpr units::second_t kLoadCellReopenPeriod = 1_s;

// --- Safety ---

/** Fastest either transmission shaft may turn before the bench aborts. */
inline constexpr units::revolutions_per_minute_t kMaxShaftSpeed = 6000_rpm;
/**
 * Highest load torque on the transmission output: what the load motor makes
 * at the current limit, through its coupling (about 0.85 ft-lb direct).
 */
inline constexpr units::torque::foot_pound_t kMaxLoadTorque =
    kCurrentLimit * kMotor.Kt * kOutputCoupling;
/**
 * Most torque the input motor puts into the transmission input shaft at the
 * current limit, through its coupling.
 */
inline constexpr units::torque::foot_pound_t kMaxInputTorque =
    kCurrentLimit * kMotor.Kt * kInputCoupling;
/** How fast the load torque ramps. */
inline constexpr foot_pounds_per_second_t kLoadRampRate{2.0};
/**
 * The input counts as stalled below this fraction of its setpoint, for
 * kStallTime.
 */
inline constexpr double kStallFraction = 0.2;
inline constexpr units::second_t kStallTime = 0.5_s;
/**
 * Either motor hotter than this ends the run. A full sweep loads the motors
 * for over an hour; Falcons cut their own output well above this.
 */
inline constexpr units::fahrenheit_t kMaxMotorTemperature = 175_degF;

// --- Shifting servo ---

/**
 * Pulse widths at the start (position 0, 0 deg) and end (position 1,
 * kServoTravel) of the Swyft servo's travel. Its 500-2500 us range runs
 * backwards on the bench: 2500 us is the start, where the CVT's lowest ratio
 * is (CVTServoConfig()).
 */
inline constexpr units::microsecond_t kServoStartPulse = 2500_us;
inline constexpr units::microsecond_t kServoEndPulse = 500_us;
/** How far the servo turns from its start to its end. */
inline constexpr units::degree_t kServoTravel = 320_deg;

/**
 * Where the Servo home routine puts the servo: the middle of its travel,
 * halfway between kServoStartPulse and kServoEndPulse (1500 us).
 */
inline constexpr double kServoHomePosition = 0.5;

/** The servo, without a position sensor. */
gaitlib::hardware::ServoConfig Servo();

/**
 * Ratio the transmission is locked at for Mechanism::kFixed and the
 * autonomous routines (input speed / output speed). Set it to the ratio the
 * transmission is pinned at; the results' measured ratio checks it.
 */
inline constexpr double kFixedRatio = 1.0;

/** CVT ratio range, and the servo calibration across it. */
gaitlib::CVTTransmissionConfig CVTConfig();
gaitlib::hardware::CVTIOServoConfig CVTServoConfig();
/**
 * CVT ratio at servo `position` (0..1, clamped): CVTServoConfig()'s
 * calibration, linear between its points, as the servo IO maps it.
 */
double CVTRatioAtServoPosition(double position);

/**
 * Servo angle (from the start of the travel, 0 deg at kServoStartPulse) of
 * the two-speed's low gear: the servo home position, mid-travel (160 deg,
 * 1500 us).
 */
inline constexpr units::degree_t kTwoSpeedLowGearAngle =
    kServoHomePosition * kServoTravel;
/**
 * How far the servo turns from low gear back toward the start of its travel
 * to shift into high gear, and back again to shift down.
 */
inline constexpr units::degree_t kTwoSpeedShiftTravel = 92_deg;
/** Servo angle of high gear: 68 deg, about 2075 us. */
inline constexpr units::degree_t kTwoSpeedHighGearAngle =
    kTwoSpeedLowGearAngle - kTwoSpeedShiftTravel;

/** Two-speed gears, and the servo position of each. */
gaitlib::DiscreteTransmissionConfig TwoSpeedConfig();
gaitlib::hardware::DiscreteIOServoConfig TwoSpeedServoConfig();

/**
 * Module config used only for gaitlib::EstimateRatio(): the input coupling is
 * the "fixed reduction" before the transmission.
 */
gaitlib::GaitModuleConfig EstimationConfig();

// --- Sweep ---

/**
 * How finely the sweep splits the CVT's ratio range, and so how many voltages
 * and loads it visits at each ratio: kSweepRatioCount^3 points on the CVT.
 * The voltage and load ranges aren't set here: they're worked out per ratio
 * from the limits below (RangeAtRatio()).
 */
inline constexpr int kSweepRatioCount = 10;

/**
 * Ratios the sweep visits for `mechanism`: kSweepRatioCount spread evenly
 * across the CVT's range, every gear, or the fixed ratio.
 */
std::vector<double> SweepRatios(Mechanism mechanism);

/**
 * Input speeds the spin-up check steps through, with no load: a check of the
 * input motor and its velocity loop, with or without a transmission coupled.
 */
std::vector<units::revolutions_per_minute_t> SpinUpSpeeds();

/**
 * The sweep skips points that would need more than this fraction of a speed
 * or torque limit, leaving room for overshoot and friction.
 */
inline constexpr double kSweepHeadroom = 0.9;
/**
 * Efficiency assumed when working out the input torque a sweep point needs.
 * Kept low, so a lossy transmission still doesn't stall the input.
 */
inline constexpr double kPlannedEfficiency = 0.8;
/**
 * Most voltage the sweep drives the input with: under the 12 V supply, with
 * room for it to sag under load.
 */
inline constexpr units::volt_t kMaxInputVoltage = 11_V;
/**
 * Slowest the input may turn under the heaviest load at a sweep voltage. It
 * sets each ratio's lowest voltage, and keeps the output well above
 * kMinRatioEstimationSpeed (137 rpm at the CVT's 7.3) and the input well
 * clear of a stall.
 */
inline constexpr units::revolutions_per_minute_t kMinLoadedSpeed = 1000_rpm;
/**
 * With the input on a voltage, it counts as up to speed once its speed has
 * stayed within kSpeedTolerance this long.
 */
inline constexpr units::second_t kSteadyTime = 0.3_s;

/** Time at a point, with the load applied, before measuring. */
inline constexpr units::second_t kSettleTime = 1.5_s;
/** Measurement window at each point. */
inline constexpr units::second_t kMeasureTime = 2_s;
/** Longest a shift, spin-up, or load ramp may take before the point is skipped. */
inline constexpr units::second_t kPhaseTimeout = 5_s;
/** Input speed within this of its setpoint counts as up to speed. */
inline constexpr units::revolutions_per_minute_t kSpeedTolerance = 50_rpm;

/** Window of the live efficiency reading in teleop. */
inline constexpr units::second_t kLiveWindow = 1_s;

// --- Traction-limit sweep (autonomous) ---

/**
 * Input speeds the traction-limit sweep visits at each SweepRatios() ratio.
 * The first manual run (2026-12-01) went up to about 1,200 rpm.
 */
std::vector<units::revolutions_per_minute_t> TractionSpeeds();
/**
 * Slip that counts as the transmission giving way: the output turning 10%
 * slower than the no-load ratio says. On 2026-12-01 the CVT reached about 35%
 * at 0.25 ft-lb.
 */
inline constexpr double kSlipThreshold = 0.10;
/** Slip has to stay past kSlipThreshold this long. */
inline constexpr units::second_t kSlipHoldTime = 0.5_s;
/**
 * How fast the load ramps while looking for the slip: slow, so the load at
 * the crossing is close to the limit.
 */
inline constexpr foot_pounds_per_second_t kTractionRampRate{0.05};
/**
 * Time constant of the filter on the measured ratio while ramping. The output
 * speed ripples by 50-100 rpm at a steady input, so slip read from a single
 * loop is noise.
 */
inline constexpr units::second_t kTractionRatioFilterTime = 0.25_s;

// --- Shift test (autonomous) ---

/**
 * Defaults for the two-speed shift test, overridden from the dashboard
 * (Bench/Shift Test/...): the open-loop input voltage (the input motor alone,
 * with no load motor or load cell), and the time in each gear (before the
 * upshift, between the shifts, and after the downshift).
 */
inline constexpr units::volt_t kShiftTestVoltage = 3_V;
inline constexpr units::second_t kShiftTestHoldTime = 3_s;
/** Shortest hold the test accepts. */
inline constexpr units::second_t kShiftTestMinHoldTime = 1_s;
/**
 * Default torque cut for each shift: the input coasts while the servo turns
 * the 92 deg to the new gear, then the voltage comes back. Long enough for
 * the servo to get there; the dashboard overrides it.
 */
inline constexpr units::second_t kShiftTestTorqueCutTime = 0.5_s;
/**
 * At the start, the servo goes home (low gear, kTwoSpeedLowGearAngle) with
 * the input off for this long, so the test always starts from there wherever
 * the servo was left. Long enough for it to come back from anywhere in its
 * travel.
 */
inline constexpr units::second_t kShiftTestHomeTime = 1.5_s;

}  // namespace bench
