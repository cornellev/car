#ifndef CONFIG_H
#define CONFIG_H

// =========================================================================
// CALIBRATION - measure these on the vehicle
// =========================================================================
// Procedure (see README "Calibration"), with the Pi's calibrate.py:
//   Steering: `calibrate.py steering` on the calibration firmware. Point the
//      wheels straight, let it engage the clutch, then jog to the furthest
//      point to allow on each side; it prints the straight-ahead voltage and
//      the limits relative to it. Then set STEER_CALIBRATED to 1.
//   Brake: nothing to measure. The vehicle firmware calibrates it itself on
//      every power-up (BRAKE_AUTOCAL_* below).
//   With STEPPER_MAX_HZ lowered (e.g. 300), command small moves and check each
//   axis heads toward its target; if not, flip its *_STEP_SIGN.
// Voltages are at the RP2040 ADC pin and must stay below 3.3 V.

// While 0, the steering stepper never moves (its clutch still engages and
// holds), so the placeholder values below cannot drive it into a stop. Throttle
// is held at zero until it is 1 and the brake has calibrated itself.
#define STEER_CALIBRATED        1u   // calibrated 2026-10-03

// Steering: every build takes the wheels as straight ahead when the clutches
// engage (STEER_AUTO_ZERO, below), so point them straight before the first
// command. The sensor is on the motor side of the clutch and its voltage
// shifts when the clutch re-engages, so a fixed straight-ahead voltage didn't
// hold (2026-11-07: straight wheels read +62 deg). STEER_SENSOR_V_CENTER is
// what `calibrate.py steering` recorded, kept for reference only; the limits
// and scale below are relative to straight ahead and still apply. Positive
// angle is a left turn.
#define STEER_SENSOR_V_CENTER   1.217f   // reference only (not used as 0 deg)
// Steering window (2026-11-09): the sensor may read at most this many volts
// either side of its straight-ahead reading. Replaces the old +/-65 deg limits
// (+/-0.436 V). The firmware still works in "degrees" internally, which are
// just volts divided by STEER_SENSOR_V_PER_DEG, so the angle limits follow.
#define STEER_LIMIT_V           0.7f
#define STEER_V_PER_DEG_ABS     ((STEER_SENSOR_V_PER_DEG) < 0.0f ? -(STEER_SENSOR_V_PER_DEG) : (STEER_SENSOR_V_PER_DEG))
#define STEER_ANGLE_MAX_DEG     (STEER_LIMIT_V / STEER_V_PER_DEG_ABS)   // left limit, about 104 "deg"
#define STEER_ANGLE_MIN_DEG     (-STEER_ANGLE_MAX_DEG)                  // right limit
// The sensor is absolute: turned far enough, its reading wraps around through
// the dead band at the ends of its range (below STEER_SENSOR_FAULT_V_MIN or
// above STEER_SENSOR_FAULT_V_MAX, read as a disconnected sensor). So steering
// is only zeroed when the whole window stays inside the valid range (no
// extra margin, at the user's request 2026-11-09): straight ahead must read
// between STEER_ZERO_V_MIN and STEER_ZERO_V_MAX (0.8..2.5 V).
// Otherwise it stays unzeroed (held, throttle blocked) until the motor-side
// reading is moved into range with the clutch released (bench firmware).
#define STEER_WRAP_MARGIN_V     0.0f
#define STEER_ZERO_V_MIN        (STEER_SENSOR_FAULT_V_MIN + STEER_LIMIT_V + STEER_WRAP_MARGIN_V)
#define STEER_ZERO_V_MAX        (STEER_SENSOR_FAULT_V_MAX - STEER_LIMIT_V - STEER_WRAP_MARGIN_V)
// Signed: volts per degree of left turn. Size from the 2026-10-03 calibration
// (0.873 V over 130 deg). Negative since 2026-11-09: on the bench the
// reading rose while the wheels turned right.
#define STEER_SENSOR_V_PER_DEG  (-0.006715f)
// 0 deg is the first reading after each clutch engage that stays within
// STEER_ZERO_STEADY_V (about 3 deg) for STEER_ZERO_SETTLE_US. Until then the
// steering counts as uncalibrated: held, throttle blocked. In the vehicle
// firmware the clutches engage once (first command), so it zeroes once per
// power-up; the bench and calibration builds re-zero on every engage.
#define STEER_ZERO_SETTLE_US    500000u
#define STEER_ZERO_STEADY_V     0.02f
// Steering trim messages (the Pi's D-pad) shift that zero to correct an
// eyeballed straight ahead; the limits move with it. Their total is capped
// here and cleared on each re-zero (vehicle firmware: on reset).
#define STEER_TRIM_MAX_DEG      10.0f

// Brake (hydraulic pressure sensor on GPIO27). No fixed voltages: 0% is the
// rest reading, the brake sensor averaged (BRAKE_HWM_AVERAGE_SAMPLES) while
// the clutches are still released at power-up, latched when they engage.
// 100% is set by the vehicle firmware's auto-calibration, which runs once
// the clutches engage on the first command, with throttle blocked until it
// is done: the brake pushes at BRAKE_AUTOCAL_STEPS_PER_S until the
// high-watermark filter below trips, and the averaged reading there becomes
// 100%. It also records the bite point, where the reading first rose
// BRAKE_AUTOCAL_BITE_RISE_V above rest (the end of the pedal's free travel).
// It then steps back to just short of the bite point (or, if commands have
// stopped by then, stays applied for the failsafe) and normal control
// begins; from then on releasing stops there at the latest. It fails, and the brake stays uncalibrated with throttle blocked
// until reset, if the rest reading wasn't valid when the clutches engaged,
// if 100% comes out less than BRAKE_AUTOCAL_MIN_SPAN_V above rest (status
// bit 9, no progress), or if the push reaches BRAKE_PUSH_MAX_STEPS first
// (status bit 8, overtravel). The pedal must be at rest and nobody pressing
// it at power-up. The bench and calibration builds don't run it: they
// report the brake as 0% and uncalibrated, and the bench build's filter uses
// the rest reading from the last time its clutches were released.
// TEMPORARY hard pressure limit: in every build that drives the brake
// (vehicle, bench, failsafe, auto-calibration), the brake never pushes while
// the sensor reads at or above this; releasing still works, and nothing
// latches. The auto-calibration takes reaching it as the end of its push,
// so 100% is this voltage, and skips the BRAKE_AUTOCAL_MIN_SPAN_V check
// (it still needs the bite point found on the way). To remove it, set it to
// BRAKE_SENSOR_FAULT_V_MAX.
#define BRAKE_SENSOR_V_HARD_MAX     0.43f    // TEMPORARY; lowered from 0.53 on 2026-11-09
// The highest the brake is ever commanded to: 100% (normal commands and the
// failsafe alike). Kept below BRAKE_SENSOR_V_HARD_MAX so the controller
// settles before the hard limit has to stop it. The auto-calibration (when
// on) never sets 100% above this either.
#define BRAKE_FULL_V                0.42f    // set 2026-11-09 (was 0.52)
// Over-pressure latch: a reading at or above this while the brake is being
// stepped latches a brake overtravel fault (bit 8): no more pushing until
// reset, though the brake still releases when commanded (any brake fault). Replaces the old 5%-past-100%
// margin. Only reachable by overshooting the hard limit above.
#define BRAKE_LATCH_V               0.46f    // set 2026-11-09 (was 0.56)
// 0 (for now, 2026-11-07): no calibration push. When the clutches engage,
// 0% is the rest reading and 100% is BRAKE_FULL_V, and normal
// control starts at once (if the rest average hasn't filled yet, it waits for
// it, up to 100 ms of valid readings). It fails (brake held, throttle blocked
// until reset) if BRAKE_FULL_V is less than BRAKE_FIXED_MIN_SPAN_V above
// rest (bit 9). The release floor is where the
// clutches engaged. 1 restores the push described above.
#define BRAKE_AUTOCAL_PUSH_ENABLED  0
// Brake travel calibration (2026-11-09; only while the push above is off).
// When the clutches engage, the brake pushes at BRAKE_CAL_PUSH_STEPS_PER_S
// until the averaged pressure reaches BRAKE_FULL_V (the hard limit still
// stops any push), and records that step count. The release floor (0%,
// fully released) is BRAKE_CAL_FLOOR_BELOW_FULL_STEPS below it, never below
// where the clutches engaged: the pedal springs back to a different place
// whenever the clutch releases, but the travel from the bite to full is
// about the same each time (3,100 to 3,900 steps measured), so the floor
// sits just short of the bite. It then releases to the floor at
// BRAKE_CAL_RELEASE_STEPS_PER_S and normal control starts. Throttle stays
// blocked until it's done; it fails (bit 8, brake held, throttle blocked
// until reset) if the push cap is reached first. The vehicle must be safe
// to brake hard at the first command.
#define BRAKE_TRAVEL_CAL_ENABLED          1
#define BRAKE_CAL_PUSH_STEPS_PER_S        1500.0f  // [TUNE] the average lags about 50 ms
#define BRAKE_CAL_RELEASE_STEPS_PER_S     2000.0f  // [TUNE]
#define BRAKE_CAL_FLOOR_BELOW_FULL_STEPS  7000.0f  // [TUNE] 2026-11-09: 6000-6500 frees the wheels; 5500 and below dragged
#define BRAKE_FIXED_MIN_SPAN_V      0.02f    // 2026-11-09: was 0.05; rest ~0.372 V is only 0.048 V below BRAKE_FULL_V
#define BRAKE_AUTOCAL_STEPS_PER_S   500.0f   // [TUNE]
#define BRAKE_AUTOCAL_BITE_RISE_V   0.02f    // [TUNE] above the sensor noise
// The release floor sits this many steps short of the bite point, so the
// brake can fully release (the 0% soft limit stops it there) and the floor
// only keeps it from drifting back into the free travel.
#define BRAKE_AUTOCAL_BITE_BACKOFF_STEPS 48.0f  // [TUNE] 2% of BRAKE_TRAVEL_DEG at 60 deg
#define BRAKE_AUTOCAL_MIN_SPAN_V    0.3f     // [TUNE] released to full read about 1 V on 2026-10-03
// Stepper output-shaft rotation from released to the furthest the pedal may
// ever be pushed (after the gearbox). It sizes the no-progress check below and
// the push cap: in the vehicle and bench builds the brake never pushes more
// than BRAKE_PUSH_MAX_STEPS beyond where it was when the clutches engaged.
// That is the only thing stopping it if the sensor sticks below the filter's
// active level, so keep it short of the pedal's mechanical stop. The vehicle
// firmware latches an overtravel fault there; the bench build just stops
// pushing.
#define BRAKE_TRAVEL_DEG        60.0f    // [CALIBRATE]

// Brake high-watermark filter, in every build that drives the brake (vehicle
// and bench, open or closed loop, failsafe ramp and auto-calibration
// included). Once the average of the last BRAKE_HWM_AVERAGE_SAMPLES brake
// readings (one per brake loop, 100 Hz) is BRAKE_HWM_ACTIVE_RISE_V or more
// above the rest reading, each push toward applied must keep setting new
// highs: if that average hasn't beaten its running peak by at least
// BRAKE_HWM_MIN_RISE_V for BRAKE_HWM_WINDOW_US and BRAKE_HWM_WINDOW_STEPS
// pushed (both), the motor stops pushing further. The step count keeps a slow
// approach to a target (small step rates, slow rise) from reading as a stall;
// the time keeps the averaging lag from tripping a fast push. It can still
// release; stepping toward released, the pressure falling below the active
// level, or the failsafe starting re-arms it. Pausing (no push) before it
// trips starts a fresh window on the next push. Readings outside the sensor
// fault window don't count (the filter is off until they recover), and it is
// off with no rest reading.
// 0 (for now, 2026-11-07): the filter never stops a push; the hard limit,
// the soft limit at 100% and the push cap still do.
#define BRAKE_HWM_ENABLED           0
#define BRAKE_HWM_ACTIVE_RISE_V     0.1f     // [TUNE]
#define BRAKE_HWM_WINDOW_US         100000u  // [TUNE]
#define BRAKE_HWM_WINDOW_STEPS      48.0f    // [TUNE] 2% of BRAKE_TRAVEL_DEG at 60 deg
#define BRAKE_HWM_AVERAGE_SAMPLES   10u      // [TUNE] 10 = the last 100 ms
#define BRAKE_HWM_MIN_RISE_V        0.005f   // [TUNE] above the averaged noise (ADC step 0.8 mV)

// Each axis assumes a positive step rate raises its reading (angle, percent).
// If an axis moves away from its target, set its sign to -1.0f.
#define STEER_STEP_SIGN         (-1.0f)  // flipped 2026-11-09 with STEER_SENSOR_V_PER_DEG: a positive rate raised the reading but turned the wheels right
#define BRAKE_STEP_SIGN         (-1.0f)  // flipped 2026-11-07: bench right stick up lowered the pressure

// Drivetrain between stepper and wheel/pedal.
#define STEPPER_FULL_STEPS_REV  200u     // [VERIFY] motor nameplate value
#define STEPPER_MICROSTEPS      8u       // [VERIFY] DM542T DIP-switch setting
#define STEER_GEAR_RATIO        4.0f     // measured 2026-11-07 on the bench: 17.8 steps per sensor degree (4.44 at 1.0); motor turns per steering-wheel turn
#define BRAKE_GEAR_RATIO        9.0f     // [VERIFY] motor turns per pedal-shaft turn

// Bench build only (andre_rp2040_controller_bench.uf2 sets BENCH_MODE=1): throttle
// follows the command with only the brake interlock and the comms timeout
// left, and steering and brake run open loop (stick deflection -> step rate, up
// to BENCH_*_MAX_STEPS_PER_S, no sensor or travel limits). For multimeter and
// motor checks with the wheels off the ground and the steering and brake
// motors uncoupled. Never flash it for driving.
#ifndef BENCH_MODE
#define BENCH_MODE              0
#endif
// Calibration build only (andre_rp2040_controller_calibrate.uf2 sets
// CALIBRATE_MODE=1), for the Pi's calibrate.py: throttle is always off, the
// brake is never driven, the clutches engage only when a clutch message asks,
// and steering runs open loop (commanded angle -> step rate, up to
// CALIBRATE_STEER_MAX_STEPS_PER_S, no sensor or travel limits) so its limits
// can be measured. Never flash it for driving.
#ifndef CALIBRATE_MODE
#define CALIBRATE_MODE          0
#endif
#if BENCH_MODE && CALIBRATE_MODE
#error "BENCH_MODE and CALIBRATE_MODE are separate builds"
#endif
// Gamepad build only (andre_rp2040_controller_gamepad.uf2 sets GAMEPAD_MODE=1
// and BENCH_MODE=1): the bench firmware, driven by whatever is plugged into
// J11 (src/usb_port.c). The Pi gets the usual CDC link, telemetry and
// 1200-baud reset; a wired DualShock 4 or DualSense (src/gamepad.c) drives it
// with no Pi, the mapping in src/gamepad_control.c standing in for teleop.py.
// Same bench rules: never flash it for driving.
#ifndef GAMEPAD_MODE
#define GAMEPAD_MODE            0
#endif
#if GAMEPAD_MODE && !BENCH_MODE
#error "GAMEPAD_MODE always runs the bench firmware (set BENCH_MODE=1 too)"
#endif
// Reported in telemetry so the Pi can tell the builds apart.
#define FIRMWARE_BUILD          (GAMEPAD_MODE ? 3u : BENCH_MODE ? 1u : CALIBRATE_MODE ? 2u : 0u)
// Bench steering: the step rate scales with the commanded angle (stick
// deflection), from 0 at center to this at full travel, in that direction.
// 1600 steps/rev at 8x microstepping, so 500 steps/s = 0.31 rev/s.
#define BENCH_STEER_MAX_STEPS_PER_S 2000.0f
// Bench brake: the command's brake field is signed (-100..+100 %, the right
// stick) and sets the step rate the same way, + toward applied, - toward
// released, 0 stopped. Commands stopping stop it too (no failsafe ramp).
#define BENCH_BRAKE_MAX_STEPS_PER_S 2000.0f
// Calibration steering jog at full command: 500 steps/s = about 112 deg/s.
#define CALIBRATE_STEER_MAX_STEPS_PER_S 500.0f
#define OPEN_LOOP_STEER_MAX_STEPS_PER_S \
    (BENCH_MODE ? BENCH_STEER_MAX_STEPS_PER_S : CALIBRATE_STEER_MAX_STEPS_PER_S)
// Steering auto-zero on each clutch engage (STEER_ZERO_*), in every build.
#define STEER_AUTO_ZERO         1

// =========================================================================
// PINS
// =========================================================================

#define PIN_LED                 25u

// RC-filtered analog speed command. GPIO2 and GPIO3 share a PWM slice.
#define PIN_PWM_BACK_LEFT       2u
#define PIN_PWM_BACK_RIGHT      3u

// Clutch solenoids- not mentioned in email but are on circuit sheet
// Driven through low-side MOSFETs: GPIO high engages. The clutches are what
// hold the steering wheel and brake pedal; released, the wheel turns freely
// and the brake decompresses. Released at power-up; engaged from the first
// valid command until reset.
#define PIN_CLUTCH_STEER        4u
#define PIN_CLUTCH_BRAKE        5u
#define CLUTCH_ENGAGED_LEVEL    1u

//RPM sensors
#define PIN_RPM_FRONT_LEFT      6u
#define PIN_RPM_FRONT_RIGHT     7u
#define PIN_RPM_BACK_RIGHT      8u
#define PIN_RPM_BACK_LEFT       9u

//steppers
#define PIN_STEER_PULSE         10u
#define PIN_STEER_DIR           11u
#define PIN_STEER_ENABLE        12u
#define PIN_BRAKE_PULSE         13u
#define PIN_BRAKE_DIR           14u
#define PIN_BRAKE_ENABLE        15u
//sensors
#define PIN_ADC_BRAKE           27u  // per board schematic
#define PIN_ADC_STEER           28u  // per board schematic
#define ADC_CH_BRAKE            1u   // GPIO27 = ADC1
#define ADC_CH_STEER            2u   // GPIO28 = ADC2

// =========================================================================
// STEPPERS
// =========================================================================

#define STEPPER_COUNT           2u
#define STEPPER_STEPS_PER_REV   (STEPPER_FULL_STEPS_REV * STEPPER_MICROSTEPS)
#define STEER_STEPS_PER_DEG     (((float)STEPPER_STEPS_PER_REV * STEER_GEAR_RATIO) / 360.0f)
#define BRAKE_STEPS_PER_DEG     (((float)STEPPER_STEPS_PER_REV * BRAKE_GEAR_RATIO) / 360.0f)
#define BRAKE_STEPS_PER_PERCENT (BRAKE_STEPS_PER_DEG * BRAKE_TRAVEL_DEG / 100.0f)
// Push cap, in motor steps as issued (the telemetry brake step count), past
// where the clutches engaged. Set 2026-11-09 from measurements: 0.42 V took
// about 7,100 steps in one run, and an earlier run only reached 0.394 V at
// 14,011 steps (about 21,000 projected for 0.42 V). The cap only matters if
// the pressure sensor fails; at STEPPER_MAX_HZ it takes about 15 s to reach.
#define BRAKE_PUSH_MAX_STEPS    30000.0f
#define BRAKE_PUSH_CAP_ENABLED  1

// Full brake travel takes BRAKE_STEPS_PER_DEG * BRAKE_TRAVEL_DEG steps; keep
// that at or below STEPPER_MAX_HZ * BRAKE_FAILSAFE_RAMP_US / 1e6 or the
// failsafe ramp takes longer than configured.
#define STEPPER_MAX_HZ          2000u   // [TUNE]
// Steering's own cap (2026-11-09): the return to center was limited by
// STEPPER_MAX_HZ (about 112 deg/s). The brake keeps STEPPER_MAX_HZ.
#define STEER_MAX_HZ            4000u   // [TUNE]
// The pulse-rate clamp in hal.c: the fastest either axis may be driven
// (steering at STEER_MAX_HZ; the bench build's open-loop tests may go faster).
#define BENCH_MAX_STEPS_PER_S \
    (BENCH_STEER_MAX_STEPS_PER_S > BENCH_BRAKE_MAX_STEPS_PER_S \
        ? BENCH_STEER_MAX_STEPS_PER_S : BENCH_BRAKE_MAX_STEPS_PER_S)
#define STEPPER_CLOSED_LOOP_MAX_HZ \
    (STEER_MAX_HZ > STEPPER_MAX_HZ ? (float)STEER_MAX_HZ : (float)STEPPER_MAX_HZ)
#define STEPPER_RATE_LIMIT_HZ \
    ((BENCH_MODE && BENCH_MAX_STEPS_PER_S > STEPPER_CLOSED_LOOP_MAX_HZ) \
        ? BENCH_MAX_STEPS_PER_S : STEPPER_CLOSED_LOOP_MAX_HZ)
// Rates below this stop the axis. The step PWM can't go slower than
// clk_sys / (255 * 65536) = 7.5 Hz at 125 MHz, so lower rates would step
// faster than commanded (and than the no-progress check counts).
#define STEPPER_MIN_HZ          8u
#define STEPPER_PULSE_WIDTH_US  5u      // DM542T-compatible conservative pulse
#define STEPPER_DIR_SETUP_US    10u
// DM542T inputs are optocouplers. Wired common-anode: PUL+/DIR+/ENA+ tie to
// +5 V and PUL-/DIR-/ENA- are driven by U7 (SN74AHCT244, non-inverting, 5 V)
// from GPIO10-15, so an opto conducts while its GPIO is LOW. Set to 0 if the
// GPIOs drive the + side (common-cathode) or sink through an inverting stage.
#define STEPPER_INPUTS_COMMON_ANODE 1u
// PUL idles with the opto off; each step is one opto-on half period.
#define STEPPER_STEP_IDLE_LEVEL (STEPPER_INPUTS_COMMON_ANODE ? 1u : 0u)
// The DM542T is disabled while ENA's opto conducts, enabled while it is off.
#define STEPPER_ENABLE_ACTIVE   (STEPPER_INPUTS_COMMON_ANODE ? 1u : 0u)

// ---- Axis protection ---------------------------------------------------
// Soft limit: at or past the calibrated travel an axis only steps back inside.
// The two checks below latch a fault that freezes the axis until reset.
//
// Overtravel: the axis is stepped past its travel by more than this margin
// (overshoot, or a reversed *_STEP_SIGN).
#define STEER_OVERTRAVEL_DEG        3.0f    // [TUNE]
// Brake: set in volts instead, BRAKE_LATCH_V above.
// No progress: after stepping the equivalent of CHECK in one direction, the
// reading must have moved at least MIN that way. Catches a reversed sign, a
// slipped or stuck sensor, and a motor stalled against a mechanical stop.
#define STEER_PROGRESS_CHECK_DEG    10.0f   // [TUNE]
#define STEER_PROGRESS_MIN_DEG      3.0f    // [TUNE]
// Steering no-progress check on/off. Off (2026-11-10, temporary, user request):
// it latched in normal driving because the steering shaft slips against the
// motor clutch; with it off the loop just keeps stepping toward the target.
// Overtravel and the soft limits still apply. Brake check is unaffected.
#define STEER_PROGRESS_CHECK_ENABLED 0     // [TUNE] 1 = latch STEER_NO_PROGRESS (bit 7)
// Brake (2026-11-09): in motor steps and averaged volts instead. Measured
// that day, the pressure rose only about 0.0036 V per 1000 steps once past the
// free travel, with about +/-0.01 V of sample noise, so the check runs over
// a long stretch on the averaged reading. Steps are counted as the firmware
// issues them (the telemetry brake step count), whatever the microstepping.
#define BRAKE_PROGRESS_CHECK_STEPS  2400.0f // [TUNE]
#define BRAKE_PROGRESS_MIN_V        0.004f  // [TUNE] about half the measured rise per check
// Brake free travel: the pressure only starts rising late in the pedal's
// travel, so the brake check is paused (both directions) while the averaged
// reading is less than this above rest. There the push cap
// (BRAKE_PUSH_MAX_STEPS) is the only backstop, including for a sensor stuck
// at its rest reading.
#define BRAKE_PROGRESS_START_RISE_V 0.02f   // [TUNE] above the sensor noise; set 2026-11-09

// =========================================================================
// RPM
// =========================================================================

#define RPM_WHEEL_COUNT         4u
#define RPM_PULSES_PER_REV      32u     // sensor pulses per wheel revolution

//Ordering the RPM sensors in comparison to each other
typedef enum {
    WHEEL_FL = 0,
    WHEEL_FR = 1,
    WHEEL_BR = 2,
    WHEEL_BL = 3,
} wheel_t;

// Anti-bouncd
#define RPM_MIN_EDGE_PERIOD_US  50u

// LOOK BACK HERE EVENTUALLY
#define RPM_TRIGGER_EDGE        GPIO_IRQ_EDGE_RISE

// =========================================================================
// ANALOG
// =========================================================================

#define ADC_VREF                3.3f
#define ADC_COUNTS              4095.0f
#define ADC_VOLTS_PER_COUNT     (ADC_VREF / ADC_COUNTS)

// Readings outside these windows mean a disconnected or shorted sensor rather
// than a real position; that axis holds still and throttle is held at zero
// until the reading recovers.
#define STEER_SENSOR_FAULT_V_MIN 0.1f   // [TUNE]
#define STEER_SENSOR_FAULT_V_MAX 3.2f   // [TUNE]
#define BRAKE_SENSOR_FAULT_V_MIN 0.1f   // [TUNE]
#define BRAKE_SENSOR_FAULT_V_MAX 3.2f   // [TUNE]

#define BRAKE_PERCENT_DENOMINATOR       100.0f
// Throttle is forced to zero while the commanded brake exceeds this.
#define BRAKE_THROTTLE_INTERLOCK_PERCENT 5.0f
// When messages stop arriving (after USB_COMMAND_TIMEOUT_US), or the host sends
// a failsafe message, the brake target ramps linearly to BRAKE_FAILSAFE_PERCENT
// over BRAKE_FAILSAFE_RAMP_US.
#define BRAKE_FAILSAFE_PERCENT  100.0f
#define BRAKE_FAILSAFE_RAMP_US  1000000u
// 2026-11-09: the failsafe only brakes if the vehicle may be moving: a wheel
// reads more than FAILSAFE_MOVING_RPM, or the throttle was on within
// FAILSAFE_THROTTLE_RECENT_US. Otherwise the brake stays at its last
// commanded level (released if it was released), and the failsafe brakes as
// soon as a wheel starts turning. The throttle always ramps to zero.
#define FAILSAFE_MOVING_RPM         5.0f      // [TUNE]
#define FAILSAFE_THROTTLE_RECENT_US 3000000u  // [TUNE]

// =========================================================================
// DRIVE TRAIN
// =========================================================================

#define PWM_FREQ_HZ             25000u

#define THROTTLE_OUT_V_MAX      3.3f//[VERIFY]

#define THROTTLE_MIN            0.0f
#define THROTTLE_MAX            1.0f

#define SPEED_COMMAND_MAX_MPH   10.0f  // [TUNE] Speed that maps to 100% PWM duty

static inline float speed_mph_to_pwm_percent(float speed_mph) {
    if (SPEED_COMMAND_MAX_MPH <= 0.0f || speed_mph <= 0.0f) {
        return 0.0f;
    }
    if (speed_mph >= SPEED_COMMAND_MAX_MPH) {
        return 100.0f;
    }
    return (speed_mph / SPEED_COMMAND_MAX_MPH) * 100.0f;
}

// =========================================================================
// CONTROL LOOPS
// =========================================================================

#define CONTROL_LOOP_HZ         1000u
#define CONTROL_PERIOD_US       (1000000u / CONTROL_LOOP_HZ)
#define CONTROL_DT_S            (1.0f / (float)CONTROL_LOOP_HZ)

#define SPEED_LOOP_HZ           200u    // capped by the RC settling time
#define SPEED_PERIOD_US         (1000000u / SPEED_LOOP_HZ)
#define SPEED_DT_S              (1.0f / (float)SPEED_LOOP_HZ)
// Throttle rate limit (2026-11-09): the speed the throttle follows may change
// by at most this per second, up or down, so the drive motor never starts or
// stops in one step (full scale, 10 mph, in 0.5 s). It applies to every
// change, including releasing the trigger, the brake interlock, a blocked
// throttle and the failsafe. Only a reset or reflash cuts it at once.
#define SPEED_ACCEL_MAX_MPH_PER_S 20.0f  // [TUNE]

#define STEER_LOOP_HZ           100u
#define STEER_PERIOD_US         (1000000u / STEER_LOOP_HZ)

#define BRAKE_LOOP_HZ           100u
#define BRAKE_PERIOD_US         (1000000u / BRAKE_LOOP_HZ)

#define USB_COMMAND_TIMEOUT_US  500000u
#define ADC_FILTER_SAMPLES      8u
#define RPM_STALE_TIMEOUT_US    500000u

// [TUNE] Speed PID is a duty-cycle correction around the mph feed-forward map.
#define SPEED_PID_KP            0.02f
#define SPEED_PID_KI            0.02f
#define SPEED_PID_KD            0.0f
#define SPEED_PID_OUT_MIN       (-0.25f)
#define SPEED_PID_OUT_MAX       (0.25f)

// Position gains only set how fast an axis closes on its target (capped at
// STEPPER_MAX_HZ); how far it may go is set by the calibrated travel above.
// Steering is PID: KD (step pulses/sec per deg/s, on the measured angle, so
// target changes don't kick it) damps the approach. KI (2026-11-09) removes
// the few degrees it sometimes stopped short by; it only integrates within
// STEER_PID_I_ZONE_DEG of the target (reset outside it, so big moves don't
// wind it up), and not while the output is saturated (pid.c).
#define STEER_PID_KP            40.0f  // [TUNE] step pulses/sec per degree
#define STEER_PID_KI            20.0f  // [TUNE] step pulses/sec per degree-second
#define STEER_PID_KD            0.5f   // [TUNE] higher damps more but turns sensor noise (about 0.25 deg per reading) into motor dither
#define STEER_PID_I_ZONE_DEG    15.0f  // [TUNE] about 0.1 V
// Steering acceleration limit, closed and open loop: the step rate may grow
// by at most this per second (0 to STEER_MAX_HZ in 0.5 s at 8000), so a large
// error can't demand full speed from rest and stall the motor. Slowing and
// stopping are not limited. Raised from 4000 with STEER_MAX_HZ on 2026-11-09.
#define STEER_ACCEL_MAX_STEPS_PER_S2 8000.0f  // [TUNE]
#define STEER_PID_OUT_MIN       (-(float)STEER_MAX_HZ)
#define STEER_PID_OUT_MAX       ((float)STEER_MAX_HZ)

#define BRAKE_PID_KP            50.0f  // [TUNE] step pulses/sec per percent
#define BRAKE_PID_KI            0.0f
#define BRAKE_PID_KD            0.0f
// 2026-11-09: with 0..100% only about 0.048 V wide, single readings jitter
// by about +/-20%, and the loop chased that at full brake. So the brake loop
// runs on the 100 ms averaged reading, holds still within the deadband, and
// ramps its rate like the steering. The hard limit and the latch still
// check every single reading.
#define BRAKE_DEADBAND_PERCENT  5.0f   // [TUNE] about 0.0024 V
#define BRAKE_ACCEL_MAX_STEPS_PER_S2 4000.0f  // [TUNE] 0 to STEPPER_MAX_HZ in 0.5 s
#define BRAKE_PID_OUT_MIN       (-(float)STEPPER_MAX_HZ)
#define BRAKE_PID_OUT_MAX       ((float)STEPPER_MAX_HZ)

// =========================================================================
// ACKERMANN [VERIFY ALL]
// =========================================================================

#define WHEELBASE_M             1.20f   // [VERIFY] faxle to raxle
#define TRACK_WIDTH_M           0.70f   // [VERIFY] lwheel to rwheel
#define WHEEL_RADIUS_M          0.125f  // [VERIFY]

#define WHEEL_CIRCUM_M          (2.0f * 3.14159265f * WHEEL_RADIUS_M)

// =========================================================================
// PROTOCOL AND RATES
// =========================================================================

#define PROTO_CMD_PAYLOAD       6u  // int16 centidegrees, uint16 centi-mph, uint16 centi-percent brake (int16 in the bench build)
#define PROTO_FAILSAFE_PAYLOAD  1u  // uint8 reason (1 = operator controller lost)
#define PROTO_CLUTCH_PAYLOAD    1u  // uint8 0 = release, 1 = engage (bench and calibration firmware)
#define PROTO_STEER_TRIM_PAYLOAD 2u // int16 centidegrees to shift 0 deg, + = left
#define PROTO_TELEMETRY_PAYLOAD 26u // uint16 FIRMWARE_BUILD, then int32 brake steps
#define PROTO_MAX_PAYLOAD       PROTO_TELEMETRY_PAYLOAD
#define PROTO_MAX_FRAME         (PROTO_MAX_PAYLOAD + 11u)

#define TELEMETRY_HZ            5u
#define TELEMETRY_PERIOD_US     (1000000u / TELEMETRY_HZ)

#define DIAG_HZ                 1u
#define DIAG_PERIOD_US          (1000000u / DIAG_HZ)

// =========================================================================
// GAMEPAD (GAMEPAD_MODE build only)
// =========================================================================
// The same mapping as teleop.py on the bench firmware (controls.py), with
// bench_drive.sh's limits: speed limit starts at 1 mph and D-pad up/down
// moves it in 1 mph steps up to SPEED_COMMAND_MAX_MPH.

#define GAMEPAD_COMMAND_HZ          50u
#define GAMEPAD_COMMAND_PERIOD_US   (1000000u / GAMEPAD_COMMAND_HZ)
// Both pads report every ~4 ms over USB. Longer without a report counts as
// disconnected (failsafe), as does unplugging.
#define GAMEPAD_REPORT_TIMEOUT_US   100000u
#define GAMEPAD_STICK_DEADZONE      0.08f
#define GAMEPAD_TRIGGER_DEADZONE    0.05f
#define GAMEPAD_MAX_STEER_DEG       STEER_ANGLE_MAX_DEG
#define GAMEPAD_SPEED_LIMIT_START_MPH 1.0f
#define GAMEPAD_SPEED_STEP_MPH      1.0f
// 1 if pushing the stick left steers right on this vehicle.
#define GAMEPAD_INVERT_STEERING     0
// J11 takes turns looking for the Pi (as a USB device) and a gamepad (as a
// host) until one answers (src/usb_port.c). The Pi takes a few hundred ms
// to enumerate; a gamepad pulls D+ up as soon as it has power.
#define USB_PORT_DEVICE_WINDOW_US   1500000u
#define USB_PORT_HOST_WINDOW_US     500000u

#endif // CONFIG_H
