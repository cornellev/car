#include "vehicle.h"

#include <math.h>
#include <string.h>

#include "ackermann.h"
#include "hal.h"
#include "pid.h"
#include "rpm.h"
#include "stepper.h"

#define METERS_PER_SECOND_TO_MPH 2.23693629f

// One stepper-driven position axis (steering or brake) and its protections.
typedef struct {
    pid_t pid;
    stepper_axis_t stepper;
    bool calibrated;
    float step_sign;
    float min, max;              // calibrated travel, in reading units
    float overtravel;            // hard margin beyond min/max
    bool overtravel_below;       // also fault past min - overtravel (not the brake:
                                 // its noisy rest reading sits at min)
    float progress_check_steps;  // steps between no-progress checks; 0 = off
    float progress_min;          // reading change required per check
    float accel_max;             // steps/s^2 the rate may grow by; 0 = unlimited
    float deadband;              // no stepping while the error is within this
    float i_zone;                // integrate only within this of the target; 0 = always
    bool release_on_fault;       // brake: a latched fault blocks pushing only
    uint16_t overtravel_fault;   // status bits latched on a fault
    uint16_t progress_fault;
    // Optional: adjusts the rate the position loop asks for (brake only).
    float (*limit_rate)(float rate, uint32_t now_us);
    // Optional: the reading the position loop and soft limits use (brake
    // only: the averaged reading). Overtravel always uses the raw reading.
    float (*control_reading)(float measured);
    // Optional: the value the no-progress check compares, from the measured
    // reading (brake only: the averaged voltage). progress_min is in its units.
    float (*progress_reading)(float measured);
    // Optional: true while the no-progress check is paused for stepping in
    // this direction (brake only: in the pedal's free travel, and pushes the
    // high-watermark filter watches instead).
    bool (*progress_paused)(int direction);

    uint16_t faults;  // latched until reset
    float last_rate;  // pre-sign steps/s set on the last update
    bool was_beyond;
    int direction;     // direction being checked, 0 when idle
    float checkpoint;  // reading at the start of this check
    float steps_since_checkpoint;
} axis_t;

static vehicle_state_t state;
static pid_t speed_pid;
static uint32_t last_message_us;
static uint32_t last_speed_update_us;
// The speed target after the acceleration limit (SPEED_ACCEL_MAX_MPH_PER_S).
static float ramped_speed_mph;
static uint32_t last_steer_update_us;
static uint32_t last_brake_update_us;
static bool command_seen;
// Latched once the link times out, so the 32-bit microsecond timer wrapping
// (every 71.6 min) can't bring a long-dead link back for USB_COMMAND_TIMEOUT_US.
static bool link_expired;
static bool failsafe_requested;
static bool failsafe_active;
static bool failsafe_braking;  // the failsafe brake ramp is running
static bool throttle_seen;     // throttle output was ever above zero
static uint32_t last_throttle_on_us;
static uint32_t failsafe_start_us;
static float failsafe_start_brake;
// Bench mode: clutch messages from the host can release the clutches
// after the first command. Calibration mode: the clutches engage only
// when a clutch message asks. Always true in vehicle mode.
static bool clutches_requested;  // set in vehicle_init(): the mode is known by then
static bool clutches_engaged;
// Steering 0 deg (STEER_AUTO_ZERO, every mode): the sensor
// voltage once it has held steady for STEER_ZERO_SETTLE_US after the clutches
// engage, lost whenever they release.
static bool steer_steady;  // the reading has stayed near steer_steady_voltage
static uint32_t steer_steady_since_us;
static float steer_steady_voltage;
static bool steer_zeroed        = !STEER_AUTO_ZERO;
static float steer_zero_voltage = STEER_SENSOR_V_CENTER;
static float steer_trim_deg;  // trim applied to this zero, within STEER_TRIM_MAX_DEG

// Brake high-watermark filter (BRAKE_HWM_*). The sensor voltage is averaged
// over the last BRAKE_HWM_AVERAGE_SAMPLES brake periods; a push toward applied
// above the active level must keep raising that average.
static struct {
    float samples[BRAKE_HWM_AVERAGE_SAMPLES];  // volts
    uint32_t next;
    uint32_t count;  // valid samples, up to BRAKE_HWM_AVERAGE_SAMPLES
    uint32_t last_sample_us;
    bool tracking;     // a push is under way; peak/peak_us/peak_steps are set
    bool blocked;      // stopped pushing until it releases
    float peak;        // highest average this push, volts
    uint32_t peak_us;  // when the average last set a new peak
    float peak_steps;  // brake_steps then
} brake_hwm;

// Brake travel in steps from where it was when the clutches engaged, + toward
// applied, counted from the rate set on each update. 0 while released.
static float brake_steps;
static uint32_t brake_steps_us;

// The voltages that read as 0% and 100%. brake_rest_v is the averaged reading
// while the clutches are released, latched when they engage; brake_full_v is
// set by the auto-calibration (vehicle mode only).
static bool brake_rest_valid;
static float brake_rest_v;
static float brake_full_v;
// Vehicle mode: BRAKE_AUTOCAL_BITE_BACKOFF_STEPS short of brake_steps
// where the auto-calibration push first read BRAKE_AUTOCAL_BITE_RISE_V above
// rest (the end of the pedal's free travel). It steps back to here, and
// normal control never releases past it.
static bool brake_bite_found;
static float brake_bite_steps;

typedef enum {
    BRAKE_AUTOCAL_START,           // waiting for the clutches to engage
    BRAKE_AUTOCAL_PUSH,            // pushing until the filter trips
    BRAKE_AUTOCAL_RETURN,          // stepping back to where it started
    BRAKE_AUTOCAL_TRAVEL_PUSH,     // travel cal: pushing to BRAKE_FULL_V
    BRAKE_AUTOCAL_TRAVEL_RELEASE,  // travel cal: releasing to the floor
    BRAKE_AUTOCAL_DONE,            // calibrated: normal control
    BRAKE_AUTOCAL_FAILED,          // held, uncalibrated, until reset
} brake_autocal_t;
static brake_autocal_t brake_autocal;

static float brake_limit_rate(float rate, uint32_t now_us);
static bool brake_progress_paused(int direction);
static float brake_progress_reading(float measured);
static float brake_control_reading(float measured);

static axis_t steering = {
    .stepper              = STEPPER_STEERING,
    .calibrated           = false,  // set each update: STEER_CALIBRATED and zeroed
    .step_sign            = STEER_STEP_SIGN,
    .min                  = STEER_ANGLE_MIN_DEG,
    .max                  = STEER_ANGLE_MAX_DEG,
    .overtravel           = STEER_OVERTRAVEL_DEG,
    .overtravel_below     = true,
    .progress_check_steps = STEER_PROGRESS_CHECK_ENABLED
                                ? STEER_PROGRESS_CHECK_DEG * STEER_STEPS_PER_DEG
                                : 0.0f,  // 0 = check off
    .progress_min         = STEER_PROGRESS_MIN_DEG,
    .accel_max            = STEER_ACCEL_MAX_STEPS_PER_S2,
    .i_zone               = STEER_PID_I_ZONE_DEG,
    .overtravel_fault     = VEHICLE_STATUS_STEER_OVERTRAVEL,
    .progress_fault       = VEHICLE_STATUS_STEER_NO_PROGRESS,
};

static axis_t brake = {
    .stepper              = STEPPER_BRAKE,
    .calibrated           = false,  // set once the auto-calibration is done
    .step_sign            = BRAKE_STEP_SIGN,
    .min                  = 0.0f,
    .max                  = BRAKE_PERCENT_DENOMINATOR,
    .overtravel           = 0.0f,  // set from BRAKE_LATCH_V with the scale (brake_set_full)
    .overtravel_below     = false,
    .progress_check_steps = BRAKE_PROGRESS_CHECK_STEPS,
    .progress_min         = BRAKE_PROGRESS_MIN_V,
    .progress_reading     = brake_progress_reading,
    .accel_max            = BRAKE_ACCEL_MAX_STEPS_PER_S2,
    .deadband             = BRAKE_DEADBAND_PERCENT,
    .control_reading      = brake_control_reading,
    .overtravel_fault     = VEHICLE_STATUS_BRAKE_OVERTRAVEL,
    .progress_fault       = VEHICLE_STATUS_BRAKE_NO_PROGRESS,
    .limit_rate           = brake_limit_rate,
    .progress_paused      = brake_progress_paused,
    .release_on_fault     = true,
};

static float clampf(float value, float low, float high) {
    if (value < low) return low;
    if (value > high) return high;
    return value;
}

// Acceleration limit: the step rate may grow in size by at most max_step per
// update. Slowing down or stopping happens at once; reversing goes through a
// stop, then ramps up the other way.
static float slew_limit(float previous, float requested, float max_step) {
    if (requested == 0.0f) return 0.0f;
    if ((requested > 0.0f) != (previous > 0.0f)) previous = 0.0f;
    if (fabsf(requested) <= fabsf(previous)) return requested;
    const float limit = fabsf(previous) + max_step;
    return requested > 0.0f ? fminf(requested, limit) : fmaxf(requested, -limit);
}

// Not clamped: past the calibrated travel the reading still tells the
// position loop which way leads back inside it.
static float sensor_value(float voltage, float voltage_at_low, float voltage_at_high,
                          float value_low, float value_high) {
    if (voltage_at_high == voltage_at_low) return value_low;
    return (voltage - voltage_at_low) * (value_high - value_low) /
               (voltage_at_high - voltage_at_low) +
           value_low;
}

static bool axis_beyond(const axis_t* axis, float measured) {
    return measured > axis->max + axis->overtravel ||
           (axis->overtravel_below && measured < axis->min - axis->overtravel);
}

// Stops stepping (the clutch keeps holding) and restarts the progress check.
static void axis_hold(axis_t* axis, float measured) {
    pid_reset(&axis->pid);
    stepper_stop(axis->stepper);
    axis->last_rate              = 0.0f;
    axis->direction              = 0;
    axis->steps_since_checkpoint = 0.0f;
    axis->was_beyond             = axis_beyond(axis, measured);
}

static void axis_fault(axis_t* axis, uint16_t fault, float measured) {
    axis->faults |= fault;
    axis_hold(axis, measured);
}

// Steps one axis toward its target. A positive PID output is assumed to raise
// the reading. Invalid readings hold still; overtravel and no-progress latch a
// fault that holds the axis until reset (the brake, release_on_fault, may
// still step toward released then; only pushing is blocked).
static void axis_update(axis_t* axis, float target, float measured, bool sensor_ok, float dt,
                        uint32_t now_us) {
    const bool faulted = axis->faults != 0u;
    if (!axis->calibrated || !sensor_ok || (faulted && !axis->release_on_fault)) {
        axis_hold(axis, measured);
        return;
    }

    const float progress_value =
        axis->progress_reading != NULL ? axis->progress_reading(measured) : measured;
    if (!faulted) {
        // Overtravel: driven past the margin while stepping. Already being out
        // there (moved by hand while the clutch was released) is not a fault.
        const bool beyond = axis_beyond(axis, measured);
        if (beyond && !axis->was_beyond && axis->last_rate != 0.0f) {
            axis_fault(axis, axis->overtravel_fault, measured);
            return;
        }
        axis->was_beyond = beyond;

        // No progress: count the steps issued since the checkpoint (at the rate set
        // last update) and require the reading to have followed them.
        if (axis->direction != 0 && axis->progress_paused != NULL &&
            axis->progress_paused(axis->direction)) {
            axis->checkpoint = progress_value;  // restart the check once it's ours again
            axis->steps_since_checkpoint = 0.0f;
        } else if (axis->direction != 0 && axis->progress_check_steps > 0.0f) {
            axis->steps_since_checkpoint += fabsf(axis->last_rate) * dt;
            if (axis->steps_since_checkpoint >= axis->progress_check_steps) {
                const float moved = (progress_value - axis->checkpoint) * (float)axis->direction;
                if (moved < axis->progress_min) {
                    axis_fault(axis, axis->progress_fault, measured);
                    return;
                }
                axis->checkpoint             = progress_value;
                axis->steps_since_checkpoint = 0.0f;
            }
        }
    }

    const float control =
        axis->control_reading != NULL ? axis->control_reading(measured) : measured;
    if (axis->i_zone > 0.0f && fabsf(target - control) > axis->i_zone) {
        axis->pid.integrator = 0.0f;
    }
    float rate = pid_update(&axis->pid, target, control, dt);
    if (fabsf(target - control) <= axis->deadband) rate = 0.0f;
    // Soft limit: at the calibrated travel, only step back inside it.
    if ((control >= axis->max && rate > 0.0f) || (control <= axis->min && rate < 0.0f)) {
        rate = 0.0f;
    }
    if (fabsf(rate) < (float)STEPPER_MIN_HZ) rate = 0.0f;
    if (axis->accel_max > 0.0f) rate = slew_limit(axis->last_rate, rate, axis->accel_max * dt);
    if (axis->limit_rate != NULL) rate = axis->limit_rate(rate, now_us);
    if (faulted && rate > 0.0f) rate = 0.0f;  // faulted brake: release only

    const int direction = (rate > 0.0f) - (rate < 0.0f);
    if (direction != axis->direction) {
        axis->direction              = direction;
        axis->checkpoint             = progress_value;
        axis->steps_since_checkpoint = 0.0f;
    }
    axis->last_rate = rate;
    stepper_set_rate(axis->stepper, axis->step_sign * rate);
}

static void update_steering(uint32_t now_us, bool sensor_ok) {
    if ((uint32_t)(now_us - last_steer_update_us) < STEER_PERIOD_US) return;
    last_steer_update_us = now_us;
    axis_update(&steering, state.target_steering_deg, state.steering_deg, sensor_ok,
                1.0f / (float)STEER_LOOP_HZ, now_us);
}

// Bench and calibration modes: the commanded angle sets the step rate, 0 at
// center up to OPEN_LOOP_STEER_MAX_STEPS_PER_S at full travel. No sensor
// feedback, limits or progress checks.
static void update_steering_open_loop(uint32_t now_us) {
    if ((uint32_t)(now_us - last_steer_update_us) < STEER_PERIOD_US) return;
    last_steer_update_us = now_us;
    float rate           = clampf(state.target_steering_deg / STEER_ANGLE_MAX_DEG, -1.0f, 1.0f) *
                           OPEN_LOOP_STEER_MAX_STEPS_PER_S;
    if (fabsf(rate) < (float)STEPPER_MIN_HZ) rate = 0.0f;
    rate = slew_limit(steering.last_rate, rate, steering.accel_max / (float)STEER_LOOP_HZ);
    steering.last_rate = rate;
    stepper_set_rate(steering.stepper, steering.step_sign * rate);
}

// The averaged brake voltage; false until the window is full of valid readings.
static bool brake_average_v(float* average) {
    if (brake_hwm.count < BRAKE_HWM_AVERAGE_SAMPLES) return false;
    float sum = 0.0f;
    for (uint32_t i = 0u; i < BRAKE_HWM_AVERAGE_SAMPLES; i++) sum += brake_hwm.samples[i];
    *average = sum / (float)BRAKE_HWM_AVERAGE_SAMPLES;
    return true;
}

// The filter is off (and re-armed) without a full window, without a rest
// reading, and below the active level.
static bool brake_hwm_engaged(float* average) {
    if (!BRAKE_HWM_ENABLED) return false;
    return brake_rest_valid && brake_average_v(average) &&
           *average >= brake_rest_v + BRAKE_HWM_ACTIVE_RISE_V;
}

// Above the active level: pushes toward applied are the filter's to stop.
static bool brake_hwm_active(void) {
    float average;
    return brake_hwm_engaged(&average);
}

// The brake no-progress check is paused in the pedal's free travel (the
// averaged reading less than BRAKE_PROGRESS_START_RISE_V above rest), where
// stepping can't move the pressure either way, and for pushes the
// high-watermark filter watches.
static bool brake_progress_paused(int direction) {
    // Releasing is never checked: the linkage's slack can hold the pressure
    // while the motor backs off a long way, and a stalled release only leaves
    // the brake applied.
    if (direction < 0) return true;
    if (direction > 0 && brake_hwm_active()) return true;
    if (!brake_rest_valid) return false;
    float average;
    const float reading = brake_average_v(&average) ? average : state.brake_voltage;
    return reading < brake_rest_v + BRAKE_PROGRESS_START_RISE_V;
}

// What the brake no-progress check compares: the averaged voltage (the
// percent reading is too noisy for the slow rise past the free travel).
static float brake_progress_reading(float measured) {
    (void)measured;
    float average;
    return brake_average_v(&average) ? average : state.brake_voltage;
}

// What the brake position loop controls on: the averaged reading, in
// percent (single readings jitter by about +/-20% of the narrow scale).
static float brake_control_reading(float measured) {
    float average;
    if (!brake_average_v(&average)) return measured;
    return sensor_value(average, brake_rest_v, brake_full_v, 0.0f, BRAKE_PERCENT_DENOMINATOR);
}

static void brake_hwm_rearm(void) {
    brake_hwm.tracking = false;
    brake_hwm.blocked  = false;
}

// Adds one brake reading (volts) per BRAKE_PERIOD_US to the filter's average.
// An invalid reading empties it, which turns the filter off until it refills.
static void brake_hwm_sample(uint32_t now_us, float voltage, bool sensor_ok) {
    if ((uint32_t)(now_us - brake_hwm.last_sample_us) < BRAKE_PERIOD_US) return;
    brake_hwm.last_sample_us = now_us;
    if (sensor_ok) {
        brake_hwm.samples[brake_hwm.next] = voltage;
        brake_hwm.next                    = (brake_hwm.next + 1u) % BRAKE_HWM_AVERAGE_SAMPLES;
        if (brake_hwm.count < BRAKE_HWM_AVERAGE_SAMPLES) brake_hwm.count++;
    } else {
        brake_hwm.count = 0u;
        brake_hwm.next  = 0u;
    }
    float average;
    if (!brake_hwm_engaged(&average)) brake_hwm_rearm();
}

// Given the brake step rate about to be set (pre-sign, + toward applied),
// returns it, or 0 in place of a push once pushing has stopped raising the
// averaged pressure. Releasing is never limited, and re-arms it.
static float brake_hwm_limit(float rate, uint32_t now_us) {
    float average;
    if (!brake_hwm_engaged(&average) || rate < 0.0f) {
        brake_hwm_rearm();
        return rate;
    }
    if (brake_hwm.blocked) return 0.0f;
    if (rate == 0.0f) {
        brake_hwm.tracking = false;  // paused: the next push gets a fresh window
        return rate;
    }
    if (!brake_hwm.tracking || average >= brake_hwm.peak + BRAKE_HWM_MIN_RISE_V) {
        brake_hwm.tracking   = true;
        brake_hwm.peak       = average;
        brake_hwm.peak_us    = now_us;
        brake_hwm.peak_steps = brake_steps;
        return rate;
    }
    if ((uint32_t)(now_us - brake_hwm.peak_us) >= BRAKE_HWM_WINDOW_US &&
        brake_steps - brake_hwm.peak_steps >= BRAKE_HWM_WINDOW_STEPS) {
        brake_hwm.tracking = false;
        brake_hwm.blocked  = true;
        return 0.0f;
    }
    return rate;
}

// Adds the steps the brake stepper ran since the last call, at the rate set
// then. Called once per vehicle_update, before anything changes that rate.
static void brake_count_steps(uint32_t now_us) {
    brake_steps += brake.last_rate * (float)(uint32_t)(now_us - brake_steps_us) * 1e-6f;
    brake_steps_us    = now_us;
    state.brake_steps = (int32_t)lroundf(brake_steps);
}

// Every brake step rate goes through here: the high-watermark filter, then
// the push cap (BRAKE_PUSH_MAX_STEPS). Vehicle mode latches an
// overtravel fault at the cap; bench mode only stops pushing. Once
// calibrated, releasing stops at the bite point: past it the pressure can't
// fall further, and the travel would have to be pushed through again.
static float brake_limit_rate(float rate, uint32_t now_us) {
    rate = brake_hwm_limit(rate, now_us);
    if (BRAKE_PUSH_CAP_ENABLED && rate > 0.0f && brake_steps >= BRAKE_PUSH_MAX_STEPS) {
        if (!BENCH_MODE) brake.faults |= VEHICLE_STATUS_BRAKE_OVERTRAVEL;
        return 0.0f;
    }
    if (rate < 0.0f && brake.calibrated && brake_steps <= brake_bite_steps) return 0.0f;
    // Closed loop with a 0% target: only release. Otherwise every noise dip
    // below rest pushes a little, and in the free travel those pushes add up.
    if (rate > 0.0f && brake.calibrated && state.target_brake_percent <= 0.0f) return 0.0f;
    // TEMPORARY hard pressure limit (BRAKE_SENSOR_V_HARD_MAX).
    if (rate > 0.0f && state.brake_voltage >= BRAKE_SENSOR_V_HARD_MAX) return 0.0f;
    return rate;
}

static void brake_set_open_loop_rate(float rate) {
    brake.last_rate = rate;
    stepper_set_rate(brake.stepper, brake.step_sign * rate);
}

// Sets the voltage that reads as 100% (never above BRAKE_FULL_V) and the
// over-pressure latch, which axis_beyond() checks in percent past 100%:
// BRAKE_LATCH_V on this scale. Called once brake_rest_v is latched.
static void brake_set_full(float full_v) {
    brake_full_v = fminf(full_v, BRAKE_FULL_V);
    brake.overtravel =
        sensor_value(BRAKE_LATCH_V, brake_rest_v, brake_full_v, 0.0f, BRAKE_PERCENT_DENOMINATOR) -
        BRAKE_PERCENT_DENOMINATOR;
}

static void brake_autocal_finish(bool command_active) {
    brake_autocal    = BRAKE_AUTOCAL_DONE;
    brake.calibrated = true;
    axis_hold(&brake, state.brake_percent);
    // Commands stopped during the calibration: the brake was left applied, and
    // the failsafe holds it at full instead of ramping up from 0.
    if (!command_active) failsafe_start_brake = BRAKE_FAILSAFE_PERCENT;
}

// Vehicle mode: runs on each brake update until it is done or has failed
// (see BRAKE_AUTOCAL_* in config.h). The clutches are engaged whenever this
// runs.
static void brake_autocal_update(uint32_t now_us, bool sensor_ok, bool command_active) {
    float rate = 0.0f;
    float average;
    switch (brake_autocal) {
        case BRAKE_AUTOCAL_START:
            if (!brake_rest_valid) {
                // The first command came before the rest average filled (e.g. right
                // after a reset). The clutch has just engaged and nothing has moved
                // yet, so wait for the average and take that as rest.
                float rest;
                if (!brake_average_v(&rest)) break;
                brake_rest_v     = rest;
                brake_rest_valid = true;
            }
            brake_hwm_rearm();
            brake_bite_found = false;
            brake_bite_steps = 0.0f;
            if (!BRAKE_AUTOCAL_PUSH_ENABLED) {
                // Fixed scale: rest to BRAKE_FULL_V, no full-pressure push.
                if (BRAKE_FULL_V - brake_rest_v < BRAKE_FIXED_MIN_SPAN_V) {
                    brake.faults |= VEHICLE_STATUS_BRAKE_NO_PROGRESS;
                    brake_autocal = BRAKE_AUTOCAL_FAILED;
                    break;
                }
                brake_set_full(BRAKE_FULL_V);
                if (BRAKE_TRAVEL_CAL_ENABLED) {
                    brake_autocal = BRAKE_AUTOCAL_TRAVEL_PUSH;
                    break;
                }
                brake_autocal    = BRAKE_AUTOCAL_DONE;
                brake.calibrated = true;
                axis_hold(&brake, state.brake_percent);
                return;
            }
            brake_autocal = BRAKE_AUTOCAL_PUSH;
            // fall through
        case BRAKE_AUTOCAL_PUSH:
            if (!sensor_ok) break;  // hold until the reading recovers
            if (!brake_bite_found &&
                state.brake_voltage >= brake_rest_v + BRAKE_AUTOCAL_BITE_RISE_V) {
                brake_bite_found = true;
                brake_bite_steps = fmaxf(0.0f, brake_steps - BRAKE_AUTOCAL_BITE_BACKOFF_STEPS);
            }
            rate = brake_limit_rate(BRAKE_AUTOCAL_STEPS_PER_S, now_us);
            if (brake.faults != 0u) {
                brake_autocal = BRAKE_AUTOCAL_FAILED;
                rate          = 0.0f;
            } else if (state.brake_voltage >= BRAKE_SENSOR_V_HARD_MAX) {
                // Stopped by the temporary hard limit before the filter tripped:
                // that is 100%. It must have risen off rest on the way.
                if (!brake_bite_found) {
                    brake.faults |= VEHICLE_STATUS_BRAKE_NO_PROGRESS;
                    brake_autocal = BRAKE_AUTOCAL_FAILED;
                } else {
                    brake_set_full(BRAKE_FULL_V);
                    brake_autocal = BRAKE_AUTOCAL_RETURN;
                }
            } else if (brake_hwm.blocked && brake_average_v(&average)) {
                if (average - brake_rest_v < BRAKE_AUTOCAL_MIN_SPAN_V) {
                    brake.faults |= VEHICLE_STATUS_BRAKE_NO_PROGRESS;
                    brake_autocal = BRAKE_AUTOCAL_FAILED;
                } else {
                    brake_set_full(average);
                    brake_autocal = BRAKE_AUTOCAL_RETURN;
                }
            }
            break;
        case BRAKE_AUTOCAL_RETURN:
            if (!command_active) {
                brake_autocal_finish(command_active);
                return;
            }
            if (brake_steps > brake_bite_steps) {
                rate = brake_limit_rate(-BRAKE_AUTOCAL_STEPS_PER_S, now_us);
                break;
            }
            brake_autocal_finish(command_active);
            return;
        case BRAKE_AUTOCAL_TRAVEL_PUSH:
            // Push until the averaged pressure reaches BRAKE_FULL_V. The push cap
            // and the hard limit still apply (brake_limit_rate).
            if (brake.faults != 0u) {
                brake_autocal = BRAKE_AUTOCAL_FAILED;
                break;
            }
            if (!sensor_ok || !brake_average_v(&average)) break;  // hold until valid
            if (average >= BRAKE_FULL_V || state.brake_voltage >= BRAKE_SENSOR_V_HARD_MAX) {
                // Full: the floor is a set distance back (never below the engage point).
                brake_bite_steps = fmaxf(0.0f, brake_steps - BRAKE_CAL_FLOOR_BELOW_FULL_STEPS);
                brake_autocal    = BRAKE_AUTOCAL_TRAVEL_RELEASE;
                break;
            }
            rate = brake_limit_rate(BRAKE_CAL_PUSH_STEPS_PER_S, now_us);
            break;
        case BRAKE_AUTOCAL_TRAVEL_RELEASE:
            // Back down to the floor, then normal control; releasing stops there
            // from now on (brake_limit_rate's release floor).
            if (brake_steps > brake_bite_steps) {
                rate = brake_limit_rate(-BRAKE_CAL_RELEASE_STEPS_PER_S, now_us);
                break;
            }
            brake_autocal    = BRAKE_AUTOCAL_DONE;
            brake.calibrated = true;
            axis_hold(&brake, state.brake_percent);
            return;
        case BRAKE_AUTOCAL_DONE:
        case BRAKE_AUTOCAL_FAILED: break;
    }
    brake_set_open_loop_rate(rate);
}

static void update_brake(uint32_t now_us, bool sensor_ok, bool command_active) {
    if ((uint32_t)(now_us - last_brake_update_us) < BRAKE_PERIOD_US) return;
    last_brake_update_us = now_us;
    if (brake_autocal != BRAKE_AUTOCAL_DONE) {
        brake_autocal_update(now_us, sensor_ok, command_active);
        return;
    }
    axis_update(&brake, state.target_brake_percent, state.brake_percent, sensor_ok,
                1.0f / (float)BRAKE_LOOP_HZ, now_us);
}

// Bench mode: the signed brake command sets the step rate, 0 at 0% up to
// BENCH_BRAKE_MAX_STEPS_PER_S at +/-100%. No limits or progress checks; the
// only sensor feedback is the high-watermark filter, and the push cap.
static void update_brake_open_loop(uint32_t now_us) {
    if ((uint32_t)(now_us - last_brake_update_us) < BRAKE_PERIOD_US) return;
    last_brake_update_us = now_us;
    float rate = clampf(state.target_brake_percent / BRAKE_PERCENT_DENOMINATOR, -1.0f, 1.0f) *
                 BENCH_BRAKE_MAX_STEPS_PER_S;
    if (fabsf(rate) < (float)STEPPER_MIN_HZ) rate = 0.0f;
    brake_set_open_loop_rate(brake_limit_rate(rate, now_us));
}

void vehicle_init(void) {
    memset(&state, 0, sizeof(state));
    clutches_requested = !CALIBRATE_MODE;
    pid_init(&speed_pid, SPEED_PID_KP, SPEED_PID_KI, SPEED_PID_KD, SPEED_PID_OUT_MIN,
             SPEED_PID_OUT_MAX);
    pid_init(&steering.pid, STEER_PID_KP, STEER_PID_KI, STEER_PID_KD, STEER_PID_OUT_MIN,
             STEER_PID_OUT_MAX);
    pid_init(&brake.pid, BRAKE_PID_KP, BRAKE_PID_KI, BRAKE_PID_KD, BRAKE_PID_OUT_MIN,
             BRAKE_PID_OUT_MAX);
    stepper_init();
    hal_clutches_set(false);
    hal_throttle_pwm_set(0.0f);
}

static bool vehicle_may_be_moving(uint32_t now_us);

bool vehicle_mode_switch_allowed(uint32_t now_us) {
    const bool brake_holding = state.brake_percent > MODE_SWITCH_MAX_BRAKE_PERCENT ||
                               state.target_brake_percent > MODE_SWITCH_MAX_BRAKE_PERCENT;
    return !vehicle_may_be_moving(now_us) && !brake_holding;
}

bool vehicle_request_mode(uint8_t mode, uint8_t source, uint32_t now_us) {
    if (!mode_valid(mode) || mode == teleop_mode || !vehicle_mode_switch_allowed(now_us)) {
        return false;
    }
    mode_reboot_into(mode, source);
    return true;  // not reached
}

bool vehicle_accept_packet(const proto_packet_t* packet, uint32_t now_us) {
    // A mode request reboots into that mode, only while stopped. It isn't a command:
    // it neither engages the clutches nor keeps the link alive.
    if (packet->type == PROTO_TYPE_MODE && packet->length == PROTO_MODE_PAYLOAD) {
        return vehicle_request_mode(packet->payload[0], MODE_SOURCE_HOST, now_us);
    }
    const bool is_drive = packet->type == PROTO_TYPE_DRIVE && packet->length == PROTO_DRIVE_PAYLOAD;
    // A failsafe message keeps the link alive but asks for the same braking as
    // a comms timeout. Its reason byte is informational.
    const bool is_failsafe =
        packet->type == PROTO_TYPE_FAILSAFE && packet->length == PROTO_FAILSAFE_PAYLOAD;
    // Clutch messages are honored by the bench and calibration modes only, and don't count as
    // commands: they neither engage the clutches nor keep the link alive.
    const bool is_clutch = (BENCH_MODE || CALIBRATE_MODE) && packet->type == PROTO_TYPE_CLUTCH &&
                           packet->length == PROTO_CLUTCH_PAYLOAD;
    // Trim messages likewise don't keep the link alive. Each one is a step, applied once.
    const bool is_trim =
        packet->type == PROTO_TYPE_STEER_TRIM && packet->length == PROTO_STEER_TRIM_PAYLOAD;
    if (!is_drive && !is_failsafe && !is_clutch && !is_trim) return false;
    if (is_clutch) {
        clutches_requested = packet->payload[0] != 0u;
        return true;
    }
    if (is_trim) {
        // On the wire: steering sensor volts, + = left. Inside: volts / STEER_V_PER_DEG_ABS.
        const float step_deg = proto_get_f32(&packet->payload[0]) / STEER_V_PER_DEG_ABS;
        if (!isfinite(step_deg)) return false;
        // Before zeroing there is nothing to trim, and zeroing clears it anyway.
        if (steer_zeroed) {
            const float trim =
                clampf(steer_trim_deg + step_deg, -STEER_TRIM_MAX_DEG, STEER_TRIM_MAX_DEG);
            // Moving 0 deg toward the left: what read as +step is now straight,
            // so the position loop steers that way to hold the same target.
            steer_zero_voltage += (trim - steer_trim_deg) * STEER_SENSOR_V_PER_DEG;
            steer_trim_deg = trim;
        }
        return true;
    }

    float steering_deg   = 0.0f;
    float speed_mps      = 0.0f;
    float brake_fraction = 0.0f;
    if (is_drive) {
        // On the wire: steering sensor volts from straight ahead, + = left.
        steering_deg   = proto_get_f32(&packet->payload[0]) / STEER_V_PER_DEG_ABS;
        speed_mps      = proto_get_f32(&packet->payload[4]);
        brake_fraction = proto_get_f32(&packet->payload[8]);
        // A NaN would slip through clampf; drop the whole command instead.
        if (!isfinite(steering_deg) || !isfinite(speed_mps) || !isfinite(brake_fraction)) {
            return false;
        }
    }
    last_message_us    = now_us;
    command_seen       = true;
    link_expired       = false;
    failsafe_requested = is_failsafe;
    if (is_failsafe) return true;

    state.target_steering_deg = clampf(steering_deg, STEER_ANGLE_MIN_DEG, STEER_ANGLE_MAX_DEG);
    // No reverse: a negative speed asks for zero throttle.
    state.target_speed_mph =
        clampf(speed_mps * METERS_PER_SECOND_TO_MPH, 0.0f, SPEED_COMMAND_MAX_MPH);
    // Bench mode reads the brake as a signed open-loop rate: negative steps toward released.
    state.target_brake_percent =
        clampf(brake_fraction * BRAKE_PERCENT_DENOMINATOR,
               BENCH_MODE ? -BRAKE_PERCENT_DENOMINATOR : 0.0f, BRAKE_PERCENT_DENOMINATOR);
    return true;
}

// Drives the throttle toward requested_speed (mph), changing by at most
// SPEED_ACCEL_MAX_MPH_PER_S either way. closed_loop adds the speed PID (not on
// the bench, where the wheels don't report speed and it would wind up).
static void update_throttle(uint32_t now_us, float requested_speed, bool closed_loop) {
    if ((uint32_t)(now_us - last_speed_update_us) < SPEED_PERIOD_US) return;
    last_speed_update_us = now_us;
    const float step     = SPEED_ACCEL_MAX_MPH_PER_S * SPEED_DT_S;
    ramped_speed_mph =
        fmaxf(0.0f, clampf(requested_speed, ramped_speed_mph - step, ramped_speed_mph + step));
    float duty = speed_mph_to_pwm_percent(ramped_speed_mph) / 100.0f;
    if (closed_loop && ramped_speed_mph > 0.0f && !BENCH_MODE) {
        duty += pid_update(&speed_pid, ramped_speed_mph, state.speed_mph, SPEED_DT_S);
    } else {
        pid_reset(&speed_pid);
    }
    duty                        = clampf(duty, 0.0f, 1.0f);
    state.throttle_duty_percent = duty * 100.0f;
    hal_throttle_pwm_set(duty);
    if (duty > 0.0f) {
        throttle_seen       = true;
        last_throttle_on_us = now_us;
    }
}

// Whether the vehicle may be moving, for the failsafe: a wheel turning, or
// throttle on now or within FAILSAFE_THROTTLE_RECENT_US.
static bool vehicle_may_be_moving(uint32_t now_us) {
    for (uint32_t i = 0u; i < RPM_WHEEL_COUNT; i++) {
        if (state.wheel_rpm[i] > FAILSAFE_MOVING_RPM) return true;
    }
    if (state.throttle_duty_percent > 0.0f) return true;
    return throttle_seen && (uint32_t)(now_us - last_throttle_on_us) < FAILSAFE_THROTTLE_RECENT_US;
}

void vehicle_update(uint32_t now_us) {
    if (command_seen && (uint32_t)(now_us - last_message_us) > USB_COMMAND_TIMEOUT_US) {
        link_expired = true;
    }
    const bool link_active    = command_seen && !link_expired;
    const bool command_active = link_active && !failsafe_requested;
    brake_count_steps(now_us);
    rpm_read_all(state.wheel_rpm, now_us);

    const float rear_average_rpm = 0.5f * (state.wheel_rpm[WHEEL_BR] + state.wheel_rpm[WHEEL_BL]);
    state.speed_mph              = rpm_to_mps(rear_average_rpm) * METERS_PER_SECOND_TO_MPH;

    state.steering_voltage        = hal_adc_voltage(PIN_ADC_STEER, ADC_CH_STEER);
    state.brake_voltage           = hal_adc_voltage(PIN_ADC_BRAKE, ADC_CH_BRAKE);
    const bool steering_sensor_ok = state.steering_voltage >= STEER_SENSOR_FAULT_V_MIN &&
                                    state.steering_voltage <= STEER_SENSOR_FAULT_V_MAX;
    const bool brake_sensor_ok    = state.brake_voltage >= BRAKE_SENSOR_FAULT_V_MIN &&
                                    state.brake_voltage <= BRAKE_SENSOR_FAULT_V_MAX;

    // The clutches are the only thing holding the steering wheel and brake
    // pedal. Released until the first command so both can be moved by hand;
    // from then on engaged until reset, including after comms are lost. In
    // bench mode they can also be released them on request (clutch messages).
    const bool was_engaged = clutches_engaged;
    clutches_engaged       = command_seen && clutches_requested;
    hal_clutches_set(clutches_engaged);
    if (STEER_AUTO_ZERO && (!clutches_engaged || !was_engaged)) {
        steer_zeroed = false;
        steer_steady = false;
    }

    // Engaging can shift the motor against the wheel, so steering is zeroed
    // after every engage, taking the wheels as straight ahead. The reading must be
    // valid and hold within STEER_ZERO_STEADY_V for STEER_ZERO_SETTLE_US first,
    // so a clutch still settling or a sensor supply still coming up can't set
    // it.
    if (STEER_AUTO_ZERO && clutches_engaged && !steer_zeroed) {
        if (!steering_sensor_ok) {
            steer_steady = false;
        } else if (!steer_steady ||
                   fabsf(state.steering_voltage - steer_steady_voltage) > STEER_ZERO_STEADY_V) {
            steer_steady          = true;
            steer_steady_voltage  = state.steering_voltage;
            steer_steady_since_us = now_us;
        } else if ((uint32_t)(now_us - steer_steady_since_us) >= STEER_ZERO_SETTLE_US &&
                   state.steering_voltage >= STEER_ZERO_V_MIN &&
                   state.steering_voltage <= STEER_ZERO_V_MAX) {
            // Out of that range the window could reach the sensor's wrap: stay
            // unzeroed (see STEER_WRAP_MARGIN_V).
            steer_zero_voltage = state.steering_voltage;
            steer_trim_deg     = 0.0f;
            steer_zeroed       = true;
        }
    }
    // Until zeroed the steering axis counts as
    // uncalibrated: held, throttle blocked.
    steering.calibrated = STEER_CALIBRATED != 0u && steer_zeroed;
    state.steering_deg =
        steer_zeroed ? (state.steering_voltage - steer_zero_voltage) / STEER_SENSOR_V_PER_DEG
                     : 0.0f;
    // Until the auto-calibration has set 100% (never, in the bench and
    // calibration modes) the brake reads as 0%.
    state.brake_percent = brake.calibrated
                              ? sensor_value(state.brake_voltage, brake_rest_v, brake_full_v, 0.0f,
                                             BRAKE_PERCENT_DENOMINATOR)
                              : 0.0f;
    const bool steer_at_limit = steer_zeroed && (state.steering_deg >= STEER_ANGLE_MAX_DEG ||
                                                 state.steering_deg <= STEER_ANGLE_MIN_DEG);
    brake_hwm_sample(now_us, state.brake_voltage, brake_sensor_ok);
    // Released: the pedal is at rest. Its averaged reading is 0%, and the
    // travel count starts from wherever the clutches next engage.
    if (!clutches_engaged) {
        brake_rest_valid  = brake_average_v(&brake_rest_v);
        brake_steps       = 0.0f;
        state.brake_steps = 0;
    }

    if (!command_active) {
        state.target_speed_mph = 0.0f;
        state.target_steering_deg =
            clampf(state.steering_deg, STEER_ANGLE_MIN_DEG, STEER_ANGLE_MAX_DEG);
        update_throttle(now_us, 0.0f, false);  // ramps down (SPEED_ACCEL_MAX_MPH_PER_S)
        axis_hold(&steering, state.steering_deg);

        if (!command_seen) {
            state.target_brake_percent =
                clampf(state.brake_percent, 0.0f, BRAKE_PERCENT_DENOMINATOR);
            axis_hold(&brake, state.brake_percent);
        } else {
            // Comms lost or failsafe requested. If the vehicle may be moving,
            // ramp the brake to the failsafe level, starting from whichever is
            // higher so braking already applied is never eased off. Standing
            // still, the brake stays at its last commanded level until a
            // wheel turns (FAILSAFE_MOVING_RPM).
            if (!failsafe_active) {
                failsafe_active  = true;
                failsafe_braking = false;
            }
            if (!failsafe_braking && vehicle_may_be_moving(now_us)) {
                failsafe_braking  = true;
                failsafe_start_us = now_us;
                brake_hwm_rearm();  // a fresh window for the failsafe push
                failsafe_start_brake =
                    clampf(fmaxf(state.target_brake_percent, state.brake_percent), 0.0f,
                           BRAKE_FAILSAFE_PERCENT);
            }
            if (failsafe_braking) {
                const float ramp = clampf(
                    (float)(uint32_t)(now_us - failsafe_start_us) / (float)BRAKE_FAILSAFE_RAMP_US,
                    0.0f, 1.0f);
                state.target_brake_percent =
                    failsafe_start_brake + (BRAKE_FAILSAFE_PERCENT - failsafe_start_brake) * ramp;
                // Latch once complete so the 32-bit timer wrapping can't restart the ramp.
                if (ramp >= 1.0f) failsafe_start_brake = BRAKE_FAILSAFE_PERCENT;
            }
            // The open-loop bench brake has no limits to ramp against, and the
            // calibration mode never drives the brake: hold it.
            if (BENCH_MODE || CALIBRATE_MODE) {
                axis_hold(&brake, state.brake_percent);
            } else {
                update_brake(now_us, brake_sensor_ok, command_active);
            }
        }
    } else {
        failsafe_active  = false;
        failsafe_braking = false;

        // Never drive against the brake, or without working brake and
        // steering: invalid readings block throttle until they recover,
        // latched faults until reset, and an uncalibrated axis always.
        // Bench mode keeps only the brake interlock (and the comms
        // timeout above); calibration mode never applies throttle.
        const bool throttle_blocked =
            CALIBRATE_MODE || state.target_brake_percent > BRAKE_THROTTLE_INTERLOCK_PERCENT ||
            (!BENCH_MODE && (!brake.calibrated || !brake_sensor_ok || brake.faults != 0u ||
                             !steering.calibrated || !steering_sensor_ok || steering.faults != 0u));
        update_throttle(now_us, throttle_blocked ? 0.0f : state.target_speed_mph, true);

        if (BENCH_MODE) {
            update_steering_open_loop(now_us);
            update_brake_open_loop(now_us);
        } else if (CALIBRATE_MODE) {
            update_steering_open_loop(now_us);
            axis_hold(&brake, state.brake_percent);
        } else {
            update_steering(now_us, steering_sensor_ok);
            update_brake(now_us, brake_sensor_ok, command_active);
        }
    }

    // Also set while the high-watermark filter or the temporary hard limit
    // (BRAKE_SENSOR_V_HARD_MAX) has stopped the brake pushing.
    const bool brake_at_limit =
        (brake.calibrated &&
         (state.brake_percent >= BRAKE_PERCENT_DENOMINATOR || state.brake_percent <= 0.0f)) ||
        brake_hwm.blocked || state.brake_voltage >= BRAKE_SENSOR_V_HARD_MAX;

    state.status = (command_active ? VEHICLE_STATUS_COMMAND_ACTIVE : 0u) |
                   (steering_sensor_ok ? VEHICLE_STATUS_STEER_SENSOR_OK : 0u) |
                   (brake_sensor_ok ? VEHICLE_STATUS_BRAKE_SENSOR_OK : 0u) |
                   (steer_at_limit ? VEHICLE_STATUS_STEER_AT_LIMIT : 0u) |
                   (brake_at_limit ? VEHICLE_STATUS_BRAKE_AT_LIMIT : 0u) |
                   (failsafe_braking ? VEHICLE_STATUS_FAILSAFE_BRAKING : 0u) |
                   (link_active ? VEHICLE_STATUS_HOST_LINK_ACTIVE : 0u) |
                   ((link_active && failsafe_requested) ? VEHICLE_STATUS_FAILSAFE_REQUESTED : 0u) |
                   steering.faults | brake.faults |
                   (steering.calibrated ? 0u : VEHICLE_STATUS_STEER_UNCALIBRATED) |
                   (brake.calibrated ? 0u : VEHICLE_STATUS_BRAKE_UNCALIBRATED) |
                   (BENCH_MODE ? VEHICLE_STATUS_BENCH_MODE : 0u) |
                   (clutches_engaged ? VEHICLE_STATUS_CLUTCHES_ENGAGED : 0u);
}

const vehicle_state_t* vehicle_state(void) { return &state; }
