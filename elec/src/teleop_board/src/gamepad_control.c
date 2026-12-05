#include "gamepad_control.h"

#include <math.h>
#include <stdbool.h>
#include <string.h>

#include "config.h"
#include "gamepad.h"
#include "hal.h"
#include "protocol.h"
#include "vehicle.h"

// The Pi's controls.py, bench firmware path. Names are by position:
#define BTN_ARM        GAMEPAD_BTN_START  // Options
#define BTN_DISARM     GAMEPAD_BTN_EAST   // Circle, held
#define BTN_LIMIT_UP   GAMEPAD_BTN_DPAD_UP
#define BTN_LIMIT_DOWN GAMEPAD_BTN_DPAD_DOWN
#define BTN_CLUTCH     GAMEPAD_BTN_SELECT  // Share / Create

#define MAX_BRAKE_PERCENT               100.0f
#define FAILSAFE_REASON_CONTROLLER_LOST 1u

// Vibration cues, as in controls.py: (milliseconds, strength) pulses with
// RUMBLE_GAP_MS between them. "limit" is new: with no screen, it ticks once
// per speed-limit step.
typedef struct {
    uint16_t ms;
    float strength;
} pulse_t;

#define RUMBLE_GAP_MS 150u
static const pulse_t CUE_READY[]  = {{150u, 0.5f}, {150u, 0.5f}};
static const pulse_t CUE_ARM[]    = {{400u, 1.0f}};
static const pulse_t CUE_DISARM[] = {{150u, 0.35f}};
static const pulse_t CUE_LIMIT[]  = {{60u, 0.3f}};

#define RUMBLE_QUEUE 16u
static pulse_t rumble_queue[RUMBLE_QUEUE];  // gaps are strength 0
static uint8_t rumble_head, rumble_count;
static uint32_t rumble_step_start_us;
static bool rumble_playing;

static uint32_t last_command_us;
static bool ever_connected;
static bool armed;
// Starts engaged, which is what the firmware does on the first command.
static bool clutches_engaged = true;
static float speed_limit_mph = GAMEPAD_SPEED_LIMIT_START_MPH;
static uint16_t previous_buttons;
static bool cue_ready_state;
static bool cue_armed_state;

static float clampf(float value, float low, float high) {
    if (value < low) return low;
    if (value > high) return high;
    return value;
}

static float deadzone(float value, float zone) {
    const float magnitude = fabsf(value);
    if (magnitude <= zone) return 0.0f;
    const float scaled = fminf(1.0f, (magnitude - zone) / (1.0f - zone));
    return value > 0.0f ? scaled : -scaled;
}

#define MPH_TO_METERS_PER_SECOND 0.44704f

static void send_packet(uint8_t type, const uint8_t* payload, uint8_t length, uint32_t now_us) {
    proto_packet_t packet;
    memset(&packet, 0, sizeof(packet));
    packet.type   = type;
    packet.length = length;
    memcpy(packet.payload, payload, length);
    vehicle_accept_packet(&packet, now_us);
}

static void send_command(float steering_deg, float speed_mph, float bench_brake_percent,
                         uint32_t now_us) {
    uint8_t payload[PROTO_DRIVE_PAYLOAD];
    proto_put_f32(&payload[0], steering_deg);
    proto_put_f32(&payload[4],
                  clampf(speed_mph, 0.0f, SPEED_COMMAND_MAX_MPH) * MPH_TO_METERS_PER_SECOND);
    // The bench firmware reads the brake as a signed motor rate.
    proto_put_f32(&payload[8], bench_brake_percent / 100.0f);
    send_packet(PROTO_TYPE_DRIVE, payload, sizeof(payload), now_us);
}

static void rumble_cue(const pulse_t* pulses, uint8_t count) {
    for (uint8_t i = 0; i < count; ++i) {
        // Each pulse takes a slot, plus one for the gap after it.
        if (rumble_count + 2u > RUMBLE_QUEUE) return;
        rumble_queue[(rumble_head + rumble_count++) % RUMBLE_QUEUE] = pulses[i];
        rumble_queue[(rumble_head + rumble_count++) % RUMBLE_QUEUE] =
            (pulse_t){RUMBLE_GAP_MS, 0.0f};
    }
}
#define RUMBLE_CUE(cue) rumble_cue((cue), (uint8_t)(sizeof(cue) / sizeof((cue)[0])))

static void rumble_update(uint32_t now_us) {
    if (rumble_playing &&
        (uint32_t)(now_us - rumble_step_start_us) >= rumble_queue[rumble_head].ms * 1000u) {
        rumble_head = (uint8_t)((rumble_head + 1u) % RUMBLE_QUEUE);
        --rumble_count;
        rumble_playing = false;
    }
    if (!rumble_playing && rumble_count > 0u) {
        rumble_playing       = true;
        rumble_step_start_us = now_us;
    }
    gamepad_set_rumble(rumble_playing ? rumble_queue[rumble_head].strength : 0.0f);
}

// controls.py's RumbleCues: "ready" once connected and the firmware accepts
// commands, then "arm" and "disarm" as arming changes.
static void update_cues(bool connected) {
    const bool vehicle_ready = (vehicle_state()->status & VEHICLE_STATUS_COMMAND_ACTIVE) != 0u;
    const bool ready         = connected && vehicle_ready;
    if (ready && !cue_ready_state) RUMBLE_CUE(CUE_READY);
    if (connected && armed != cue_armed_state) {
        if (armed)
            RUMBLE_CUE(CUE_ARM);
        else
            RUMBLE_CUE(CUE_DISARM);
    }
    cue_ready_state = ready;
    cue_armed_state = armed && connected;
}

// No screen: the lightbar shows arming (red armed, blue disarmed) and the
// board LED shows the controller (off: none, on: connected, blinking: armed).
static void update_indicators(bool connected, uint32_t now_us) {
    if (armed)
        gamepad_set_lightbar(255u, 0u, 0u);
    else
        gamepad_set_lightbar(0u, 0u, 64u);
    const bool blink_on = ((now_us / 125000u) & 1u) != 0u;
    hal_led_set(connected && (!armed || blink_on));
}

static void update_command(const gamepad_state_t* pad, uint32_t now_us) {
    if (!pad->connected) {
        armed            = false;
        previous_buttons = 0u;
        // Like teleop.py, ask for failsafe braking while the controller is
        // gone. Nothing is sent before it first connects, so the clutches
        // stay released until then, as at power-up.
        if (ever_connected) {
            const uint8_t reason = FAILSAFE_REASON_CONTROLLER_LOST;
            send_packet(PROTO_TYPE_FAILSAFE, &reason, 1u, now_us);
        }
        return;
    }
    ever_connected = true;

    const uint16_t pressed = pad->buttons & (uint16_t)~previous_buttons;
    previous_buttons       = pad->buttons;
    const float throttle   = deadzone(fmaxf(0.0f, pad->throttle), GAMEPAD_TRIGGER_DEADZONE);
    const float brake =
        deadzone(fmaxf(0.0f, pad->brake), GAMEPAD_TRIGGER_DEADZONE) * MAX_BRAKE_PERCENT;

    // Arming is refused unless the throttle trigger is released.
    if (pad->buttons & BTN_DISARM) {
        armed = false;
    } else if ((pressed & BTN_ARM) && throttle <= GAMEPAD_TRIGGER_DEADZONE) {
        armed = true;
    }
    const float previous_limit = speed_limit_mph;
    if (pressed & BTN_LIMIT_UP) {
        speed_limit_mph = fminf(SPEED_COMMAND_MAX_MPH, speed_limit_mph + GAMEPAD_SPEED_STEP_MPH);
    }
    if (pressed & BTN_LIMIT_DOWN) {
        speed_limit_mph = fmaxf(GAMEPAD_SPEED_STEP_MPH, speed_limit_mph - GAMEPAD_SPEED_STEP_MPH);
    }
    if (speed_limit_mph != previous_limit) RUMBLE_CUE(CUE_LIMIT);
    if (pressed & BTN_CLUTCH) {
        clutches_engaged     = !clutches_engaged;
        const uint8_t engage = clutches_engaged ? 1u : 0u;
        send_packet(PROTO_TYPE_CLUTCH, &engage, 1u, now_us);
    }

    // Positive steering angle is a left turn, and pushing the stick left
    // gives a negative X.
    const float steer_sign = GAMEPAD_INVERT_STEERING ? -1.0f : 1.0f;
    const float steering =
        -steer_sign * deadzone(pad->steer, GAMEPAD_STICK_DEADZONE) * GAMEPAD_MAX_STEER_DEG;
    // Right stick: brake motor rate, up toward applied.
    const float bench_brake =
        deadzone(pad->brake_stick, GAMEPAD_STICK_DEADZONE) * MAX_BRAKE_PERCENT;
    // Either brake input cuts throttle (the firmware's interlock only sees
    // the stick).
    const bool throttle_cut = !armed || brake > BRAKE_THROTTLE_INTERLOCK_PERCENT ||
                              bench_brake > BRAKE_THROTTLE_INTERLOCK_PERCENT;
    send_command(steering, throttle_cut ? 0.0f : throttle * speed_limit_mph, bench_brake, now_us);
}

void gamepad_control_init(void) {
    gamepad_init();
    last_command_us = hal_time_us();
}

void gamepad_control_update(uint32_t now_us) {
    gamepad_task(now_us);
    const gamepad_state_t pad = gamepad_state(now_us);
    if ((uint32_t)(now_us - last_command_us) >= GAMEPAD_COMMAND_PERIOD_US) {
        last_command_us = now_us;
        update_command(&pad, now_us);
        update_cues(pad.connected);
    }
    rumble_update(now_us);
    update_indicators(pad.connected, now_us);
}
