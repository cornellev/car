// igvc peripheral controller, ported from merceves (erica/merceves, elec/src/merceves)
// drives 2x BLD-510B (shared speed), steers a DM542T stepper open loop by relative step counts,
// and takes plain text commands over usb. see README.md

#include <array>
#include <cmath>
#include <cstdint>
#include <cstdio>
#include <limits>
#include <optional>

#include "bldc_direction.hpp"
#include "common/interval.hpp"
#include "config.hpp"
#include "hardware/clocks.h"
#include "hardware/irq.h"
#include "hardware/pwm.h"
#include "pico/stdlib.h"
#include "steering_motion.hpp"
#include "steering_pulses.hpp"

namespace {

// ---- tuning ----

constexpr float DRIVETRAIN_PWM_FREQ_HZ = 2'000.0f;  // BLD-510B SV takes 1-2 kHz PWM
// how long a motor sits at zero before its direction flips. not measured: raise it if the car
// still rolls when F/R changes
constexpr uint32_t BLDC_REVERSE_DWELL_MS = 1'000;

constexpr float STEPPER_MAX_FREQ_HZ = 17'500.0f;
constexpr float STEPPER_ACCELERATION = 40'000.0f;  // steps/s^2; applies to acceleration and braking
constexpr uint STEPPER_PULSE_US = 3;  // DM542T: pulse high and low must each last at least 2.5 us
constexpr uint STEPPER_DIR_SETUP_US = 5;     // DM542T: dir must lead the pulse edge by at least 5 us
constexpr uint STEPPER_ENABLE_SETUP_US = 5;  // DM542T: enable must lead dir by at least 5 us
// DM542T: enable at least 200 ms before the first pulse
constexpr uint32_t STEPPER_ENABLE_SETTLE_MS = 200;

constexpr uint STEERING_PWM_CLKDIV = SYS_CLK_HZ / 1'000'000;  // 1 count = 1 us, as SteeringPulses expects
constexpr uint16_t STEERING_IDLE_US = 1'000;        // while holding, re-plan every 1 ms
constexpr uint16_t STEERING_MAX_PERIOD_US = 65'000;  // longest step interval the 16-bit counter allows

constexpr uint32_t TELEMETRY_PERIOD_MS = 100;

static_assert(STEPPER_ACCELERATION > 0.0f);
static_assert(STEPPER_MAX_FREQ_HZ > 0.0f);
static_assert(STEPPER_MAX_FREQ_HZ * (2 * STEPPER_PULSE_US) < 1'000'000.0f);
static_assert(SYS_CLK_HZ % 1'000'000 == 0 && STEERING_PWM_CLKDIV <= 255, "steering PWM needs a whole-us clock");
// dir is set at the wrap that starts a pulse's period, so the shortest period minus the pulse
// is the least setup time it gets. enable goes on a whole settle time before the first pulse
static_assert(1'000'000.0f / STEPPER_MAX_FREQ_HZ - STEPPER_PULSE_US >= STEPPER_DIR_SETUP_US);
static_assert(STEPPER_ENABLE_SETTLE_MS * 1000 >= STEPPER_ENABLE_SETUP_US);

constexpr uint32_t DRIVETRAIN_WRAP = static_cast<uint32_t>(SYS_CLK_HZ / DRIVETRAIN_PWM_FREQ_HZ) - 1;
static_assert(DRIVETRAIN_WRAP <= std::numeric_limits<uint16_t>::max(),
              "drivetrain PWM frequency too low for clkdiv = 1");

uint32_t now_ms() { return to_ms_since_boot(get_absolute_time()); }

// ---- steering stepper ----

// shared between the main loop and the steering interrupt; see SteeringIrqBlock
SteeringMotion steering_motion(STEPPER_MAX_FREQ_HZ, STEPPER_ACCELERATION);
SteeringPulses steering_pulses(steering_motion, STEPPER_PULSE_US, STEERING_IDLE_US, STEERING_MAX_PERIOD_US);

// keeps the steering interrupt out while the main loop changes state it shares. don't nest
class SteeringIrqBlock {
public:
    SteeringIrqBlock() { irq_set_enabled(PWM_DEFAULT_IRQ_NUM(), false); }
    ~SteeringIrqBlock() { irq_set_enabled(PWM_DEFAULT_IRQ_NUM(), true); }
    SteeringIrqBlock(const SteeringIrqBlock&) = delete;
    SteeringIrqBlock& operator=(const SteeringIrqBlock&) = delete;
};

bool steering_pwm_running() {
    return pwm_hw->slice[pwm_gpio_to_slice_num(kSteering.pulse)].csr & PWM_CH0_CSR_EN_BITS;
}

// runs at every wrap of the steering PWM slice, right as that period's pulse (if any) ends.
// it has until the next wrap (at least 1 / STEPPER_MAX_FREQ_HZ) to load the period after
void on_steering_wrap() {
    const uint slice = pwm_gpio_to_slice_num(kSteering.pulse);
    pwm_clear_irq(slice);

    const SteeringPulses::Wrap wrap = steering_pulses.on_wrap();
    if (wrap.direction_now != 0) {
        gpio_put(kSteering.dir, wrap.direction_now < 0);
    }
    pwm_set_wrap(slice, wrap.next.top);
    pwm_set_chan_level(slice, pwm_gpio_to_channel(kSteering.pulse), wrap.next.level);

    if (steering_pulses.drained()) {
        pwm_set_enabled(slice, false);
        gpio_put(kSteering.enable, 0);
    }
}

// pulse comes from the PWM, one period per step (see SteeringPulses); dir and enable are plain outputs
void init_motor(const SteeringMotor& motor) {
    for (const uint pin : {motor.enable, motor.dir}) {
        gpio_init(pin);
        gpio_put(pin, 0);
        gpio_set_dir(pin, GPIO_OUT);
    }

    const uint slice = pwm_gpio_to_slice_num(motor.pulse);
    hard_assert(slice < NUM_PWM_SLICES);
    const SteeringPulses::Period idle = steering_pulses.idle();
    const bool on_a = pwm_gpio_to_channel(motor.pulse) == PWM_CHAN_A;
    pwm_config cfg = pwm_get_default_config();
    pwm_config_set_clkdiv_int(&cfg, STEERING_PWM_CLKDIV);
    pwm_config_set_wrap(&cfg, idle.top);
    pwm_config_set_output_polarity(&cfg, on_a, !on_a);  // high once the counter reaches level, so pulses end at the wrap
    pwm_init(slice, &cfg, false);
    pwm_set_gpio_level(motor.pulse, idle.level);
    gpio_set_function(motor.pulse, GPIO_FUNC_PWM);

    pwm_clear_irq(slice);
    pwm_set_irq_enabled(slice, true);
    irq_set_exclusive_handler(PWM_DEFAULT_IRQ_NUM(), on_steering_wrap);
    irq_set_priority(PWM_DEFAULT_IRQ_NUM(), PICO_HIGHEST_IRQ_PRIORITY);  // ahead of usb, so it never misses a wrap
    irq_set_enabled(PWM_DEFAULT_IRQ_NUM(), true);
}

// Caller holds SteeringIrqBlock while changing shared pulse state.
void run_steering() {
    if (!gpio_get_out_level(kSteering.enable)) {
        // enable the driver right away, even for a centered target, and hold off stepping until it
        // settles. it then stays enabled to hold position until an X command stops steering
        gpio_put(kSteering.enable, 1);
        steering_pulses.resume(STEPPER_ENABLE_SETTLE_MS * 1000 / STEERING_IDLE_US);
    } else {
        steering_pulses.resume();
    }
    if (!steering_pwm_running()) {
        // both registers hold an idle period, which is where SteeringPulses starts from
        const uint slice = pwm_gpio_to_slice_num(kSteering.pulse);
        const SteeringPulses::Period idle = steering_pulses.idle();
        pwm_set_wrap(slice, idle.top);
        pwm_set_gpio_level(kSteering.pulse, idle.level);
        pwm_set_counter(slice, 0);
        pwm_clear_irq(slice);
        pwm_set_enabled(slice, true);
    }
}

// positive turns right, negative left, relative to wherever the current move ends
void steer_by(int32_t steps) {
    const SteeringIrqBlock block;
    steering_motion.move_by(steps);
    run_steering();
}

// the at most two pulses already loaded into the PWM still go out, then the interrupt
// disables the driver, so the counted position stays exact
void stop_steering() {
    const SteeringIrqBlock block;
    steering_pulses.stop();
}

// ---- BLD-510B drivetrain ----

std::array<BldcDirection, kDrivetrain.size()> drivetrain_direction{
    BldcDirection{BLDC_REVERSE_DWELL_MS}, BldcDirection{BLDC_REVERSE_DWELL_MS}};

void set_fr(const DrivetrainMotor& motor, bool reverse) {
    gpio_put(motor.fr, (reverse != motor.inverted) ? kBldcReverseLevel : !kBldcReverseLevel);
}

void set_running(const DrivetrainMotor& motor, bool run) {
    gpio_put(motor.en, run ? kBldcRunLevel : !kBldcRunLevel);
}

// starts stopped, forward, brake released, at 0% duty
void init_motor(const DrivetrainMotor& motor) {
    gpio_init(motor.en);
    set_running(motor, false);
    gpio_set_dir(motor.en, GPIO_OUT);

    gpio_init(motor.bk);
    gpio_put(motor.bk, !kBldcBrakeLevel);
    gpio_set_dir(motor.bk, GPIO_OUT);

    gpio_init(motor.fr);
    set_fr(motor, false);
    gpio_set_dir(motor.fr, GPIO_OUT);

    const uint slice = pwm_gpio_to_slice_num(motor.sv);
    // The shared SDK mapper can return slices beyond this chip's PWM array.
    hard_assert(slice < NUM_PWM_SLICES);
    pwm_config cfg = pwm_get_default_config();
    pwm_config_set_wrap(&cfg, DRIVETRAIN_WRAP);
    pwm_init(slice, &cfg, false);
    pwm_set_gpio_level(motor.sv, 0);
    gpio_set_function(motor.sv, GPIO_FUNC_PWM);
    pwm_set_enabled(slice, true);
}

// [-1.0, 1.0], the same for every motor; the sign picks F/R, the magnitude maps linearly onto duty.
// the driver stops the motor under about 6% duty (0.3 V of 5 V)
void drive(float speed) {
    const uint32_t now = now_ms();
    for (size_t i = 0; i < kDrivetrain.size(); i++) {
        const DrivetrainMotor& motor = kDrivetrain[i];
        const BldcDirection::Output out = drivetrain_direction[i].update(speed, now);
        // BldcDirection only flips direction after duty has sat at zero, so F/R never changes under power
        set_fr(motor, out.reverse);
        // level = wrap + 1 holds the output high the whole period
        pwm_set_gpio_level(motor.sv, static_cast<uint16_t>(out.duty * (DRIVETRAIN_WRAP + 1)));
        set_running(motor, true);
    }
}

// cuts the duty and lets the motors coast (EN off), which also clears a driver alarm
void stop_drivetrain() {
    const uint32_t now = now_ms();
    for (size_t i = 0; i < kDrivetrain.size(); i++) {
        pwm_set_gpio_level(kDrivetrain[i].sv, 0);
        set_running(kDrivetrain[i], false);
        drivetrain_direction[i].stopped(now);
    }
}

void stop_all() {
    stop_steering();
    stop_drivetrain();
}

// ---- serial protocol ----
// plain ascii lines, ended by '\n' (a '\r' is ignored). no framing or checksums
//   host -> pico
//     D <speed>   drivetrain speed [-1, 1], shared by both motors. send at least every
//                 COMMAND_TIMEOUT_MS or the drivetrain coasts to a stop
//     S <steps>   turn the steering by this many stepper pulses: positive right, negative left.
//                 relative to where the current move ends, so moves add up. never resend one
//     X           stop: drivetrain coasts, steering drops the rest of its move and disables
//   every valid command refreshes the timeout. anything else is answered with "E <line>"
//   pico -> host, every TELEMETRY_PERIOD_MS:
//     T <position> <remaining> <link>
//       position:  steering pulses sent since boot, positive right (counted, not measured)
//       remaining: pulses left in the current move
//       link:      1 while commands are arriving, 0 after a timeout

constexpr size_t MAX_LINE_LEN = 32;           // longer lines are garbage and get dropped
constexpr uint32_t COMMAND_TIMEOUT_MS = 200;  // stop the drivetrain if no valid command arrives for this long

// if the host isn't reading, the line (or its end) is dropped instead of blocking; see CMakeLists.txt
void send_telemetry(bool commands_arriving) {
    int32_t position;
    int32_t remaining;
    {
        const SteeringIrqBlock block;
        position = steering_pulses.position();
        remaining = steering_motion.target() - position;
    }
    printf("T %ld %ld %d\n", static_cast<long>(position), static_cast<long>(remaining), commands_arriving ? 1 : 0);
}

// hand-rolled because newlib's strtof and strtol pull in the heap, which the build forbids.
// text must be spaces, one number, then optional spaces

const char* skip_spaces(const char* text) {
    while (*text == ' ') text++;
    return text;
}

// [+-]digits[.digits], no exponent
std::optional<float> parse_float(const char* text) {
    text = skip_spaces(text);
    const bool negative = *text == '-';
    if (*text == '-' || *text == '+') text++;
    float value = 0.0f;
    float scale = 1.0f;
    bool digits = false;
    bool fraction = false;
    for (; (*text >= '0' && *text <= '9') || (*text == '.' && !fraction); text++) {
        if (*text == '.') {
            fraction = true;
            continue;
        }
        digits = true;
        if (fraction) {
            scale *= 0.1f;
            value += static_cast<float>(*text - '0') * scale;
        } else {
            value = value * 10.0f + static_cast<float>(*text - '0');
        }
    }
    if (!digits || *skip_spaces(text) != '\0' || !std::isfinite(value)) return std::nullopt;
    return negative ? -value : value;
}

// [+-]digits, within int32
std::optional<int32_t> parse_int(const char* text) {
    text = skip_spaces(text);
    const bool negative = *text == '-';
    if (*text == '-' || *text == '+') text++;
    int64_t value = 0;
    bool digits = false;
    for (; *text >= '0' && *text <= '9'; text++) {
        digits = true;
        value = value * 10 + (*text - '0');
        if (value > static_cast<int64_t>(std::numeric_limits<int32_t>::max()) + 1) return std::nullopt;
    }
    if (negative) value = -value;
    if (!digits || *skip_spaces(text) != '\0' || value > std::numeric_limits<int32_t>::max()) return std::nullopt;
    return static_cast<int32_t>(value);
}

// returns true if the line was a valid command, which is then applied
[[nodiscard]] bool handle_line(const char* line) {
    line = skip_spaces(line);
    const char cmd = *line;
    const char* args = cmd ? line + 1 : line;
    if (cmd == 'D' || cmd == 'd') {
        const std::optional<float> speed = parse_float(args);
        if (!speed) return false;
        drive(*speed);
        return true;
    }
    if (cmd == 'S' || cmd == 's') {
        const std::optional<int32_t> steps = parse_int(args);
        if (!steps) return false;
        steer_by(*steps);
        return true;
    }
    if (cmd == 'X' || cmd == 'x') {
        if (*skip_spaces(args) != '\0') return false;
        stop_all();
        return true;
    }
    return false;
}
}  // namespace

int main() {
    stdio_init_all();

    gpio_init(kStatusLed);
    gpio_set_dir(kStatusLed, GPIO_OUT);

    init_motor(kSteering);
    for (const DrivetrainMotor& motor : kDrivetrain) {
        init_motor(motor);
    }
    stop_all();

    cev::Interval telemetry{.period_ms = TELEMETRY_PERIOD_MS};

    std::array<char, MAX_LINE_LEN + 1> rx;
    size_t rx_len = 0;
    bool rx_overflow = false;
    absolute_time_t last_command = get_absolute_time();
    bool timed_out = true;

    while (true) {
        const int c = getchar_timeout_us(0);
        if (c == '\n') {
            rx[rx_len] = '\0';
            if (!rx_overflow && rx_len > 0) {
                if (handle_line(rx.data())) {
                    last_command = get_absolute_time();
                    timed_out = false;
                } else {
                    printf("E %s\n", rx.data());
                }
            }
            rx_len = 0;
            rx_overflow = false;
        } else if (c >= 0 && c != '\r') {
            if (rx_len < MAX_LINE_LEN) {
                rx[rx_len++] = static_cast<char>(c);
            } else {
                rx_overflow = true;
            }
        }

        // the drivetrain coasts; steering finishes the move it was given and holds there
        if (!timed_out && absolute_time_diff_us(last_command, get_absolute_time()) > COMMAND_TIMEOUT_MS * 1000) {
            stop_drivetrain();
            timed_out = true;
        }

        // sent whether or not commands are arriving
        if (telemetry.due()) {
            send_telemetry(!timed_out);
        }

        // led on while commands are arriving
        gpio_put(kStatusLed, !timed_out);
    }
}
