// igvc peripheral controller, ported from merceves (erica/merceves, elec/src/merceves)
// drives 2x BLD-510B (shared speed), steers with a DM542T stepper homed on an AS5600 encoder,
// and talks COBS frames over usb. see README.md

#include <algorithm>
#include <array>
#include <bit>
#include <cmath>
#include <cstdint>
#include <limits>
#include <optional>
#include <span>

#include "bldc_direction.hpp"
#include "cobs.hpp"
#include "common/interval.hpp"
#include "config.hpp"
#include "encoder_scale.hpp"
#include "hardware/adc.h"
#include "hardware/clocks.h"
#include "hardware/i2c.h"
#include "hardware/irq.h"
#include "hardware/pwm.h"
#include "pico/stdlib.h"
#include "steering_angle.hpp"
#include "steering_homing.hpp"
#include "steering_motion.hpp"
#include "steering_pulses.hpp"

namespace {

// ---- tuning ----

constexpr float DRIVETRAIN_PWM_FREQ_HZ = 2'000.0f;  // BLD-510B SV takes 1-2 kHz PWM
// how long a motor sits at zero before its direction flips. not measured: raise it if the car
// still rolls when F/R changes
constexpr uint32_t BLDC_REVERSE_DWELL_MS = 1'000;

constexpr float STEPPER_MAX_FREQ_HZ = 17'500.0f;
constexpr int32_t STEERING_HALF_RANGE_STEPS = 800;  // pulses from center to either limit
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
constexpr uint32_t ENCODER_SAMPLE_PERIOD_MS = 5;  // homing and SteeringAngle expect 5 ms samples
constexpr uint32_t ENCODER_STATUS_PERIOD_MS = 100;
constexpr uint ENCODER_ADC_SAMPLES = 8;  // averaged per sample

static_assert(STEERING_HALF_RANGE_STEPS > 0);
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

constexpr EncoderScale encoder_scale{.zpos = kEncoderZpos,
                                     .mpos = kEncoderMpos,
                                     .adc_at_zpos = kEncoderAdcAtZpos,
                                     .adc_at_mpos = kEncoderAdcAtMpos};
static_assert(kEncoderZpos >= 0 && kEncoderZpos < 4096 && kEncoderMpos >= 0 && kEncoderMpos < 4096);
// the AS5600 needs at least 18 degrees between ZPOS and MPOS
static_assert(encoder_scale.span() >= 4096 * 18 / 360, "encoder range under 18 degrees");
static_assert(kEncoderAdcAtZpos != kEncoderAdcAtMpos);

uint32_t now_ms() { return to_ms_since_boot(get_absolute_time()); }

// ---- steering stepper ----

// shared between the main loop and the steering interrupt; see SteeringIrqBlock
SteeringMotion steering_motion(STEERING_HALF_RANGE_STEPS, STEPPER_MAX_FREQ_HZ, STEPPER_ACCELERATION);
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
        // settles. it then stays enabled to hold position until a timeout stops steering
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

void steer_to(float position) {
    const SteeringIrqBlock block;
    steering_motion.set_target(position);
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

// ---- AS5600 encoder ----
// I2C programs the output range at boot (and again if the chip loses it), and polls STATUS.
// the angle itself is read from the analog OUT on the ADC

constexpr uint ENCODER_I2C_HZ = 100'000;
constexpr uint ENCODER_TIMEOUT_US = 1'000;  // per I2C operation
constexpr uint8_t ENCODER_ADDRESS = 0x36;
constexpr uint8_t ENCODER_REG_ZPOS = 0x01;  // ZPOS, then MPOS, 12 bits each, high byte first
constexpr uint8_t ENCODER_REG_CONF_LOW = 0x08;
constexpr uint8_t ENCODER_REG_STATUS = 0x0B;
constexpr uint8_t ENCODER_CONF_OUTS_MASK = 0x30;  // 00 = analog, full GND to VDD range
constexpr uint8_t ENCODER_STATUS_MAGNET = 0x20;   // MD; 0x10 is ML (too weak), 0x08 MH (too strong)
constexpr uint ENCODER_ADC_INPUT = kEncoderAdcPin - 26;

static_assert(kEncoderAdcPin >= 26 && kEncoderAdcPin <= 29, "OUT needs an ADC pin");

struct EncoderState {
    uint16_t adc = 0;
    uint16_t raw = 0;  // raw angle counts, from the ADC
    uint8_t status = 0;
    bool status_ok = false;   // the last STATUS read succeeded
    bool configured = false;  // ZPOS, MPOS and OUTS hold our values, as of the last check

    // trusted for homing and SteeringAngle
    [[nodiscard]] bool valid() const {
        return configured && status_ok && (status & ENCODER_STATUS_MAGNET);
    }
};

EncoderState encoder;

bool encoder_write(std::span<const uint8_t> bytes) {
    return i2c_write_timeout_us(i2c1, ENCODER_ADDRESS, bytes.data(), bytes.size(), false,
                                ENCODER_TIMEOUT_US) == static_cast<int>(bytes.size());
}

bool encoder_read(uint8_t reg, std::span<uint8_t> out) {
    return i2c_write_timeout_us(i2c1, ENCODER_ADDRESS, &reg, 1, true, ENCODER_TIMEOUT_US) == 1 &&
           i2c_read_timeout_us(i2c1, ENCODER_ADDRESS, out.data(), out.size(), false,
                               ENCODER_TIMEOUT_US) == static_cast<int>(out.size());
}

constexpr std::array<uint8_t, 4> encoder_range_bytes() {
    return {static_cast<uint8_t>(kEncoderZpos >> 8), static_cast<uint8_t>(kEncoderZpos & 0xFF),
            static_cast<uint8_t>(kEncoderMpos >> 8), static_cast<uint8_t>(kEncoderMpos & 0xFF)};
}

// true if ZPOS, MPOS and OUTS already hold our values
bool encoder_check_config() {
    std::array<uint8_t, 4> range{};
    std::array<uint8_t, 1> conf{};
    return encoder_read(ENCODER_REG_ZPOS, range) && range == encoder_range_bytes() &&
           encoder_read(ENCODER_REG_CONF_LOW, conf) && (conf[0] & ENCODER_CONF_OUTS_MASK) == 0;
}

// writes the range into the volatile registers (never burned to OTP) and selects the analog output.
// each write takes effect at the output at least 1 ms later
bool encoder_configure() {
    const auto range = encoder_range_bytes();
    std::array<uint8_t, 1> conf{};
    if (!encoder_write(std::array<uint8_t, 3>{ENCODER_REG_ZPOS, range[0], range[1]})) return false;
    sleep_ms(2);
    if (!encoder_write(std::array<uint8_t, 3>{ENCODER_REG_ZPOS + 2, range[2], range[3]})) return false;
    sleep_ms(2);
    if (!encoder_read(ENCODER_REG_CONF_LOW, conf)) return false;
    if (!encoder_write(std::array<uint8_t, 2>{
            ENCODER_REG_CONF_LOW, static_cast<uint8_t>(conf[0] & ~ENCODER_CONF_OUTS_MASK)})) {
        return false;
    }
    sleep_ms(2);
    return encoder_check_config();
}

void init_encoder() {
    i2c_init(i2c1, ENCODER_I2C_HZ);
    gpio_set_function(kEncoderSdaPin, GPIO_FUNC_I2C);
    gpio_set_function(kEncoderSclPin, GPIO_FUNC_I2C);
    gpio_pull_up(kEncoderSdaPin);
    gpio_pull_up(kEncoderSclPin);

    adc_init();
    adc_gpio_init(kEncoderAdcPin);
    adc_select_input(ENCODER_ADC_INPUT);
}

// reprograms the range if it was lost (e.g. the chip browned out, which resets it to OTP), and reads STATUS
void poll_encoder_status() {
    encoder.configured = encoder_check_config() || encoder_configure();
    std::array<uint8_t, 1> status{};
    encoder.status_ok = encoder_read(ENCODER_REG_STATUS, status);
    encoder.status = encoder.status_ok ? status[0] : 0;
}

void sample_encoder() {
    uint32_t sum = 0;
    for (uint i = 0; i < ENCODER_ADC_SAMPLES; i++) {
        sum += adc_read();
    }
    encoder.adc = static_cast<uint16_t>(sum / ENCODER_ADC_SAMPLES);
    encoder.raw = static_cast<uint16_t>(encoder_scale.raw_from_adc(encoder.adc));
}

SteeringHoming homing;
SteeringAngle steering_angle;

void update_homing() {
    const auto previous_state = homing.state;
    const SteeringIrqBlock block;
    const int direction = homing.update(now_ms(), encoder.raw, encoder.valid(), steering_pulses.drained());
    if (direction != 0) {
        steering_pulses.jog(direction);
        run_steering();
    } else {
        steering_pulses.stop();
        if (homing.state == SteeringHoming::State::ready) {
            steering_pulses.zero();
            if (previous_state != SteeringHoming::State::ready)
                steering_angle.reference(encoder.raw, now_ms());
        }
    }
}

// ---- serial protocol ----
// every frame is COBS-encoded and ends in a 0x00 byte, so a dropped byte only loses one frame
// decoded frame: [type u8][payload], all multi-byte values are little-endian
//   host -> pico  MSG_DRIVE      0x01  f32 steering position [-1, 1], f32 drivetrain speed [-1, 1]
//     steering: -1 = -half range, 0 = homed center, +1 = +half range
//   pico -> host  MSG_TELEMETRY  0x02  every TELEMETRY_PERIOD_MS, 16 bytes:
//     1  i32 steering pulses, relative to the latest homed center (boot until homing)
//     5  u16 encoder ADC reading
//     7  u16 encoder raw angle (0-4095), from the ADC
//     9  u8  AS5600 STATUS, 0 if the read failed
//     10 u8  flags: bit 0 STATUS read ok, bit 1 encoder range programmed, bit 2 commands arriving
//     11 u8  homing state, SteeringHoming::State
//     12 f32 steering degrees, positive left, NaN until homed or while the encoder is invalid

static_assert(std::endian::native == std::endian::little, "frames are little-endian, same as the RP2040");

constexpr uint8_t MSG_DRIVE = 0x01;
constexpr uint8_t MSG_TELEMETRY = 0x02;
constexpr size_t DRIVE_FRAME_LEN = 1 + 2 * sizeof(float);
constexpr size_t TELEMETRY_FRAME_LEN = 16;
constexpr size_t MAX_ENCODED_LEN = 32;     // longer frames are garbage and get dropped
constexpr uint32_t COMMAND_TIMEOUT_MS = 200;  // stop every motor if no valid command arrives for this long

float read_f32(std::span<const uint8_t, sizeof(float)> bytes) {
    std::array<uint8_t, sizeof(float)> raw;
    std::ranges::copy(bytes, raw.begin());
    return std::bit_cast<float>(raw);
}

template <class T>
void write_le(std::span<uint8_t> frame, size_t offset, T value) {
    std::ranges::copy(std::bit_cast<std::array<uint8_t, sizeof(T)>>(value), frame.begin() + offset);
}

// if the host isn't reading, the frame (or its end) is dropped instead of blocking; see CMakeLists.txt
void send_telemetry(bool commands_arriving) {
    std::array<uint8_t, TELEMETRY_FRAME_LEN> frame{MSG_TELEMETRY};
    int32_t position;
    {
        const SteeringIrqBlock block;
        position = steering_pulses.position();
    }
    write_le(frame, 1, position);
    write_le(frame, 5, encoder.adc);
    write_le(frame, 7, encoder.raw);
    frame[9] = encoder.status;
    frame[10] = static_cast<uint8_t>(encoder.status_ok | (encoder.configured << 1) | (commands_arriving << 2));
    frame[11] = static_cast<uint8_t>(homing.state);
    write_le(frame, 12, steering_angle.degrees());

    std::array<uint8_t, cobs::max_encoded_size(TELEMETRY_FRAME_LEN) + 1> encoded;
    size_t len = cobs::encode(frame, encoded);
    encoded[len++] = 0;

    // raw, since stdio would turn any 0x0A byte into 0x0D 0x0A
    stdio_put_string(reinterpret_cast<const char*>(encoded.data()), static_cast<int>(len), false, false);
}

// returns true if the frame was a valid drive command, which is then applied
[[nodiscard]] bool handle_frame(std::span<const uint8_t> encoded) {
    std::array<uint8_t, MAX_ENCODED_LEN> frame;
    const std::optional<size_t> len = cobs::decode(encoded, frame);
    if (len != DRIVE_FRAME_LEN || frame[0] != MSG_DRIVE) {
        return false;
    }

    const auto payload = std::span(frame).first<DRIVE_FRAME_LEN>();
    const float steering_position = read_f32(payload.subspan<1, sizeof(float)>());
    const float drivetrain_speed = read_f32(payload.subspan<1 + sizeof(float), sizeof(float)>());
    if (!std::isfinite(steering_position) || !std::isfinite(drivetrain_speed)) {
        return false;
    }

    // the first command of a session homes steering; the drivetrain stays off until it's done
    if (homing.state == SteeringHoming::State::idle) {
        steering_angle.reset();
        homing.start(now_ms());
    }
    if (homing.state != SteeringHoming::State::ready) return true;

    steer_to(steering_position);
    drive(drivetrain_speed);
    return true;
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

    init_encoder();
    poll_encoder_status();
    sample_encoder();

    cev::Interval telemetry{.period_ms = TELEMETRY_PERIOD_MS};
    cev::Interval encoder_sample{.period_ms = ENCODER_SAMPLE_PERIOD_MS};
    cev::Interval encoder_status{.period_ms = ENCODER_STATUS_PERIOD_MS};

    std::array<uint8_t, MAX_ENCODED_LEN> rx;
    size_t rx_len = 0;
    bool rx_overflow = false;
    absolute_time_t last_command = get_absolute_time();
    bool timed_out = true;

    while (true) {
        const int c = getchar_timeout_us(0);
        if (c >= 0) {
            if (c == 0) {
                if (!rx_overflow && handle_frame(std::span(rx).first(rx_len))) {
                    last_command = get_absolute_time();
                    timed_out = false;
                }
                rx_len = 0;
                rx_overflow = false;
            } else if (rx_len < rx.size()) {
                rx[rx_len++] = static_cast<uint8_t>(c);
            } else {
                rx_overflow = true;
            }
        }

        if (!timed_out && absolute_time_diff_us(last_command, get_absolute_time()) > COMMAND_TIMEOUT_MS * 1000) {
            stop_all();
            timed_out = true;
            homing.reset();
        }

        if (encoder_status.due()) {
            poll_encoder_status();
        }

        if (encoder_sample.due()) {
            sample_encoder();
            steering_angle.update(encoder.raw, encoder.valid(), now_ms());
            if (!timed_out && homing.active()) update_homing();
        }

        // sent whether or not commands are arriving, so the encoder can be read with the motors off
        if (telemetry.due()) {
            send_telemetry(!timed_out);
        }

        // led on while commands are arriving
        gpio_put(kStatusLed, !timed_out);
    }
}
