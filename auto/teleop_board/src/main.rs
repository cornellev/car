//! Drive the teleop board (elec/src/teleop_board) from ackermann commands on `cev/commands/control`.
//!
//! Commands arrive in radians (positive left) and m/s. The board closes its own steering and speed
//! loops, so this node only converts units, decides the brake (brake.rs), and relays telemetry:
//! back wheel rot/s and the steering angle in radians as protobuf, and every field as JSON on
//! `cev/teleop_board/telemetry`.
//!
//! Steering: the board works in steering-sensor volts from straight ahead (+ = left), not angles.
//! This node converts with one ratio, `--steer-volts-per-rad` (default
//! `STEER_VOLTS_PER_RAD_DEFAULT`, not yet measured: see there), both ways.
//!
//! What it sends, in order of precedence:
//! - nothing until telemetry from the last `MODE_MAX_AGE` shows the board in vehicle mode, the
//!   only one with every safety check on. In bench or calibration mode (left there by the Pi's
//!   bench tools) it asks the board to reboot into vehicle mode, which the board does once it is
//!   stopped with the brake released;
//! - nothing after the board restarted (its clutches released after this node saw them engaged:
//!   a reset, power loss, or a mode switch, including one this node asked for), because the next command engages them and the board
//!   takes wherever the wheels point as straight ahead. It waits for someone to straighten the
//!   wheels and publish anything on `cev/teleop_board/arm`, then for a stop command;
//! - nothing until the first command arrives (any message engages the clutches);
//! - failsafe requests once commands have stopped for `COMMAND_TIMEOUT`: the board ramps the
//!   throttle down and brakes if the car may be moving. If this node stops, the board's own 500 ms
//!   link timeout does the same;
//! - otherwise drive commands.
//!
//! If the port is open but no telemetry of this protocol arrives, it says the board probably needs
//! flashing (`just flash teleop_board`).
//!
//! Runs on any Linux (Jetson, Pi) or other host that has the board's USB serial port. On Linux,
//! building needs pkg-config and libudev (`apt install pkg-config libudev-dev`, as for
//! auto/teleop), and the user needs the port: `sudo usermod -aG dialout $USER`, then log in again.
//!
//! usage: teleop_board [--dry-run] [--steer-volts-per-rad V] [serial port]
//! Without a port it uses the USB device named "CEV Teleop Board" (the merceves board is a Pico
//! too, named "Pico"). On Linux its port is also
//! /dev/serial/by-id/usb-Raspberry_Pi_CEV_Teleop_Board_<serial>-if00.
//! --dry-run prints the commands instead of sending them.

mod brake;
mod protocol;

use std::io::Write;
use std::time::{Duration, Instant, SystemTime, UNIX_EPOCH};

use prost::Message;
use serde::Serialize;
use serialport::{SerialPort, SerialPortInfo, SerialPortType};

const ACKERMANN_KEY: &str = "cev/commands/control";
const ARM_KEY: &str = "cev/teleop_board/arm";
// The merceves node's keys. The rpm suffix stays; the field is revolutions per second.
const RIGHT_WHEEL_KEY: &str = "cev/sensors/wheels/right_rpm";
const LEFT_WHEEL_KEY: &str = "cev/sensors/wheels/left_rpm";
const STEERING_ANGLE_KEY: &str = "cev/sensors/steering/steering_angle";
const TELEMETRY_KEY: &str = "cev/teleop_board/telemetry";

/// Steering-sensor volts per radian of road-wheel angle. NOT MEASURED: this is what the board's
/// old "degrees" amounted to (0.006715 V per sensor degree, taken as one road-wheel degree), so
/// behaviour is unchanged from before. Measure it: command a few voltages, measure the road-wheel
/// angle, and pass the slope with --steer-volts-per-rad (or change this).
const STEER_VOLTS_PER_RAD_DEFAULT: f32 = 0.006_715 * (180.0 / std::f32::consts::PI);

const SEND_PERIOD: Duration = Duration::from_millis(20); // 50 Hz, well inside the board's 500 ms
const COMMAND_TIMEOUT: Duration = Duration::from_millis(300);
// Telemetry comes at 20 Hz; older than this, the brake decision treats the speed as unknown.
const TELEMETRY_MAX_AGE: Duration = Duration::from_millis(250);
// Older than this, the board's mode counts as unknown, and nothing is sent.
const MODE_MAX_AGE: Duration = Duration::from_secs(1);
const REOPEN_PERIOD: Duration = Duration::from_secs(1);
const MAX_FRAME_LEN: usize = 64; // longer runs without a 0x00 are garbage
const RASPBERRY_PI_USB_VID: u16 = 0x2E8A;
// The board's USB product string (USBD_PRODUCT in its CMakeLists.txt). Linux's udev may report
// it with underscores for spaces.
const BOARD_USB_PRODUCT: &str = "cev teleop board";
// Open this long with no valid telemetry: the board probably runs other firmware.
const NO_TELEMETRY_WARNING: Duration = Duration::from_secs(2);
// How often to ask a board in bench or calibration mode to go back to vehicle mode.
const MODE_REQUEST_PERIOD: Duration = Duration::from_secs(1);
const WHEEL_BR: usize = 2;
const WHEEL_BL: usize = 3;

#[derive(Debug, Clone, Copy)]
struct AckermannCommand {
    steering_angle: f64,
    speed: f64,
}

fn now_ns() -> u64 {
    SystemTime::now()
        .duration_since(UNIX_EPOCH)
        .map(|d| d.as_nanos() as u64)
        .unwrap_or(0)
}

/// `steering_angle` is radians, positive left. A payload that is not this protobuf is ignored.
fn command_from(bytes: &[u8]) -> Option<AckermannCommand> {
    let msg = cev_interfaces::AckermannCommand::decode(bytes).ok()?;
    (msg.steering_angle_rad.is_finite() && msg.speed_mps.is_finite()).then_some(AckermannCommand {
        steering_angle: msg.steering_angle_rad,
        speed: msg.speed_mps,
    })
}

#[derive(Serialize)]
struct TelemetryMessage<'a> {
    #[serde(flatten)]
    board: &'a protocol::Telemetry,
    /// Road-wheel angle from `steering_v`, degrees, + = left.
    steering_deg: f32,
    /// The brake this node is asking for.
    brake_command: bool,
    /// Waiting for an arm message after the board restarted.
    held: bool,
}

/// What to send on this tick.
#[derive(Debug, PartialEq)]
enum Output {
    Nothing,
    Failsafe,
    Drive {
        /// Steering-sensor volts from straight ahead, + = left.
        steering_v: f32,
        speed_mps: f32,
        brake: f32,
    },
}

fn output(
    command: Option<(AckermannCommand, Instant)>,
    now: Instant,
    brake: &mut brake::BrakeDecision,
    measured_mps: Option<f32>,
    volts_per_rad: f32,
) -> Output {
    let Some((command, received)) = command else {
        return Output::Nothing;
    };
    if now.duration_since(received) > COMMAND_TIMEOUT {
        return Output::Failsafe;
    }
    let requested = command.speed as f32;
    let braking = brake.update(now, requested, measured_mps);
    Output::Drive {
        steering_v: command.steering_angle as f32 * volts_per_rad,
        speed_mps: if braking { 0.0 } else { requested.max(0.0) },
        brake: if braking { 1.0 } else { 0.0 },
    }
}

/// Whether anything may go to the board, from its latest telemetry.
#[derive(Debug, Default)]
struct Gate {
    /// Clutches seen engaged since this node started.
    ever_engaged: bool,
    /// The clutches released after that: the board restarted. Send nothing until armed.
    held: bool,
    /// An arm message arrived while held.
    armed: bool,
}

impl Gate {
    /// Feed each telemetry frame. Returns true when it has just found the board restarted.
    fn on_telemetry(&mut self, telemetry: &protocol::Telemetry) -> bool {
        let engaged = telemetry.status & protocol::status::CLUTCHES_ENGAGED != 0;
        if engaged {
            self.ever_engaged = true;
            self.held = false;
            self.armed = false;
            false
        } else if self.ever_engaged && !self.held {
            self.held = true;
            self.armed = false;
            true
        } else {
            false
        }
    }

    fn arm(&mut self) {
        self.armed = self.held;
    }

    /// Hold from now on, until armed: called when asking the board to change mode, since it
    /// comes back with its clutches released and the wheels wherever the bench work left them.
    fn hold(&mut self) {
        if !self.held {
            self.armed = false;
        }
        self.held = true;
    }

    /// What may actually be sent. `board` is the latest telemetry with its age.
    fn allow(&self, out: Output, board: Option<(&protocol::Telemetry, Duration)>) -> Output {
        let vehicle_mode = board.is_some_and(|(telemetry, age)| {
            age <= MODE_MAX_AGE && telemetry.mode == protocol::MODE_VEHICLE
        });
        if !vehicle_mode {
            return Output::Nothing;
        }
        if self.held {
            // once armed, the first message engages the clutches; make it a stop
            let stopping = matches!(out, Output::Drive { speed_mps, .. } if speed_mps <= brake::STOP_SPEED_MPS);
            if !(self.armed && stopping) {
                return Output::Nothing;
            }
        }
        out
    }
}

fn is_board_product(product: Option<&str>) -> bool {
    product.is_some_and(|name| name.replace('_', " ").to_lowercase() == BOARD_USB_PRODUCT)
}

/// The board's port: the one USB device named like the board. Err says why there's none.
fn pick_port(ports: &[SerialPortInfo]) -> Result<String, String> {
    let named: Vec<_> = ports
        .iter()
        .filter(|p| {
            matches!(&p.port_type, SerialPortType::UsbPort(usb)
                if usb.vid == RASPBERRY_PI_USB_VID && is_board_product(usb.product.as_deref()))
        })
        .collect();
    match named.as_slice() {
        [port] => Ok(port.port_name.clone()),
        [] => Err(
            "no teleop board found (a USB device named \"CEV Teleop Board\"; older firmware \
             isn't named: flash it, or pass the port)"
                .into(),
        ),
        _ => Err(format!(
            "several teleop boards ({}); pass the port",
            named
                .iter()
                .map(|p| p.port_name.as_str())
                .collect::<Vec<_>>()
                .join(", ")
        )),
    }
}

fn find_port() -> Option<String> {
    let ports = serialport::available_ports().ok()?;
    pick_port(&ports).map_err(|why| eprintln!("{why}")).ok()
}

fn open_port(path: &str) -> Option<Box<dyn SerialPort>> {
    // the pico only reads usb input while dtr is set; linux sets it on open, windows doesn't
    match serialport::new(path, 115_200)
        .timeout(Duration::from_millis(100))
        .dtr_on_open(true)
        .open()
    {
        Ok(port) => {
            eprintln!("opened {path}");
            Some(port)
        }
        Err(e) => {
            eprintln!("can't open {path}: {e}");
            None
        }
    }
}

// reads whatever has arrived without blocking, splits it into frames on 0x00,
// and returns the newest valid telemetry
fn read_telemetry(
    port: &mut dyn SerialPort,
    rx: &mut Vec<u8>,
) -> std::io::Result<Option<protocol::Telemetry>> {
    let mut incoming = vec![0; port.bytes_to_read()? as usize];
    port.read_exact(&mut incoming)?;

    let mut latest = None;
    for byte in incoming {
        if byte == 0x00 {
            if let Some(telemetry) = protocol::decode_telemetry(rx) {
                latest = Some(telemetry);
            }
            rx.clear();
        } else if rx.len() < MAX_FRAME_LEN {
            rx.push(byte);
        } else {
            rx.clear(); // the rest of this frame then fails to decode and gets dropped
        }
    }
    Ok(latest)
}

async fn put_json(publisher: &zenoh::pubsub::Publisher<'_>, json: String) {
    if let Err(e) = publisher
        .put(json)
        .encoding(zenoh::bytes::Encoding::APPLICATION_JSON)
        .await
    {
        eprintln!("\npublish on {} failed: {e}", publisher.key_expr());
    }
}

struct Args {
    dry_run: bool,
    port: Option<String>,
    volts_per_rad: f32,
}

fn parse_args(args: impl IntoIterator<Item = String>) -> Result<Args, String> {
    let mut parsed = Args {
        dry_run: false,
        port: None,
        volts_per_rad: STEER_VOLTS_PER_RAD_DEFAULT,
    };
    let mut args = args.into_iter();
    while let Some(arg) = args.next() {
        match arg.as_str() {
            "--dry-run" => parsed.dry_run = true,
            "--steer-volts-per-rad" => {
                let value = args.next().ok_or("--steer-volts-per-rad needs a value")?;
                parsed.volts_per_rad = value
                    .parse::<f32>()
                    .ok()
                    .filter(|v| v.is_finite() && *v != 0.0)
                    .ok_or(format!("bad --steer-volts-per-rad {value}"))?;
            }
            flag if flag.starts_with("--") => return Err(format!("unknown option {flag}")),
            _ => parsed.port = Some(arg),
        }
    }
    Ok(parsed)
}

#[tokio::main]
async fn main() -> Result<(), Box<dyn std::error::Error + Send + Sync>> {
    let args = parse_args(std::env::args().skip(1)).map_err(|e| {
        eprintln!("{e}\nusage: teleop_board [--dry-run] [--steer-volts-per-rad V] [serial port]");
        e
    })?;
    let volts_per_rad = args.volts_per_rad;

    let mut port: Option<Box<dyn SerialPort>> = None;
    let mut last_open_attempt: Option<Instant> = None;
    let mut rx = Vec::new();
    let mut command: Option<(AckermannCommand, Instant)> = None;
    let mut brake = brake::BrakeDecision::default();
    let mut gate = Gate::default();
    let mut latest: Option<(protocol::Telemetry, Instant)> = None;
    // per open port: when it opened, whether valid telemetry has come, whether we've warned
    let mut opened_at = Instant::now();
    let mut telemetry_seen = false;
    let mut warned_no_telemetry = false;
    let mut warned_mode: Option<u8> = None;
    let mut last_mode_request: Option<Instant> = None;

    let session = zenoh::open(zenoh::Config::default()).await?;
    let ack_sub = session.declare_subscriber(ACKERMANN_KEY).await?;
    let arm_sub = session.declare_subscriber(ARM_KEY).await?;
    let right_wheel_pub = session.declare_publisher(RIGHT_WHEEL_KEY).await?;
    let left_wheel_pub = session.declare_publisher(LEFT_WHEEL_KEY).await?;
    let steering_pub = session.declare_publisher(STEERING_ANGLE_KEY).await?;
    let telemetry_pub = session.declare_publisher(TELEMETRY_KEY).await?;
    let mut tick = tokio::time::interval(SEND_PERIOD);
    tick.set_missed_tick_behavior(tokio::time::MissedTickBehavior::Delay);

    loop {
        tokio::select! {
            result = ack_sub.recv_async() => {
                let Ok(sample) = result else {
                    eprintln!("ackermann subscription closed");
                    break;
                };
                match command_from(&sample.payload().to_bytes()) {
                    Some(received) => command = Some((received, Instant::now())),
                    None => eprintln!("\nignoring an ackermann command that isn't finite protobuf"),
                }
            }

            result = arm_sub.recv_async() => {
                if result.is_err() {
                    eprintln!("arm subscription closed");
                    break;
                }
                if gate.held {
                    gate.arm();
                    eprintln!("\narmed: driving again from the next stop command");
                }
            }

            _ = tick.tick() => {
                let now = Instant::now();
                let measured = latest
                    .as_ref()
                    .filter(|(_, at)| now.duration_since(*at) <= TELEMETRY_MAX_AGE)
                    .map(|(telemetry, _)| telemetry.speed_mps);
                let out = output(command, now, &mut brake, measured, volts_per_rad);

                if args.dry_run {
                    if out != Output::Nothing {
                        println!("{out:?}");
                    }
                    continue;
                }

                if port.is_none() && last_open_attempt.is_none_or(|t| t.elapsed() >= REOPEN_PERIOD) {
                    last_open_attempt = Some(now);
                    rx.clear();
                    if let Some(path) = args.port.clone().or_else(find_port) {
                        port = open_port(&path);
                        opened_at = now;
                        telemetry_seen = false;
                        warned_no_telemetry = false;
                        // the mode is the board's; a reopened board (maybe rebooted) says it anew
                        latest = None;
                    }
                }
                let Some(p) = port.as_mut() else { continue };

                let board = latest.as_ref().map(|(telemetry, at)| (telemetry, now.duration_since(*at)));
                let wrong_mode = board.is_some_and(|(telemetry, age)| {
                    age <= MODE_MAX_AGE && telemetry.mode != protocol::MODE_VEHICLE
                });
                if wrong_mode
                    && last_mode_request.is_none_or(|t| now.duration_since(t) >= MODE_REQUEST_PERIOD)
                {
                    last_mode_request = Some(now);
                    gate.hold();
                    if let Err(e) = p.write_all(&protocol::encode_mode(protocol::MODE_VEHICLE)) {
                        eprintln!("\nwrite failed, reopening: {e}");
                        port = None;
                        continue;
                    }
                }
                let out = gate.allow(out, board);

                let frame = match out {
                    Output::Nothing => None,
                    Output::Failsafe => Some(protocol::encode_failsafe(protocol::FAILSAFE_COMMANDS_STALE)),
                    Output::Drive { steering_v, speed_mps, brake } => {
                        Some(protocol::encode_drive(steering_v, speed_mps, brake))
                    }
                };
                if let Some(frame) = frame
                    && let Err(e) = p.write_all(&frame)
                {
                    eprintln!("\nwrite failed, reopening: {e}");
                    port = None;
                    continue;
                }

                match read_telemetry(p.as_mut(), &mut rx) {
                    Ok(Some(telemetry)) => {
                        telemetry_seen = true;
                        if telemetry.mode != protocol::MODE_VEHICLE && warned_mode != Some(telemetry.mode) {
                            eprintln!(
                                "\nthe board is in {} mode: not driving; asking it to reboot into vehicle mode \
                                 once stopped with the brake released",
                                protocol::mode_name(telemetry.mode)
                            );
                        } else if telemetry.mode == protocol::MODE_VEHICLE && warned_mode.is_some_and(|m| m != protocol::MODE_VEHICLE) {
                            eprintln!("\nthe board is back in vehicle mode");
                        }
                        warned_mode = Some(telemetry.mode);
                        if gate.on_telemetry(&telemetry) {
                            eprintln!(
                                "\nthe board restarted (its clutches released): not driving. The next command \
                                 takes the wheels as straight ahead, so straighten them, then publish anything \
                                 on {ARM_KEY}; it drives again from the next stop command"
                            );
                        }
                        let steering_deg = (telemetry.steering_v / volts_per_rad).to_degrees();
                        let stamp = now_ns();
                        for (publisher, rps) in [
                            (&right_wheel_pub, telemetry.wheel_rps[WHEEL_BR]),
                            (&left_wheel_pub, telemetry.wheel_rps[WHEEL_BL]),
                        ] {
                            let msg = cev_interfaces::WheelSpeed {
                                stamp_ns: stamp,
                                rev_per_s: rps as f64,
                            };
                            if let Err(e) = publisher.put(msg.encode_to_vec()).await {
                                eprintln!("\nwheel telemetry publish failed: {e}");
                            }
                        }
                        if telemetry.status & protocol::status::STEER_SENSOR_OK != 0 {
                            let msg = cev_interfaces::SteeringAngle {
                                stamp_ns: stamp,
                                angle_rad: (steering_deg as f64).to_radians(),
                            };
                            if let Err(e) = steering_pub.put(msg.encode_to_vec()).await {
                                eprintln!("\nsteering telemetry publish failed: {e}");
                            }
                        }
                        let message = TelemetryMessage {
                            board: &telemetry,
                            steering_deg,
                            brake_command: brake.is_on(),
                            held: gate.held,
                        };
                        put_json(&telemetry_pub, serde_json::to_string(&message)?).await;

                        let faults = telemetry.status & protocol::status::FAULTS;
                        // one line, rewritten in place
                        eprint!(
                            "\r{:>8}  speed {:5.2} m/s  steering {:+6.3} V ({:+5.1} deg)  brake {:4.2} (cmd {})  throttle {:4.2}  status {:#06x}{}  ",
                            match out {
                                Output::Failsafe => "FAILSAFE",
                                Output::Nothing if gate.held => "HELD",
                                Output::Nothing => "idle",
                                _ => "drive",
                            },
                            telemetry.speed_mps,
                            telemetry.steering_v,
                            steering_deg,
                            telemetry.brake,
                            if brake.is_on() { "on" } else { "off" },
                            telemetry.throttle,
                            telemetry.status,
                            if faults != 0 { "  FAULT" } else { "" },
                        );
                        latest = Some((telemetry, now));
                    }
                    Ok(None) => {
                        if !telemetry_seen && !warned_no_telemetry && now.duration_since(opened_at) >= NO_TELEMETRY_WARNING {
                            warned_no_telemetry = true;
                            eprintln!(
                                "\nno telemetry from the board for {} s: if this keeps up, it probably isn't running \
                                 this protocol's firmware; flash it from elec/ with `just flash teleop_board`",
                                NO_TELEMETRY_WARNING.as_secs()
                            );
                        }
                    }
                    Err(e) => {
                        eprintln!("\nread failed, reopening: {e}");
                        port = None;
                    }
                }
            }
        }
    }
    Ok(())
}

#[cfg(test)]
mod tests {
    use super::*;

    use prost::Message;

    const VPR: f32 = STEER_VOLTS_PER_RAD_DEFAULT;

    #[test]
    fn command_from_reads_protobuf_radians_and_speed() {
        let bytes = cev_interfaces::AckermannCommand {
            header: None,
            steering_angle_rad: 0.1,
            speed_mps: 0.8,
        }
        .encode_to_vec();
        let command = command_from(&bytes).unwrap();
        assert!((command.steering_angle - 0.1).abs() < 1e-9);
        assert!((command.speed - 0.8).abs() < 1e-9);

        let mut bad = cev_interfaces::AckermannCommand {
            header: None,
            steering_angle_rad: f64::NAN,
            speed_mps: 0.0,
        };
        assert!(command_from(&bad.encode_to_vec()).is_none());
        bad.steering_angle_rad = 0.0;
        bad.speed_mps = f64::INFINITY;
        assert!(command_from(&bad.encode_to_vec()).is_none());
        assert!(command_from(br#"{"steering_angle":0.1,"speed":0.8}"#).is_none());
    }

    fn command(
        steering_angle: f64,
        speed: f64,
        at: Instant,
    ) -> Option<(AckermannCommand, Instant)> {
        Some((
            AckermannCommand {
                steering_angle,
                speed,
            },
            at,
        ))
    }

    fn telemetry(mode: u8, clutches_engaged: bool) -> protocol::Telemetry {
        protocol::Telemetry {
            steering_v: 0.0,
            brake: 0.0,
            wheel_rps: [0.0; 4],
            speed_mps: 0.0,
            throttle: 0.0,
            status: if clutches_engaged {
                protocol::status::CLUTCHES_ENGAGED
            } else {
                0
            },
            steering_sensor_v: 1.2,
            brake_sensor_v: 0.3,
            brake_steps: 0,
            mode,
        }
    }

    fn drive(speed_mps: f32) -> Output {
        Output::Drive {
            steering_v: 0.1,
            speed_mps,
            brake: 0.0,
        }
    }

    const FRESH: Duration = Duration::from_millis(50);

    #[test]
    fn sends_nothing_before_the_first_command() {
        let mut brake = brake::BrakeDecision::default();
        assert_eq!(
            output(None, Instant::now(), &mut brake, Some(0.0), VPR),
            Output::Nothing
        );
    }

    #[test]
    fn converts_radians_to_sensor_volts_and_passes_speed() {
        let t = Instant::now();
        let mut brake = brake::BrakeDecision::default();
        let Output::Drive {
            steering_v,
            speed_mps,
            brake: b,
        } = output(command(0.1, 2.0, t), t, &mut brake, Some(2.0), 0.5)
        else {
            panic!("expected a drive command");
        };
        assert!((steering_v - 0.05).abs() < 1e-6);
        assert_eq!((speed_mps, b), (2.0, 0.0));
    }

    #[test]
    fn default_ratio_keeps_the_old_mapping() {
        // the board's old "degrees" were 0.006715 V each, and radians went to them 1:1
        assert!((0.1f32.to_degrees() * 0.006_715 - 0.1 * VPR).abs() < 1e-6);
    }

    #[test]
    fn braking_zeroes_the_speed() {
        let t = Instant::now();
        let mut brake = brake::BrakeDecision::default();
        assert_eq!(
            output(command(0.0, 0.0, t), t, &mut brake, Some(3.0), VPR),
            Output::Drive {
                steering_v: 0.0,
                speed_mps: 0.0,
                brake: 1.0
            }
        );
    }

    #[test]
    fn stale_commands_become_failsafe_requests() {
        let t = Instant::now();
        let mut brake = brake::BrakeDecision::default();
        assert_ne!(
            output(
                command(0.0, 1.0, t),
                t + COMMAND_TIMEOUT,
                &mut brake,
                None,
                VPR
            ),
            Output::Failsafe
        );
        assert_eq!(
            output(
                command(0.0, 1.0, t),
                t + COMMAND_TIMEOUT + Duration::from_millis(1),
                &mut brake,
                None,
                VPR
            ),
            Output::Failsafe
        );
    }

    #[test]
    fn sends_nothing_until_fresh_telemetry_shows_vehicle_mode() {
        let gate = Gate::default();
        let vehicle = telemetry(protocol::MODE_VEHICLE, true);
        let bench = telemetry(1, true);
        // no telemetry yet (just opened, or firmware that doesn't speak this protocol)
        assert_eq!(gate.allow(drive(1.0), None), Output::Nothing);
        assert_eq!(gate.allow(Output::Failsafe, None), Output::Nothing);
        // stale telemetry: the mode may have changed
        let stale = MODE_MAX_AGE + Duration::from_millis(1);
        assert_eq!(
            gate.allow(drive(1.0), Some((&vehicle, stale))),
            Output::Nothing
        );
        // bench or an unknown mode
        assert_eq!(
            gate.allow(drive(1.0), Some((&bench, FRESH))),
            Output::Nothing
        );
        assert_eq!(
            gate.allow(drive(1.0), Some((&telemetry(7, true), FRESH))),
            Output::Nothing
        );
        // fresh and vehicle mode
        assert_eq!(gate.allow(drive(1.0), Some((&vehicle, FRESH))), drive(1.0));
        assert_eq!(
            gate.allow(Output::Failsafe, Some((&vehicle, FRESH))),
            Output::Failsafe
        );
    }

    #[test]
    fn first_engage_needs_no_arming() {
        let mut gate = Gate::default();
        let released = telemetry(protocol::MODE_VEHICLE, false);
        assert!(!gate.on_telemetry(&released));
        assert_eq!(gate.allow(drive(1.0), Some((&released, FRESH))), drive(1.0));
    }

    #[test]
    fn a_board_restart_holds_until_armed_and_stopping() {
        let mut gate = Gate::default();
        let engaged = telemetry(protocol::MODE_VEHICLE, true);
        let released = telemetry(protocol::MODE_VEHICLE, false);
        assert!(!gate.on_telemetry(&engaged));
        // the clutches drop: the board restarted
        assert!(gate.on_telemetry(&released));
        assert!(!gate.on_telemetry(&released)); // reported once
        let board = Some((&released, FRESH));
        assert_eq!(gate.allow(drive(1.0), board), Output::Nothing);
        assert_eq!(gate.allow(drive(0.0), board), Output::Nothing);
        assert_eq!(gate.allow(Output::Failsafe, board), Output::Nothing);
        gate.arm();
        // armed, but still asked to move: wait for a stop
        assert_eq!(gate.allow(drive(1.0), board), Output::Nothing);
        assert_eq!(gate.allow(Output::Failsafe, board), Output::Nothing);
        assert_eq!(gate.allow(drive(0.0), board), drive(0.0));
        // that engaged the clutches: free again
        assert!(!gate.on_telemetry(&engaged));
        assert!(!gate.held);
        assert_eq!(gate.allow(drive(1.0), Some((&engaged, FRESH))), drive(1.0));
    }

    #[test]
    fn asking_for_vehicle_mode_holds_until_armed() {
        let mut gate = Gate::default();
        gate.on_telemetry(&telemetry(1, false)); // bench mode, clutches never engaged
        gate.hold();
        let back = telemetry(protocol::MODE_VEHICLE, false);
        assert!(!gate.on_telemetry(&back));
        assert_eq!(
            gate.allow(drive(0.0), Some((&back, FRESH))),
            Output::Nothing
        );
        gate.arm();
        assert_eq!(gate.allow(drive(0.0), Some((&back, FRESH))), drive(0.0));
    }

    #[test]
    fn arming_before_a_restart_does_nothing() {
        let mut gate = Gate::default();
        gate.arm();
        gate.on_telemetry(&telemetry(protocol::MODE_VEHICLE, true));
        let released = telemetry(protocol::MODE_VEHICLE, false);
        gate.on_telemetry(&released);
        assert_eq!(
            gate.allow(drive(0.0), Some((&released, FRESH))),
            Output::Nothing
        );
    }

    fn usb_port(name: &str, vid: u16, product: Option<&str>) -> SerialPortInfo {
        SerialPortInfo {
            port_name: name.into(),
            port_type: SerialPortType::UsbPort(serialport::UsbPortInfo {
                vid,
                pid: 0x000a,
                serial_number: None,
                manufacturer: Some("Raspberry Pi".into()),
                product: product.map(Into::into),
            }),
        }
    }

    #[test]
    fn picks_the_board_by_name_next_to_merceves() {
        let ports = [
            usb_port("/dev/ttyACM0", RASPBERRY_PI_USB_VID, Some("Pico")),
            usb_port(
                "/dev/ttyACM1",
                RASPBERRY_PI_USB_VID,
                Some("CEV_Teleop_Board"),
            ),
            usb_port("/dev/ttyUSB0", 0x0403, Some("FT232R")),
        ];
        assert_eq!(pick_port(&ports), Ok("/dev/ttyACM1".into()));
    }

    #[test]
    fn never_takes_an_unnamed_pico() {
        // the merceves board alone must not be mistaken for the teleop board
        let ports = [usb_port("/dev/ttyACM0", RASPBERRY_PI_USB_VID, Some("Pico"))];
        assert!(pick_port(&ports).is_err());
        assert!(pick_port(&[]).is_err());
    }

    #[test]
    fn several_boards_are_ambiguous() {
        let ports = [
            usb_port(
                "/dev/ttyACM0",
                RASPBERRY_PI_USB_VID,
                Some("CEV Teleop Board"),
            ),
            usb_port(
                "/dev/ttyACM1",
                RASPBERRY_PI_USB_VID,
                Some("CEV Teleop Board"),
            ),
        ];
        assert!(pick_port(&ports).is_err());
    }

    #[test]
    fn parses_arguments() {
        let args = |list: &[&str]| parse_args(list.iter().map(|s| s.to_string()));
        let parsed = args(&["--steer-volts-per-rad", "0.5", "/dev/ttyACM3"]).unwrap();
        assert_eq!(
            (parsed.volts_per_rad, parsed.port.as_deref()),
            (0.5, Some("/dev/ttyACM3"))
        );
        assert_eq!(args(&[]).unwrap().volts_per_rad, VPR);
        assert!(args(&["--dry-run"]).unwrap().dry_run);
        assert!(args(&["--steer-volts-per-rad"]).is_err());
        assert!(args(&["--steer-volts-per-rad", "0"]).is_err());
        assert!(args(&["--steer-volts-per-rad", "nan"]).is_err());
        assert!(args(&["--bogus"]).is_err());
    }
}
