//! Drive the teleop board (elec/src/teleop_board) from ackermann commands on `cev/commands/control`.
//!
//! Commands arrive in radians (positive left) and m/s. The board closes its own steering and speed
//! loops, so this node only converts units, decides the brake (brake.rs), and relays telemetry:
//! back wheel rot/s on the merceves wheel keys, the steering angle in degrees, and every field as
//! JSON on `cev/teleop_board/telemetry`.
//!
//! Nothing is sent until the first command arrives: any message engages the board's clutches.
//! If commands then stop for `COMMAND_TIMEOUT`, it sends failsafe requests instead, and the board
//! ramps the throttle down and brakes if the car may be moving. If this node stops, the board's
//! own 500 ms link timeout does the same.
//!
//! The node only drives the board in vehicle mode, the one with every safety check on. If the
//! board reports bench or calibration mode (left there by the Pi's bench tools), it sends failsafe
//! requests instead of drive commands and asks the board to reboot into vehicle mode, which the
//! board does once the car is stopped. If the port is open but no telemetry of this protocol
//! arrives, it says the board probably needs flashing (`just flash teleop_board`).
//!
//! Runs on any Linux (Jetson, Pi) or other host that has the board's USB serial port. On Linux,
//! building needs pkg-config and libudev (`apt install pkg-config libudev-dev`, as for
//! auto/teleop), and the user needs the port: `sudo usermod -aG dialout $USER`, then log in again.
//!
//! usage: teleop_board [--dry-run] [serial port]
//! Without a port it looks for the board by its USB name ("CEV Teleop Board"), then for the only
//! Raspberry Pi USB device (older firmware); if that is ambiguous, name the port, e.g. on Linux
//! /dev/serial/by-id/usb-Raspberry_Pi_CEV_Teleop_Board_<serial>-if00.
//! --dry-run prints the commands instead of sending them.

mod brake;
mod protocol;

use std::io::Write;
use std::time::{Duration, Instant};

use serde::{Deserialize, Serialize};
use serialport::{SerialPort, SerialPortInfo, SerialPortType};

const ACKERMANN_KEY: &str = "cev/commands/control";
// The merceves node's keys: rot/s despite the rpm suffix, as JSON numbers.
const RIGHT_WHEEL_KEY: &str = "cev/sensors/wheels/right_rpm";
const LEFT_WHEEL_KEY: &str = "cev/sensors/wheels/left_rpm";
const STEERING_ANGLE_KEY: &str = "cev/sensors/steering/steering_angle";
const TELEMETRY_KEY: &str = "cev/teleop_board/telemetry";

const SEND_PERIOD: Duration = Duration::from_millis(20); // 50 Hz, well inside the board's 500 ms
const COMMAND_TIMEOUT: Duration = Duration::from_millis(300);
// Telemetry comes at 20 Hz; older than this, the brake decision treats the speed as unknown.
const TELEMETRY_MAX_AGE: Duration = Duration::from_millis(250);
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

#[derive(Debug, Clone, Copy, Deserialize)]
struct AckermannCommand {
    steering_angle: f64,
    speed: f64,
}

#[derive(Serialize)]
struct TelemetryMessage<'a> {
    #[serde(flatten)]
    board: &'a protocol::Telemetry,
    /// The brake this node is asking for.
    brake_command: bool,
}

/// What to send on this tick.
#[derive(Debug, PartialEq)]
enum Output {
    Nothing,
    Failsafe,
    Drive {
        steering_deg: f32,
        speed_mps: f32,
        brake: f32,
    },
}

fn output(
    command: Option<(AckermannCommand, Instant)>,
    now: Instant,
    brake: &mut brake::BrakeDecision,
    measured_mps: Option<f32>,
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
        steering_deg: (command.steering_angle as f32).to_degrees(),
        speed_mps: if braking { 0.0 } else { requested.max(0.0) },
        brake: if braking { 1.0 } else { 0.0 },
    }
}

fn is_board_product(product: Option<&str>) -> bool {
    product.is_some_and(|name| name.replace('_', " ").to_lowercase() == BOARD_USB_PRODUCT)
}

/// The board's port: the one device named like the board, else the only Raspberry Pi USB device
/// (firmware from before the name; the merceves board is one too). Err says why there's none.
fn pick_port(ports: &[SerialPortInfo]) -> Result<String, String> {
    let usb = |p: &&SerialPortInfo| match &p.port_type {
        SerialPortType::UsbPort(usb) if usb.vid == RASPBERRY_PI_USB_VID => Some(usb.clone()),
        _ => None,
    };
    let named: Vec<_> = ports
        .iter()
        .filter(|p| usb(p).is_some_and(|u| is_board_product(u.product.as_deref())))
        .collect();
    let pis: Vec<_> = ports.iter().filter(|p| usb(p).is_some()).collect();
    let list = |found: &[&SerialPortInfo]| {
        found
            .iter()
            .map(|p| p.port_name.as_str())
            .collect::<Vec<_>>()
            .join(", ")
    };
    match (named.as_slice(), pis.as_slice()) {
        ([port], _) => Ok(port.port_name.clone()),
        ([], [port]) => Ok(port.port_name.clone()),
        ([], []) => Err("no teleop board found".into()),
        ([], _) => Err(format!(
            "several Raspberry Pi USB devices ({}) and none named like the teleop board; \
             flash it with this repo's firmware, or pass its port",
            list(&pis)
        )),
        _ => Err(format!(
            "several teleop boards ({}); pass the port",
            list(&named)
        )),
    }
}

fn find_port() -> Option<String> {
    let ports = serialport::available_ports().ok()?;
    pick_port(&ports).map_err(|why| eprintln!("{why}")).ok()
}

/// What may actually go to the board: drive commands only in vehicle mode. In any other mode
/// (an unknown one included) a drive becomes a failsafe request, which brakes if the car is
/// moving, so the board can stop and accept the switch back to vehicle mode.
fn guard_mode(out: Output, board_mode: Option<u8>) -> Output {
    match (out, board_mode) {
        (Output::Drive { .. }, Some(mode)) if mode != protocol::MODE_VEHICLE => Output::Failsafe,
        (out, _) => out,
    }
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

#[tokio::main]
async fn main() -> Result<(), Box<dyn std::error::Error + Send + Sync>> {
    let mut dry_run = false;
    let mut port_arg = None;
    for arg in std::env::args().skip(1) {
        if arg == "--dry-run" {
            dry_run = true;
        } else {
            port_arg = Some(arg);
        }
    }

    let mut port: Option<Box<dyn SerialPort>> = None;
    let mut last_open_attempt: Option<Instant> = None;
    let mut rx = Vec::new();
    let mut command: Option<(AckermannCommand, Instant)> = None;
    let mut brake = brake::BrakeDecision::default();
    let mut latest: Option<(protocol::Telemetry, Instant)> = None;
    // per open port: when it opened, whether valid telemetry has come, whether we've warned
    let mut opened_at = Instant::now();
    let mut telemetry_seen = false;
    let mut warned_no_telemetry = false;
    let mut warned_mode: Option<u8> = None;
    let mut last_mode_request: Option<Instant> = None;

    let session = zenoh::open(zenoh::Config::default()).await?;
    let ack_sub = session.declare_subscriber(ACKERMANN_KEY).await?;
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
                match serde_json::from_slice::<AckermannCommand>(&sample.payload().to_bytes()) {
                    Ok(received) if received.steering_angle.is_finite() && received.speed.is_finite() => {
                        command = Some((received, Instant::now()));
                    }
                    Ok(_) => eprintln!("\nignoring an ackermann command that isn't finite"),
                    Err(e) => eprintln!("\nfailed to deserialize ackermann command: {e}"),
                }
            }

            _ = tick.tick() => {
                let now = Instant::now();
                let measured = latest
                    .as_ref()
                    .filter(|(_, at)| now.duration_since(*at) <= TELEMETRY_MAX_AGE)
                    .map(|(telemetry, _)| telemetry.speed_mps);
                let out = output(command, now, &mut brake, measured);

                if dry_run {
                    if out != Output::Nothing {
                        println!("{out:?}");
                    }
                    continue;
                }

                if port.is_none() && last_open_attempt.is_none_or(|t| t.elapsed() >= REOPEN_PERIOD) {
                    last_open_attempt = Some(now);
                    rx.clear();
                    match port_arg.clone().or_else(find_port) {
                        Some(path) => {
                            port = open_port(&path);
                            opened_at = now;
                            telemetry_seen = false;
                            warned_no_telemetry = false;
                            // the mode is the board's; a reopened board (maybe rebooted) says it anew
                            latest = None;
                        }
                        None if port_arg.is_none() => eprintln!("no teleop board found"),
                        None => {}
                    }
                }
                let Some(p) = port.as_mut() else { continue };

                let board_mode = latest.as_ref().map(|(telemetry, _)| telemetry.mode);
                if board_mode.is_some_and(|mode| mode != protocol::MODE_VEHICLE)
                    && last_mode_request.is_none_or(|t| now.duration_since(t) >= MODE_REQUEST_PERIOD)
                {
                    last_mode_request = Some(now);
                    if let Err(e) = p.write_all(&protocol::encode_mode(protocol::MODE_VEHICLE)) {
                        eprintln!("\nwrite failed, reopening: {e}");
                        port = None;
                        continue;
                    }
                }
                let out = guard_mode(out, board_mode);

                let frame = match out {
                    Output::Nothing => None,
                    Output::Failsafe => Some(protocol::encode_failsafe(protocol::FAILSAFE_COMMANDS_STALE)),
                    Output::Drive { steering_deg, speed_mps, brake } => {
                        Some(protocol::encode_drive(steering_deg, speed_mps, brake))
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
                                "\nthe board is in {} mode: not driving; asking it to reboot into vehicle mode once stopped",
                                protocol::mode_name(telemetry.mode)
                            );
                        } else if telemetry.mode == protocol::MODE_VEHICLE && warned_mode.is_some_and(|m| m != protocol::MODE_VEHICLE) {
                            eprintln!("\nthe board is back in vehicle mode");
                        }
                        warned_mode = Some(telemetry.mode);
                        put_json(&right_wheel_pub, telemetry.wheel_rps[WHEEL_BR].to_string()).await;
                        put_json(&left_wheel_pub, telemetry.wheel_rps[WHEEL_BL].to_string()).await;
                        if telemetry.status & protocol::status::STEER_SENSOR_OK != 0 {
                            put_json(&steering_pub, telemetry.steering_deg.to_string()).await;
                        }
                        let message = TelemetryMessage { board: &telemetry, brake_command: brake.is_on() };
                        put_json(&telemetry_pub, serde_json::to_string(&message)?).await;

                        let faults = telemetry.status & protocol::status::FAULTS;
                        // one line, rewritten in place
                        eprint!(
                            "\r{:>8}  speed {:5.2} m/s  steering {:6.1} deg  brake {:4.2} (cmd {})  throttle {:4.2}  status {:#06x}{}  ",
                            match out { Output::Failsafe => "FAILSAFE", Output::Nothing => "idle", _ => "drive" },
                            telemetry.speed_mps,
                            telemetry.steering_deg,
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

    #[test]
    fn sends_nothing_before_the_first_command() {
        let mut brake = brake::BrakeDecision::default();
        assert_eq!(
            output(None, Instant::now(), &mut brake, Some(0.0)),
            Output::Nothing
        );
    }

    #[test]
    fn converts_radians_and_passes_speed() {
        let t = Instant::now();
        let mut brake = brake::BrakeDecision::default();
        let Output::Drive {
            steering_deg,
            speed_mps,
            brake: b,
        } = output(command(0.1, 2.0, t), t, &mut brake, Some(2.0))
        else {
            panic!("expected a drive command");
        };
        assert!((steering_deg - 5.729_578).abs() < 1e-3);
        assert_eq!((speed_mps, b), (2.0, 0.0));
    }

    #[test]
    fn braking_zeroes_the_speed() {
        let t = Instant::now();
        let mut brake = brake::BrakeDecision::default();
        assert_eq!(
            output(command(0.0, 0.0, t), t, &mut brake, Some(3.0)),
            Output::Drive {
                steering_deg: 0.0,
                speed_mps: 0.0,
                brake: 1.0
            }
        );
    }

    #[test]
    fn stale_commands_become_failsafe_requests() {
        let t = Instant::now();
        let mut brake = brake::BrakeDecision::default();
        assert!(matches!(
            output(command(0.0, 1.0, t), t + COMMAND_TIMEOUT, &mut brake, None),
            Output::Drive { .. }
        ));
        assert_eq!(
            output(
                command(0.0, 1.0, t),
                t + COMMAND_TIMEOUT + Duration::from_millis(1),
                &mut brake,
                None
            ),
            Output::Failsafe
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
    fn falls_back_to_the_only_pico() {
        let ports = [usb_port("/dev/ttyACM0", RASPBERRY_PI_USB_VID, Some("Pico"))];
        assert_eq!(pick_port(&ports), Ok("/dev/ttyACM0".into()));
        assert!(pick_port(&[]).is_err());
    }

    #[test]
    fn several_unnamed_picos_are_ambiguous() {
        let ports = [
            usb_port("/dev/ttyACM0", RASPBERRY_PI_USB_VID, Some("Pico")),
            usb_port("/dev/ttyACM1", RASPBERRY_PI_USB_VID, None),
        ];
        assert!(pick_port(&ports).is_err());
    }

    #[test]
    fn drives_only_in_vehicle_mode() {
        let drive = || Output::Drive {
            steering_deg: 1.0,
            speed_mps: 1.0,
            brake: 0.0,
        };
        assert_eq!(guard_mode(drive(), None), drive());
        assert_eq!(guard_mode(drive(), Some(protocol::MODE_VEHICLE)), drive());
        assert_eq!(guard_mode(drive(), Some(1)), Output::Failsafe);
        assert_eq!(guard_mode(drive(), Some(7)), Output::Failsafe);
        // nothing before the first command stays nothing, so the clutches stay released
        assert_eq!(guard_mode(Output::Nothing, Some(1)), Output::Nothing);
        assert_eq!(guard_mode(Output::Failsafe, Some(2)), Output::Failsafe);
    }
}
