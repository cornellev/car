//! Serial protocol shared with the teleop board firmware (elec/src/teleop_board, README.md).
//!
//! Framing is the same as merceves: every frame is COBS-encoded and ends in a 0x00 byte.
//! Decoded, a frame is `[type u8][payload]`. Little-endian, floats are f32. No checksum:
//! USB CRC-checks every packet, and each type has a fixed length.
//!
//! - host -> board `MSG_DRIVE`: f32 steering, sensor volts from straight ahead (positive left),
//!   f32 speed m/s, f32 brake 0..1
//! - host -> board `MSG_FAILSAFE`: u8 reason; brakes if moving, keeps the link alive
//! - host -> board `MSG_MODE`: u8 mode; the board reboots into it, only while stopped
//! - board -> host `MSG_TELEMETRY`: see [`Telemetry`]

use serde::Serialize;

pub const MSG_DRIVE: u8 = 0x01;
pub const MSG_TELEMETRY: u8 = 0x02;
pub const MSG_FAILSAFE: u8 = 0x03;
pub const MSG_MODE: u8 = 0x06;

/// Board modes (elec/src/teleop_board/src/mode.h). It always boots in vehicle mode, the only one
/// with every safety check on; bench and calibration are for the Pi's bench tools.
pub const MODE_VEHICLE: u8 = 0;

pub fn mode_name(mode: u8) -> &'static str {
    match mode {
        0 => "vehicle",
        1 => "bench",
        2 => "calibration",
        _ => "unknown",
    }
}

/// Telemetry protocol version this node understands (byte 47 of the payload).
pub const PROTOCOL_VERSION: u8 = 6; // 5: modes (MSG_MODE, byte 47); 6: steering in volts
const TELEMETRY_FRAME_LEN: usize = 1 + 48;

/// Failsafe reason: control commands stopped arriving on Zenoh. The firmware treats
/// every reason the same; the Pi's teleop uses 1 for a lost gamepad.
pub const FAILSAFE_COMMANDS_STALE: u8 = 2;

fn frame(bytes: &[u8]) -> Vec<u8> {
    let mut out = cobs::encode_vec(bytes);
    out.push(0x00);
    out
}

/// A drive command, ready to write to the port (trailing 0x00 included).
pub fn encode_drive(steering_v: f32, speed_mps: f32, brake: f32) -> Vec<u8> {
    let mut bytes = vec![MSG_DRIVE];
    bytes.extend_from_slice(&steering_v.to_le_bytes());
    bytes.extend_from_slice(&speed_mps.to_le_bytes());
    bytes.extend_from_slice(&brake.to_le_bytes());
    frame(&bytes)
}

pub fn encode_failsafe(reason: u8) -> Vec<u8> {
    frame(&[MSG_FAILSAFE, reason])
}

/// Ignored unless the car is stopped; if accepted the board reboots, so the port drops.
pub fn encode_mode(mode: u8) -> Vec<u8> {
    frame(&[MSG_MODE, mode])
}

/// The status bits this node reads; the full list is in elec/src/teleop_board/README.md.
pub mod status {
    pub const STEER_SENSOR_OK: u16 = 0x0002;
    pub const FAULTS: u16 = 0x03C0; // steering/brake overtravel and no-progress, latched
    pub const CLUTCHES_ENGAGED: u16 = 0x8000; // released only at power-up, until the first command
}

#[derive(Debug, Clone, PartialEq, Serialize)]
pub struct Telemetry {
    /// Steering-sensor volts from straight ahead, positive left, unclamped.
    pub steering_v: f32,
    /// Measured brake, fraction of full (0..1).
    pub brake: f32,
    /// Wheel speeds in rot/s (magnitude only): front-left, front-right, back-right, back-left.
    pub wheel_rps: [f32; 4],
    /// Rear-wheel average, m/s.
    pub speed_mps: f32,
    /// Throttle duty, 0..1.
    pub throttle: f32,
    pub status: u16,
    pub steering_sensor_v: f32,
    pub brake_sensor_v: f32,
    pub brake_steps: i32,
    /// 0 vehicle, 1 bench, 2 calibration (see [`mode_name`]).
    pub mode: u8,
}

fn f32_at(frame: &[u8], offset: usize) -> f32 {
    f32::from_le_bytes(frame[offset..offset + 4].try_into().unwrap())
}

/// Decode the bytes before a frame's trailing 0x00. None if it isn't telemetry of this version.
pub fn decode_telemetry(encoded: &[u8]) -> Option<Telemetry> {
    let frame = cobs::decode_vec(encoded).ok()?;
    if frame.len() != TELEMETRY_FRAME_LEN
        || frame[0] != MSG_TELEMETRY
        || frame[48] != PROTOCOL_VERSION
    {
        return None;
    }
    // offsets below are into the frame, one past the payload offsets in the README
    Some(Telemetry {
        steering_v: f32_at(&frame, 1),
        brake: f32_at(&frame, 5),
        wheel_rps: [
            f32_at(&frame, 9),
            f32_at(&frame, 13),
            f32_at(&frame, 17),
            f32_at(&frame, 21),
        ],
        speed_mps: f32_at(&frame, 25),
        throttle: f32_at(&frame, 29),
        status: u16::from_le_bytes([frame[33], frame[34]]),
        steering_sensor_v: f32_at(&frame, 35),
        brake_sensor_v: f32_at(&frame, 39),
        brake_steps: i32::from_le_bytes(frame[43..47].try_into().unwrap()),
        mode: frame[47],
    })
}

#[cfg(test)]
pub fn encode_telemetry(t: &Telemetry) -> Vec<u8> {
    let mut bytes = vec![MSG_TELEMETRY];
    for value in [t.steering_v, t.brake] {
        bytes.extend_from_slice(&value.to_le_bytes());
    }
    for rps in t.wheel_rps {
        bytes.extend_from_slice(&rps.to_le_bytes());
    }
    for value in [t.speed_mps, t.throttle] {
        bytes.extend_from_slice(&value.to_le_bytes());
    }
    bytes.extend_from_slice(&t.status.to_le_bytes());
    for value in [t.steering_sensor_v, t.brake_sensor_v] {
        bytes.extend_from_slice(&value.to_le_bytes());
    }
    bytes.extend_from_slice(&t.brake_steps.to_le_bytes());
    bytes.push(t.mode);
    bytes.push(PROTOCOL_VERSION);
    cobs::encode_vec(&bytes)
}

#[cfg(test)]
mod tests {
    use super::*;

    fn sample() -> Telemetry {
        Telemetry {
            steering_v: -0.084,
            brake: 0.25,
            wheel_rps: [1.0, 2.0, 3.0, 4.0],
            speed_mps: 2.75,
            throttle: 0.4,
            status: 0x9002,
            steering_sensor_v: 1.65,
            brake_sensor_v: 0.31,
            brake_steps: -1234,
            mode: MODE_VEHICLE,
        }
    }

    // same COBS as merceves: these are the bytes its drive_matches_firmware test expects
    #[test]
    fn cobs_matches_merceves() {
        let mut bytes = vec![MSG_DRIVE];
        bytes.extend_from_slice(&(-0.5f32).to_le_bytes());
        bytes.extend_from_slice(&0.25f32.to_le_bytes());
        assert_eq!(
            frame(&bytes),
            [
                0x02, 0x01, 0x01, 0x01, 0x02, 0xbf, 0x01, 0x03, 0x80, 0x3e, 0x00
            ]
        );
    }

    #[test]
    fn drive_layout() {
        let encoded = encode_drive(10.0, 1.5, 1.0);
        assert_eq!(*encoded.last().unwrap(), 0x00);
        let decoded = cobs::decode_vec(&encoded[..encoded.len() - 1]).unwrap();
        assert_eq!(decoded.len(), 13);
        assert_eq!(decoded[0], MSG_DRIVE);
        assert_eq!(f32_at(&decoded, 1), 10.0);
        assert_eq!(f32_at(&decoded, 5), 1.5);
        assert_eq!(f32_at(&decoded, 9), 1.0);
    }

    #[test]
    fn failsafe_layout() {
        let encoded = encode_failsafe(FAILSAFE_COMMANDS_STALE);
        assert_eq!(
            cobs::decode_vec(&encoded[..encoded.len() - 1]).unwrap(),
            [MSG_FAILSAFE, FAILSAFE_COMMANDS_STALE]
        );
    }

    #[test]
    fn mode_layout() {
        let encoded = encode_mode(MODE_VEHICLE);
        assert_eq!(
            cobs::decode_vec(&encoded[..encoded.len() - 1]).unwrap(),
            [MSG_MODE, MODE_VEHICLE]
        );
    }

    #[test]
    fn telemetry_round_trip() {
        assert_eq!(
            decode_telemetry(&encode_telemetry(&sample())),
            Some(sample())
        );
    }

    #[test]
    fn telemetry_rejects_other_versions_and_lengths() {
        let mut bytes = cobs::decode_vec(&encode_telemetry(&sample())).unwrap();
        bytes[48] = 3;
        assert_eq!(decode_telemetry(&cobs::encode_vec(&bytes)), None);
        bytes[48] = PROTOCOL_VERSION;
        bytes.pop();
        assert_eq!(decode_telemetry(&cobs::encode_vec(&bytes)), None);
        // merceves telemetry is type 0x02 too, but 21 bytes
        assert_eq!(
            decode_telemetry(&cobs::encode_vec(&[MSG_TELEMETRY; 21])),
            None
        );
    }
}
