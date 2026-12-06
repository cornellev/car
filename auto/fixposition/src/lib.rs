//! Vision-RTK 2 TCP sentences to the stack's rear-axle pose.

use std::f64::consts::PI;

use prost::Message;
use serde::Deserialize;

const MAX_PARTIAL: usize = 8192;

#[derive(Debug, PartialEq)]
pub enum ParseError {
    Checksum,
    Malformed,
}

impl std::fmt::Display for ParseError {
    fn fmt(&self, f: &mut std::fmt::Formatter<'_>) -> std::fmt::Result {
        match self {
            ParseError::Checksum => write!(f, "bad checksum"),
            ParseError::Malformed => write!(f, "malformed sentence"),
        }
    }
}

#[derive(Debug, Clone, Copy, PartialEq)]
pub enum Sentence {
    Odom(Odom),
    Llh(Llh),
    /// Known pose sentence, but the sensor has not filled it in yet.
    NotReady,
    Other,
}

/// `FP_A-ODOMENU` fields the stack uses. Quaternion is w, x, y, z.
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct Odom {
    pub pos: [f64; 3],
    pub quat: [f64; 4],
    pub vel: [f64; 3],
    pub rot: [f64; 3],
    pub fusion: i32,
    pub gnss1: i32,
    pub gnss2: i32,
}

#[derive(Debug, Clone, Copy, PartialEq)]
pub struct Llh {
    pub lat: f64,
    pub lon: f64,
    pub height: f64,
}

#[derive(Debug, Clone, Copy, PartialEq)]
pub struct Axle {
    pub x: f64,
    pub y: f64,
    pub heading: f64,
    pub speed_mps: f64,
}

#[derive(Debug, Deserialize, PartialEq)]
#[serde(deny_unknown_fields)]
pub struct Config {
    pub host: String,
    #[serde(default = "default_port")]
    pub port: u16,
    #[serde(default)]
    pub require_rtk: bool,
    #[serde(default = "default_true")]
    pub zero_origin: bool,
}

fn default_port() -> u16 {
    21000
}

fn default_true() -> bool {
    true
}

pub fn parse_config(text: &str) -> Result<Config, toml::de::Error> {
    toml::from_str(text)
}

pub fn config_problem(cfg: &Config) -> Option<&'static str> {
    if cfg.host.trim().is_empty() {
        Some("fixposition.toml host is empty")
    } else if cfg.port == 0 {
        Some("fixposition.toml port is 0")
    } else {
        None
    }
}

impl Odom {
    /// Fusion 2/3/4 is a running solution. `require_rtk` waits for a fixed fix.
    pub fn usable(&self, require_rtk: bool) -> bool {
        let [w, x, y, z] = self.quat;
        let valid_quat = w * w + x * x + y * y + z * z >= 1e-6;
        let fused = matches!(self.fusion, 2..=4);
        let rtk = !require_rtk || self.gnss1 == 8 || self.gnss2 == 8;
        valid_quat && fused && rtk
    }
}

pub fn parse_line(line: &str) -> Result<Sentence, ParseError> {
    let line = line.trim();
    if line.is_empty() {
        return Ok(Sentence::Other);
    }
    let Some(body) = checksum_body(line)? else {
        return Err(ParseError::Checksum);
    };
    let fields: Vec<&str> = body.split(',').collect();
    if fields.first().copied() != Some("FP") {
        return Ok(Sentence::Other);
    }
    match fields.get(1).copied() {
        Some("ODOMENU") => parse_odom(&fields),
        Some("LLH") => parse_llh(&fields),
        _ => Ok(Sentence::Other),
    }
}

fn checksum_body(line: &str) -> Result<Option<&str>, ParseError> {
    let Some(rest) = line.strip_prefix('$') else {
        return Err(ParseError::Malformed);
    };
    let Some((body, hex)) = rest.rsplit_once('*') else {
        return Err(ParseError::Malformed);
    };
    let Ok(expected) = u8::from_str_radix(hex.trim(), 16) else {
        return Err(ParseError::Malformed);
    };
    let got = body.bytes().fold(0u8, |acc, byte| acc ^ byte);
    Ok((got == expected).then_some(body))
}

fn parse_odom(fields: &[&str]) -> Result<Sentence, ParseError> {
    if fields.get(2).copied() != Some("1") {
        return Ok(Sentence::Other);
    }
    if fields.len() < 25 {
        return Err(ParseError::Malformed);
    }
    // Only require pos, quat, vel, rot, and fusion_status. Unused fields (acc,
    // imu_bias_status) or an absent second antenna (gnss2) may be empty.
    let mut core = [None; 13];
    for (i, slot) in core.iter_mut().enumerate() {
        *slot = number(fields[5 + i])?;
    }
    let fusion = number(fields[21])?;
    let gnss1 = number(fields[23])?.unwrap_or(0.0);
    let gnss2 = number(fields[24])?.unwrap_or(0.0);
    let Some(fusion) = fusion else {
        return Ok(Sentence::NotReady);
    };
    if core.iter().any(Option::is_none) {
        return Ok(Sentence::NotReady);
    }
    let n = |i: usize| core[i].unwrap();
    Ok(Sentence::Odom(Odom {
        pos: [n(0), n(1), n(2)],
        quat: [n(3), n(4), n(5), n(6)],
        vel: [n(7), n(8), n(9)],
        rot: [n(10), n(11), n(12)],
        fusion: fusion as i32,
        gnss1: gnss1 as i32,
        gnss2: gnss2 as i32,
    }))
}

fn parse_llh(fields: &[&str]) -> Result<Sentence, ParseError> {
    if fields.get(2).copied() != Some("1") {
        return Ok(Sentence::Other);
    }
    if fields.len() < 8 {
        return Err(ParseError::Malformed);
    }
    match (number(fields[5])?, number(fields[6])?, number(fields[7])?) {
        (Some(lat), Some(lon), Some(height)) => Ok(Sentence::Llh(Llh { lat, lon, height })),
        _ => Ok(Sentence::NotReady),
    }
}

fn number(field: &str) -> Result<Option<f64>, ParseError> {
    if field.is_empty() {
        return Ok(None);
    }
    let value: f64 = field.parse().map_err(|_| ParseError::Malformed)?;
    if value.is_finite() {
        Ok(Some(value))
    } else {
        Err(ParseError::Malformed)
    }
}

/// Complete lines in `buf`, leaving a trailing partial line. Slices from the
/// last `$` so binary frames sharing TCP0 do not corrupt a `$FP` line. Drops a
/// partial line that grows without a newline.
pub fn lines_from(buf: &mut Vec<u8>, chunk: &[u8]) -> Vec<String> {
    buf.extend_from_slice(chunk);
    let mut lines = Vec::new();
    while let Some(i) = buf.iter().position(|byte| *byte == b'\n') {
        let raw: Vec<u8> = buf.drain(..=i).collect();
        let mut end = raw.len() - 1;
        if end > 0 && raw[end - 1] == b'\r' {
            end -= 1;
        }
        let slice = &raw[..end];
        let start = slice.iter().rposition(|byte| *byte == b'$').unwrap_or(0);
        if let Ok(text) = std::str::from_utf8(&slice[start..]) {
            lines.push(text.to_string());
        }
    }
    if buf.len() > MAX_PARTIAL {
        buf.clear();
    }
    lines
}

pub fn enu_yaw(quat: [f64; 4]) -> f64 {
    let [w, x, y, z] = quat;
    (2.0 * (w * z + x * y)).atan2(w * w + x * x - y * y - z * z)
}

/// Wrap into `(-pi, pi]` to match `cev.interfaces.v1.Pose2`.
pub fn wrap_pi(angle: f64) -> f64 {
    let wrapped = (angle + PI).rem_euclid(2.0 * PI) - PI;
    if wrapped <= -PI { PI } else { wrapped }
}

/// Rear axle in ENU. `yaw_deg` is sensor +X counterclockwise from vehicle +X.
pub fn rear_axle(odom: &Odom, mount: &cev_config::FixpositionMount) -> Axle {
    let mount_yaw = mount.yaw_deg.to_radians();
    let heading = wrap_pi(enu_yaw(odom.quat) - mount_yaw);
    let (c, s) = (heading.cos(), heading.sin());
    let east = mount.x_m * c - mount.y_m * s;
    let north = mount.x_m * s + mount.y_m * c;
    let (vc, vs) = (mount_yaw.cos(), mount_yaw.sin());
    // Sensor-frame velocity into vehicle +X, then from the sensor to the axle.
    let speed = odom.vel[0] * vc - odom.vel[1] * vs + odom.rot[2] * mount.y_m;
    Axle {
        x: odom.pos[0] - east,
        y: odom.pos[1] - north,
        heading,
        speed_mps: speed,
    }
}

/// `enabled` latches the first rear-axle position as the local origin.
pub fn apply_origin(axle: &mut Axle, origin: &mut Option<(f64, f64)>, enabled: bool) {
    if !enabled {
        return;
    }
    let (ox, oy) = *origin.get_or_insert((axle.x, axle.y));
    axle.x -= ox;
    axle.y -= oy;
}

fn header(stamp_ns: u64, frame_id: &str) -> cev_interfaces::Header {
    cev_interfaces::Header {
        stamp_ns,
        frame_id: frame_id.into(),
        seq: 0,
    }
}

fn pose2(axle: &Axle) -> cev_interfaces::Pose2 {
    cev_interfaces::Pose2 {
        position: Some(cev_interfaces::Point2 {
            x: axle.x,
            y: axle.y,
        }),
        heading: axle.heading,
    }
}

pub fn encode_pose(axle: &Axle, stamp_ns: u64) -> Vec<u8> {
    cev_interfaces::Pose2Stamped {
        header: Some(header(stamp_ns, "world")),
        pose: Some(pose2(axle)),
        z_m: Some(0.0),
    }
    .encode_to_vec()
}

pub fn encode_state(axle: &Axle, steering: f64, stamp_ns: u64) -> Vec<u8> {
    cev_interfaces::VehicleState {
        header: Some(header(stamp_ns, "world")),
        pose: Some(pose2(axle)),
        speed_mps: axle.speed_mps,
        steering_rad: steering,
    }
    .encode_to_vec()
}

pub fn encode_pose_world(axle: &Axle, lidar: &cev_config::LidarMount, stamp_ns: u64) -> Vec<u8> {
    let (c, s) = (axle.heading.cos(), axle.heading.sin());
    let half = axle.heading / 2.0;
    cev_interfaces::Transform {
        header: Some(header(stamp_ns, "world")),
        translation: Some(cev_interfaces::Vector3 {
            x: axle.x + c * lidar.x_m - s * lidar.y_m,
            y: axle.y + s * lidar.x_m + c * lidar.y_m,
            z: lidar.z_m,
        }),
        rotation: Some(cev_interfaces::Quaternion {
            x: 0.0,
            y: 0.0,
            z: half.sin(),
            w: half.cos(),
        }),
    }
    .encode_to_vec()
}

pub fn encode_gps(llh: &Llh, stamp_ns: u64) -> Vec<u8> {
    cev_interfaces::GpsFix {
        header: Some(header(stamp_ns, "wgs84")),
        position: Some(cev_interfaces::GeoPoint {
            latitude_deg: llh.lat,
            longitude_deg: llh.lon,
            altitude_m: Some(llh.height),
        }),
    }
    .encode_to_vec()
}

pub fn steering_angle(bytes: &[u8]) -> Option<f64> {
    let msg = cev_interfaces::SteeringAngle::decode(bytes).ok()?;
    msg.angle_rad.is_finite().then_some(msg.angle_rad)
}

#[cfg(test)]
mod tests {
    use super::*;

    const ODOM: &str = "$FP,ODOMENU,1,2180,298591.500000,-1.8339,2.6517,-0.0584,0.556794,-0.042551,-0.007850,0.829523,2.2993,-1.6994,-0.0222,0.20063,0.08621,-1.21972,-3.6947,-3.3827,9.7482,4,1,8,8,1,0.00415,0.00946,0.00746,-0.00149,-0.00084,0.00025,0.00003,0.00003,0.00012,0.00000,0.00000,0.00000,0.01742,0.01146,0.01612,-0.00550,-0.00007,-0.00050*74";
    const LLH: &str = "$FP,LLH,1,2231,227563.250000,47.392357470,8.448121451,473.5857,0.04533,0.03363,0.02884,0.00417,0.00086,-0.00136*62";

    fn with_cs(body: &str) -> String {
        let sum = body.bytes().fold(0u8, |acc, byte| acc ^ byte);
        format!("${body}*{sum:02X}")
    }

    fn mount(x: f64, y: f64, yaw_deg: f64) -> cev_config::FixpositionMount {
        cev_config::FixpositionMount {
            x_m: x,
            y_m: y,
            z_m: 0.0,
            yaw_deg,
        }
    }

    fn facing(yaw: f64, pos: [f64; 3], vel: [f64; 3], rot_z: f64) -> Odom {
        let half = yaw / 2.0;
        Odom {
            pos,
            quat: [half.cos(), 0.0, 0.0, half.sin()],
            vel,
            rot: [0.0, 0.0, rot_z],
            fusion: 4,
            gnss1: 8,
            gnss2: 8,
        }
    }

    #[test]
    fn vendor_sentences_match_the_documented_fields() {
        let Sentence::Odom(odom) = parse_line(ODOM).unwrap() else {
            panic!("odom");
        };
        assert!((odom.pos[0] - -1.8339).abs() < 1e-9);
        assert_eq!(odom.fusion, 4);
        assert_eq!((odom.gnss1, odom.gnss2), (8, 8));
        assert!(odom.usable(true));

        let Sentence::Llh(llh) = parse_line(LLH).unwrap() else {
            panic!("llh");
        };
        assert!((llh.lat - 47.392357470).abs() < 1e-12);
        assert!((llh.height - 473.5857).abs() < 1e-9);
        let gps = cev_interfaces::GpsFix::decode(encode_gps(&llh, 1).as_slice()).unwrap();
        assert_eq!(gps.position.unwrap().altitude_m, Some(473.5857));
    }

    #[test]
    fn rejects_a_bad_checksum_and_handles_optional_or_empty_fields() {
        let mut bad = ODOM.to_string();
        bad.pop();
        bad.push('0');
        assert_eq!(parse_line(&bad), Err(ParseError::Checksum));

        let empty = with_cs("FP,ODOMENU,1,2180,1.0,,,,,,,,,,,,,,,,,,,,");
        assert_eq!(parse_line(&empty).unwrap(), Sentence::NotReady);
        let empty_llh = with_cs("FP,LLH,1,2180,1.0,,,");
        assert_eq!(parse_line(&empty_llh).unwrap(), Sentence::NotReady);

        // Single-antenna / empty acc and imu_bias_status still parse cleanly.
        let single_gnss = with_cs("FP,ODOMENU,1,2180,1.0,1,2,3,1,0,0,0,0,0,0,0,0,0,,,,4,,8,,");
        let Sentence::Odom(odom) = parse_line(&single_gnss).unwrap() else {
            panic!("single antenna odom");
        };
        assert_eq!((odom.gnss1, odom.gnss2), (8, 0));
        assert!(odom.usable(true));
    }

    #[test]
    fn fusion_rtk_and_zero_quaternion_gate() {
        let mut odom = facing(0.0, [0.0; 3], [0.0; 3], 0.0);
        for fusion in [2, 3, 4] {
            odom.fusion = fusion;
            assert!(odom.usable(false), "{fusion}");
        }
        odom.fusion = 0;
        assert!(!odom.usable(false));
        odom.fusion = 4;
        odom.gnss1 = 5;
        odom.gnss2 = 7;
        assert!(odom.usable(false));
        assert!(!odom.usable(true));
        odom.gnss2 = 8;
        assert!(odom.usable(true));
        odom.quat = [0.0; 4];
        assert!(!odom.usable(false));
    }

    #[test]
    fn lever_arm_east_north_and_yawed_mount() {
        let ahead = mount(1.0, 0.0, 0.0);
        let east = rear_axle(&facing(0.0, [10.0, 0.0, 0.0], [2.0, 0.0, 0.0], 0.0), &ahead);
        assert!((east.x - 9.0).abs() < 1e-9);
        assert!(east.y.abs() < 1e-9);
        assert!(east.heading.abs() < 1e-9);
        assert!((east.speed_mps - 2.0).abs() < 1e-9);

        let north = rear_axle(
            &facing(PI / 2.0, [0.0, 10.0, 0.0], [2.0, 0.0, 0.0], 0.0),
            &ahead,
        );
        assert!(north.x.abs() < 1e-9);
        assert!((north.y - 9.0).abs() < 1e-9);
        assert!((north.heading - PI / 2.0).abs() < 1e-9);

        // Sensor +X points left of the vehicle. Vehicle faces east at 2 m/s.
        let yawed = mount(1.0, 0.5, 90.0);
        let axle = rear_axle(
            &facing(PI / 2.0, [5.0, 5.0, 0.0], [0.0, -2.0, 0.0], 0.2),
            &yawed,
        );
        assert!((axle.x - 4.0).abs() < 1e-9, "{}", axle.x);
        assert!((axle.y - 4.5).abs() < 1e-9, "{}", axle.y);
        assert!(axle.heading.abs() < 1e-9, "{}", axle.heading);
        assert!((axle.speed_mps - 2.1).abs() < 1e-9, "{}", axle.speed_mps);
        assert_eq!(wrap_pi(PI), PI);
        assert_eq!(wrap_pi(-PI), PI);
    }

    #[test]
    fn zero_origin_anchors_the_first_fix() {
        let mut origin = None;
        let mut first = Axle {
            x: 10.0,
            y: 5.0,
            heading: 0.0,
            speed_mps: 0.0,
        };
        apply_origin(&mut first, &mut origin, true);
        assert_eq!((first.x, first.y), (0.0, 0.0));
        let mut second = Axle {
            x: 12.0,
            y: 5.0,
            heading: 0.1,
            speed_mps: 1.0,
        };
        apply_origin(&mut second, &mut origin, true);
        assert!((second.x - 2.0).abs() < 1e-12);
        assert!(second.y.abs() < 1e-12);
        assert_eq!(second.heading, 0.1);
    }

    #[test]
    fn pose_world_is_the_lidar_mount_at_the_axle_heading() {
        let axle = Axle {
            x: 1.0,
            y: 2.0,
            heading: PI / 2.0,
            speed_mps: 0.0,
        };
        let lidar = cev_config::LidarMount {
            x_m: 1.0,
            y_m: 0.0,
            z_m: 0.5,
            ..cev_config::LidarMount::default()
        };
        let msg = cev_interfaces::Transform::decode(encode_pose_world(&axle, &lidar, 7).as_slice())
            .unwrap();
        let t = msg.translation.unwrap();
        assert!((t.x - 1.0).abs() < 1e-9);
        assert!((t.y - 3.0).abs() < 1e-9);
        assert!((t.z - 0.5).abs() < 1e-9);
        assert_eq!(msg.header.unwrap().stamp_ns, 7);
        let pose = cev_interfaces::Pose2Stamped::decode(encode_pose(&axle, 7).as_slice()).unwrap();
        assert_eq!(pose.z_m, Some(0.0));
    }

    #[test]
    fn lines_split_across_chunks_skip_leading_binary_and_drop_stuck_buffers() {
        let mut buf = Vec::new();
        assert!(lines_from(&mut buf, b"\xff\xfe$FP,LLH").is_empty());
        let lines = lines_from(&mut buf, b"*00\r\nnext");
        assert_eq!(lines, vec!["$FP,LLH*00".to_string()]);
        assert_eq!(buf, b"next");
        buf.clear();
        lines_from(&mut buf, &vec![b'a'; MAX_PARTIAL + 1]);
        assert!(buf.is_empty());
    }

    #[test]
    fn empty_host_and_zero_port_are_rejected_and_defaults_match() {
        let cfg = parse_config("host = \"10.0.0.5\"\n").unwrap();
        assert_eq!(cfg.port, 21000);
        assert!(!cfg.require_rtk);
        assert!(cfg.zero_origin);
        assert!(config_problem(&cfg).is_none());
        let blank = parse_config("host = \"\"\n").unwrap();
        assert!(config_problem(&blank).is_some());
        let zero_port = parse_config("host = \"10.0.0.5\"\nport = 0\n").unwrap();
        assert!(config_problem(&zero_port).is_some());
        assert!(parse_config("host = \"a\"\nextra = 1\n").is_err());
    }
}
