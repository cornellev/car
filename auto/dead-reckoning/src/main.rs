use prost::Message;
use std::f64::consts::PI;
use std::sync::OnceLock;
use std::time::{Duration, Instant, SystemTime, UNIX_EPOCH};
use tokio::time::{MissedTickBehavior, interval};

const LEFT_RPM: &str = "cev/sensors/wheels/left_rpm";
const RIGHT_RPM: &str = "cev/sensors/wheels/right_rpm";
const STEERING: &str = "cev/sensors/steering/steering_angle";
const POSE: &str = "cev/localization/pose";
const ESTIMATE: &str = "cev/localization/dead_reckoning";
const POSE_WORLD: &str = "cev/sensors/pose_world";
const STATE: &str = "cev/vehicle/state";

// merceves, used when cars/<car>/hardware.toml is absent.
// Topic names say rpm. The numbers are revolutions per second; do not divide by 60.
const WHEEL_RADIUS: f64 = 0.130091; // meters
const WHEELBASE: f64 = 0.6604; // meters
const LIDAR_MOUNT: (f64, f64, f64) = (0.0, 0.0, 0.0);

const PUBLISH_HZ: u64 = 50;
const SENSOR_TIMEOUT: Duration = Duration::from_millis(200);

#[derive(Debug, Clone, Copy, Default)]
struct Location {
    x: f64,
    y: f64,
}

#[derive(Debug, Clone, Copy, Default)]
struct Pose {
    location: Location,
    heading: f64,
}

#[derive(Clone, Copy)]
struct Measurement {
    value: f64,
    received_at: Instant,
}

#[derive(Default)]
struct Sensors {
    left: Option<Measurement>,
    right: Option<Measurement>,
    steering: Option<Measurement>,
}

impl Sensors {
    fn ready(&self, now: Instant) -> Option<(f64, f64, f64)> {
        let l = self.left?;
        let r = self.right?;
        let s = self.steering?;

        for m in [l, r, s] {
            if now.duration_since(m.received_at) > SENSOR_TIMEOUT {
                return None;
            }
        }

        Some((l.value, r.value, s.value))
    }
}

fn hardware() -> Option<&'static cev_config::Hardware> {
    static HW: OnceLock<Option<cev_config::Hardware>> = OnceLock::new();
    HW.get_or_init(cev_config::Hardware::from_env).as_ref()
}

fn wheel_radius() -> f64 {
    hardware().map(|h| h.wheel_radius_m).unwrap_or(WHEEL_RADIUS)
}

fn wheelbase() -> f64 {
    hardware().map(|h| h.wheelbase_m).unwrap_or(WHEELBASE)
}

fn lidar_mount() -> (f64, f64, f64) {
    hardware()
        .map(|h| (h.lidar.x_m, h.lidar.y_m, h.lidar.z_m))
        .unwrap_or(LIDAR_MOUNT)
}

fn now_ns() -> u64 {
    SystemTime::now()
        .duration_since(UNIX_EPOCH)
        .map(|d| d.as_nanos() as u64)
        .unwrap_or(0)
}

fn decode_wheel(bytes: &[u8]) -> Option<f64> {
    let msg = cev_interfaces::WheelSpeed::decode(bytes).ok()?;
    msg.rev_per_s.is_finite().then_some(msg.rev_per_s)
}

fn decode_steer(bytes: &[u8]) -> Option<f64> {
    let msg = cev_interfaces::SteeringAngle::decode(bytes).ok()?;
    msg.angle_rad.is_finite().then_some(msg.angle_rad)
}

fn seed_from_pose(bytes: &[u8]) -> Option<Pose> {
    let msg = cev_interfaces::Pose2Stamped::decode(bytes).ok()?;
    let pose = msg.pose?;
    let point = pose.position?;
    (point.x.is_finite() && point.y.is_finite() && pose.heading.is_finite()).then_some(Pose {
        location: Location { x: point.x, y: point.y },
        heading: pose.heading,
    })
}

fn publishes_pose_world(compare: bool) -> bool {
    !compare
}

fn normalize_angle(angle: f64) -> f64 {
    (angle + PI).rem_euclid(2.0 * PI) - PI
}

fn integrate(pose: &mut Pose, left_rps: f64, right_rps: f64, steering: f64, dt: f64) {
    let velocity = PI * wheel_radius() * (left_rps + right_rps);
    let yaw_rate = velocity * steering.tan() / wheelbase();
    let delta_heading = yaw_rate * dt;
    let midpoint_heading = pose.heading + delta_heading / 2.0;

    pose.location.x += velocity * dt * midpoint_heading.cos();
    pose.location.y += velocity * dt * midpoint_heading.sin();
    pose.heading = normalize_angle(pose.heading + delta_heading);
}

fn header(stamp_ns: u64) -> cev_interfaces::Header {
    cev_interfaces::Header {
        stamp_ns,
        frame_id: "world".into(),
        seq: 0,
    }
}

fn pose2(pose: &Pose) -> cev_interfaces::Pose2 {
    cev_interfaces::Pose2 {
        position: Some(cev_interfaces::Point2 {
            x: pose.location.x,
            y: pose.location.y,
        }),
        heading: pose.heading,
    }
}

fn encode_pose(pose: &Pose, stamp_ns: u64) -> Vec<u8> {
    cev_interfaces::Pose2Stamped {
        header: Some(header(stamp_ns)),
        pose: Some(pose2(pose)),
        z_m: Some(0.0),
    }
    .encode_to_vec()
}

fn encode_state(pose: &Pose, speed: f64, steering: f64, stamp_ns: u64) -> Vec<u8> {
    cev_interfaces::VehicleState {
        header: Some(header(stamp_ns)),
        pose: Some(pose2(pose)),
        speed_mps: speed,
        steering_rad: steering,
    }
    .encode_to_vec()
}

/// Lidar pose in the world. The mount from hardware.toml is already applied,
/// so perception should subscribe here and not apply the mount again.
fn encode_pose_world(pose: &Pose, stamp_ns: u64) -> Vec<u8> {
    let (mx, my, mz) = lidar_mount();
    let (c, s) = (pose.heading.cos(), pose.heading.sin());
    let half = pose.heading / 2.0;
    cev_interfaces::Transform {
        header: Some(header(stamp_ns)),
        translation: Some(cev_interfaces::Vector3 {
            x: pose.location.x + c * mx - s * my,
            y: pose.location.y + s * mx + c * my,
            z: mz,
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

#[tokio::main]
async fn main() -> zenoh::Result<()> {
    let session = zenoh::open(zenoh::Config::default()).await?;
    // Sim passes this so the bridge keeps the truth pose and this node only publishes the estimate.
    let compare = std::env::args().any(|arg| arg == "--compare");

    let left_sub = session.declare_subscriber(LEFT_RPM).await?;
    let right_sub = session.declare_subscriber(RIGHT_RPM).await?;
    let steering_sub = session.declare_subscriber(STEERING).await?;
    let mut pose_sub = if compare {
        Some(session.declare_subscriber(POSE).await?)
    } else {
        None
    };

    let pose_pub = if compare { None } else { Some(session.declare_publisher(POSE).await?) };
    let state_pub = if compare { None } else { Some(session.declare_publisher(STATE).await?) };
    let estimate = if compare { Some(session.declare_publisher(ESTIMATE).await?) } else { None };
    // --compare shadows another pose source. That source owns pose_world.
    let world = if publishes_pose_world(compare) {
        Some(session.declare_publisher(POSE_WORLD).await?)
    } else {
        None
    };

    let mut sensors = Sensors::default();
    let mut pose = Pose::default();
    let mut seeded = !compare;

    let mut ticker = interval(Duration::from_secs_f64(1.0 / PUBLISH_HZ as f64));
    ticker.set_missed_tick_behavior(MissedTickBehavior::Skip);

    let mut last_update = Instant::now();

    loop {
        tokio::select! {
            result = left_sub.recv_async() => {
                let sample = result?;
                if let Some(value) = decode_wheel(&sample.payload().to_bytes()) {
                    sensors.left = Some(Measurement { value, received_at: Instant::now() });
                }
            }
            result = right_sub.recv_async() => {
                let sample = result?;
                if let Some(value) = decode_wheel(&sample.payload().to_bytes()) {
                    sensors.right = Some(Measurement { value, received_at: Instant::now() });
                }
            }
            result = steering_sub.recv_async() => {
                let sample = result?;
                if let Some(value) = decode_steer(&sample.payload().to_bytes()) {
                    sensors.steering = Some(Measurement { value, received_at: Instant::now() });
                }
            }
            result = async {
                match pose_sub.as_mut() {
                    Some(sub) => sub.recv_async().await,
                    None => std::future::pending().await,
                }
            }, if compare => {
                let sample = result?;
                if !seeded {
                    if let Some(origin) = seed_from_pose(&sample.payload().to_bytes()) {
                        pose = origin;
                        seeded = true;
                    }
                }
            }
            _ = ticker.tick() => {
                let now = Instant::now();
                let dt = now.duration_since(last_update).as_secs_f64();
                last_update = now;
                if !seeded {
                    continue;
                }

                let (speed, steer) = if let Some((left, right, steering)) = sensors.ready(now) {
                    integrate(&mut pose, left, right, steering, dt);
                    (PI * wheel_radius() * (left + right), steering)
                } else {
                    (0.0, 0.0)
                };

                let stamp = now_ns();
                let body = encode_pose(&pose, stamp);
                if let Some(publisher) = &pose_pub {
                    publisher.put(body.clone()).await?;
                }
                if let Some(publisher) = &state_pub {
                    publisher.put(encode_state(&pose, speed, steer, stamp)).await?;
                }
                if let Some(publisher) = &estimate {
                    publisher.put(body).await?;
                }
                if let Some(publisher) = &world {
                    publisher.put(encode_pose_world(&pose, stamp)).await?;
                }
            }
        }
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    fn stamped(x: f64, y: f64, heading: f64) -> Vec<u8> {
        cev_interfaces::Pose2Stamped {
            header: None,
            pose: Some(cev_interfaces::Pose2 {
                position: Some(cev_interfaces::Point2 { x, y }),
                heading,
            }),
            z_m: None,
        }
        .encode_to_vec()
    }

    #[test]
    fn compare_does_not_own_pose_world() {
        assert!(!publishes_pose_world(true));
        assert!(publishes_pose_world(false));
    }

    #[test]
    fn seeds_only_a_finite_pose() {
        let pose = seed_from_pose(&stamped(-0.07, 1.09, 1.61)).unwrap();
        assert_eq!(pose.location.x, -0.07);
        assert_eq!(pose.location.y, 1.09);
        assert_eq!(pose.heading, 1.61);
        assert!(seed_from_pose(b"nope").is_none());
        assert!(seed_from_pose(&stamped(f64::NAN, 0.0, 0.0)).is_none());
    }

    #[test]
    fn decodes_wheel_speed_not_raw_bytes() {
        let msg = cev_interfaces::WheelSpeed { stamp_ns: 1, rev_per_s: 12.5 };
        assert_eq!(decode_wheel(&msg.encode_to_vec()), Some(12.5));
        assert!(decode_wheel(&1.0f32.to_le_bytes()).is_none());
    }

    #[test]
    fn straight_drive_one_second() {
        let mut pose = Pose::default();
        integrate(&mut pose, 1.0, 1.0, 0.0, 1.0);
        let expected = 2.0 * PI * WHEEL_RADIUS;
        assert!((pose.location.x - expected).abs() < 1e-9);
        assert!(pose.location.y.abs() < 1e-9);
        assert!(pose.heading.abs() < 1e-9);
    }

    #[test]
    fn pose_world_is_yaw_quaternion() {
        let mut pose = Pose::default();
        pose.heading = PI / 2.0;
        let msg = cev_interfaces::Transform::decode(encode_pose_world(&pose, 0).as_slice()).unwrap();
        let q = msg.rotation.unwrap();
        assert!(q.x.abs() < 1e-12 && q.y.abs() < 1e-12);
        assert!((q.z - (PI / 4.0).sin()).abs() < 1e-9);
        assert!((q.w - (PI / 4.0).cos()).abs() < 1e-9);
    }
}
