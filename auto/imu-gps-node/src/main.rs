#[allow(dead_code)]
mod gps;
mod messages;
mod imu;

use std::time::{Duration, SystemTime, UNIX_EPOCH};

use crate::imu::Imu;
use prost::Message;
use zenoh::Wait;

fn stamp_ns() -> u64 {
    SystemTime::now()
        .duration_since(UNIX_EPOCH)
        .map(|d| d.as_nanos() as u64)
        .unwrap_or(0)
}

fn main() {
    let session = zenoh::open(zenoh::Config::default()).wait().expect("zenoh session");
    let publisher = session
        .declare_publisher("cev/sensors/imu")
        .wait()
        .expect("imu publisher");
    let mut imu = Imu::new("/dev/spidev0.0").expect("Failed to initialize IMU");
    let period = Duration::from_millis(100);
    loop {
        match imu.read() {
            Ok(data) => {
                let msg = cev_interfaces::Imu {
                    stamp_ns: stamp_ns(),
                    linear_acceleration: Some(cev_interfaces::Vector3 {
                        x: data.accel_x,
                        y: data.accel_y,
                        z: data.accel_z,
                    }),
                    angular_velocity: Some(cev_interfaces::Vector3 {
                        x: data.gyro_x,
                        y: data.gyro_y,
                        z: data.gyro_z,
                    }),
                };
                if let Err(error) = publisher.put(msg.encode_to_vec()).wait() {
                    eprintln!("IMU publish: {error}");
                }
            }
            Err(e) => {
                eprintln!("IMU: {e}");
            }
        }
        std::thread::sleep(period);
    }
}
