//! Publish gamepad sticks for teleop: left stick x steers, right stick y drives (up is forward).
//! The triggers aren't used: on our controller, LT wraps from 255 back to 0 when fully pressed.
//!
//! usage: gamepad
//! Publishes an AckermannCommand on `cev/commands/control` at 50 Hz.
//! No gamepad keeps publishing zeros; teleop holds the last sample.

use std::sync::OnceLock;
use std::time::{Duration, SystemTime, UNIX_EPOCH};

use gilrs::{Axis, EventType, Gilrs};
use prost::Message;

const SEND_PERIOD: Duration = Duration::from_millis(20); // match teleop's serial rate
const COMMAND_KEY: &str = "cev/commands/control"; // teleop's config::ACKERMANN_KEY

const STICK_DEADZONE: f32 = 0.1;
// Same units teleop consumes: radians and m/s. Full stick is the 11 deg limit
// and 1.2 m/s, which is 0.6 of the 2 m/s full-scale duty.
const MAX_STEERING_RAD: f32 = 11.0_f32.to_radians();
const MAX_SPEED_MPS: f32 = 1.2;

fn max_steering_rad() -> f32 {
    static HW: OnceLock<Option<cev_config::Hardware>> = OnceLock::new();
    HW.get_or_init(cev_config::Hardware::from_env)
        .as_ref()
        .map(|hw| hw.max_steering_rad() as f32)
        .unwrap_or(MAX_STEERING_RAD)
}

fn now_ns() -> u64 {
    SystemTime::now()
        .duration_since(UNIX_EPOCH)
        .map(|d| d.as_nanos() as u64)
        .unwrap_or(0)
}

// zero inside the deadzone, then rescaled so the output still reaches 1.0 at full stick
fn deadzone(value: f32) -> f32 {
    if value.abs() < STICK_DEADZONE {
        0.0
    } else {
        (value - STICK_DEADZONE * value.signum()) / (1.0 - STICK_DEADZONE)
    }
}

fn axes_to_command(stick_x: f32, stick_y: f32) -> cev_interfaces::AckermannCommand {
    cev_interfaces::AckermannCommand {
        header: None,
        steering_angle_rad: (deadzone(stick_x) * max_steering_rad()) as f64,
        speed_mps: (deadzone(stick_y) * MAX_SPEED_MPS) as f64,
    }
}

fn read_command(gilrs: &mut Gilrs) -> cev_interfaces::AckermannCommand {
    while let Some(event) = gilrs.next_event() {
        match event.event {
            EventType::Connected => {
                eprintln!("gamepad connected: {}", gilrs.gamepad(event.id).name())
            }
            EventType::Disconnected => eprintln!("gamepad disconnected, stopping"),
            _ => {}
        }
    }

    match gilrs.gamepads().next() {
        Some((_, pad)) => {
            axes_to_command(pad.value(Axis::LeftStickX), pad.value(Axis::RightStickY))
        }
        None => cev_interfaces::AckermannCommand {
            header: None,
            steering_angle_rad: 0.0,
            speed_mps: 0.0,
        },
    }
}

#[tokio::main(flavor = "multi_thread", worker_threads = 1)]
async fn main() -> Result<(), Box<dyn std::error::Error + Send + Sync>> {
    let mut pads = Gilrs::new().expect("failed to start gamepad input");
    for (_, pad) in pads.gamepads() {
        eprintln!("gamepad: {}", pad.name());
    }

    let session = zenoh::open(zenoh::Config::default()).await.unwrap();
    let publisher = session.declare_publisher(COMMAND_KEY).await?;

    loop {
        let mut command = read_command(&mut pads);
        command.header = Some(cev_interfaces::Header {
            stamp_ns: now_ns(),
            frame_id: "body".into(),
            seq: 0,
        });
        if let Err(e) = publisher.put(command.encode_to_vec()).await {
            eprintln!("publish failed: {e}");
        }
        tokio::time::sleep(SEND_PERIOD).await;
    }
}

#[cfg(test)]
mod tests {
    use prost::Message;
    use super::*;

    #[test]
    fn sticks_scale_into_the_teleop_command() {
        let stopped = axes_to_command(0.05, -0.05);
        assert_eq!(stopped.steering_angle_rad, 0.0);
        assert_eq!(stopped.speed_mps, 0.0);

        let full = axes_to_command(1.0, 1.0);
        let back = cev_interfaces::AckermannCommand::decode(full.encode_to_vec().as_slice()).unwrap();
        assert!((back.steering_angle_rad - MAX_STEERING_RAD as f64).abs() < 1e-9);
        assert!((back.speed_mps - 1.2).abs() < 1e-6);
    }
}
