//! Read a Vision-RTK 2 and publish the stack's rear-axle pose.

use std::path::PathBuf;
use std::sync::{Arc, Mutex};
use std::time::{Duration, Instant, SystemTime, UNIX_EPOCH};

use anyhow::{Context, Result};
use fixposition::{Axle, Config, Sentence};
use socket2::{SockRef, TcpKeepalive};
use tokio::io::AsyncReadExt;
use tokio::net::TcpStream;

const READ_IDLE: Duration = Duration::from_secs(3);
const STEER_TIMEOUT: Duration = Duration::from_millis(200);
const RETRY: Duration = Duration::from_secs(1);

#[derive(Clone, Copy)]
struct Steer {
    angle: f64,
    at: Instant,
}

fn die(message: &str) -> ! {
    eprintln!("fixposition: {message}");
    std::process::exit(1);
}

fn ze<T>(result: Result<T, Box<dyn std::error::Error + Send + Sync>>, what: &str) -> Result<T> {
    result.map_err(|err| anyhow::anyhow!("{what}: {err}"))
}

fn stamp_ns() -> u64 {
    SystemTime::now()
        .duration_since(UNIX_EPOCH)
        .map(|d| d.as_nanos() as u64)
        .unwrap_or(0)
}

fn load() -> (Config, cev_config::FixpositionMount, cev_config::LidarMount) {
    let dir = std::env::var_os("CEV_CAR_DIR").unwrap_or_else(|| die("CEV_CAR_DIR is unset"));
    let dir = PathBuf::from(dir);
    let text = match std::fs::read_to_string(dir.join("fixposition.toml")) {
        Ok(text) => text,
        Err(err) => die(&format!("reading fixposition.toml: {err}")),
    };
    let cfg = match fixposition::parse_config(&text) {
        Ok(cfg) => cfg,
        Err(err) => die(&format!("fixposition.toml: {err}")),
    };
    if let Some(problem) = fixposition::config_problem(&cfg) {
        die(problem);
    }
    let hardware = match cev_config::Hardware::load(&dir) {
        Ok(Some(hardware)) => hardware,
        Ok(None) => die("hardware.toml is missing"),
        Err(err) => die(&err.to_string()),
    };
    let Some(mount) = hardware.fixposition else {
        die("hardware.toml is missing [fixposition]");
    };
    (cfg, mount, hardware.lidar)
}

fn steer_now(steering: &Mutex<Option<Steer>>) -> f64 {
    match *steering.lock().unwrap() {
        Some(steer) if steer.at.elapsed() < STEER_TIMEOUT => steer.angle,
        _ => 0.0,
    }
}

#[tokio::main]
async fn main() -> Result<()> {
    let (cfg, mount, lidar) = load();
    eprintln!(
        "fixposition: {}:{} lever x={} y={} z={} yaw={}° require_rtk={} zero_origin={}",
        cfg.host,
        cfg.port,
        mount.x_m,
        mount.y_m,
        mount.z_m,
        mount.yaw_deg,
        cfg.require_rtk,
        cfg.zero_origin
    );

    let session = ze(zenoh::open(zenoh::Config::default()).await, "zenoh session")?;
    let pose_pub = ze(
        session.declare_publisher("cev/localization/pose").await,
        "pose",
    )?;
    let state_pub = ze(
        session.declare_publisher("cev/vehicle/state").await,
        "state",
    )?;
    let world_pub = ze(
        session.declare_publisher("cev/sensors/pose_world").await,
        "pose_world",
    )?;
    let gps_pub = ze(
        session.declare_publisher("cev/sensors/gps/position").await,
        "gps",
    )?;
    let steering_sub = ze(
        session
            .declare_subscriber("cev/sensors/steering/steering_angle")
            .await,
        "steering",
    )?;

    let steering = Arc::new(Mutex::new(None::<Steer>));
    {
        let steering = Arc::clone(&steering);
        tokio::spawn(async move {
            loop {
                let Ok(sample) = steering_sub.recv_async().await else {
                    break;
                };
                if let Some(angle) = fixposition::steering_angle(&sample.payload().to_bytes()) {
                    *steering.lock().unwrap() = Some(Steer {
                        angle,
                        at: Instant::now(),
                    });
                }
            }
        });
    }

    let addr = format!("{}:{}", cfg.host, cfg.port);
    // shortcut: origin latches for this process. A sensor reboot that resets ENU0 jumps the pose; restart the node.
    let mut origin = None;
    let mut announced_gap = false;
    let mut last_fusion = None;
    loop {
        match session_once(
            &addr,
            &cfg,
            &mount,
            &lidar,
            &pose_pub,
            &state_pub,
            &world_pub,
            &gps_pub,
            &steering,
            &mut origin,
            &mut announced_gap,
            &mut last_fusion,
        )
        .await
        {
            Ok(()) => eprintln!("fixposition: connection closed"),
            Err(err) => eprintln!("fixposition: {err:#}"),
        }
        tokio::time::sleep(RETRY).await;
    }
}

async fn session_once(
    addr: &str,
    cfg: &Config,
    mount: &cev_config::FixpositionMount,
    lidar: &cev_config::LidarMount,
    pose_pub: &zenoh::pubsub::Publisher<'_>,
    state_pub: &zenoh::pubsub::Publisher<'_>,
    world_pub: &zenoh::pubsub::Publisher<'_>,
    gps_pub: &zenoh::pubsub::Publisher<'_>,
    steering: &Mutex<Option<Steer>>,
    origin: &mut Option<(f64, f64)>,
    announced_gap: &mut bool,
    last_fusion: &mut Option<i32>,
) -> Result<()> {
    let stream = tokio::time::timeout(Duration::from_secs(5), TcpStream::connect(addr))
        .await
        .context("connect timed out")??;
    stream.set_nodelay(true).ok();
    let keepalive = TcpKeepalive::new()
        .with_time(Duration::from_secs(2))
        .with_interval(Duration::from_secs(1));
    SockRef::from(&stream)
        .set_tcp_keepalive(&keepalive)
        .context("tcp keepalive")?;
    eprintln!("fixposition: connected to {addr}");

    let mut stream = stream;
    let mut chunk = [0u8; 2048];
    let mut acc = Vec::new();
    let mut last_rx = tokio::time::Instant::now();
    loop {
        let idle = tokio::time::sleep_until(last_rx + READ_IDLE);
        tokio::select! {
            read = stream.read(&mut chunk) => {
                let n = read.context("read")?;
                if n == 0 {
                    return Ok(());
                }
                last_rx = tokio::time::Instant::now();
                for line in fixposition::lines_from(&mut acc, &chunk[..n]) {
                    publish_line(
                        &line, cfg, mount, lidar, pose_pub, state_pub, world_pub, gps_pub,
                        steering, origin, announced_gap, last_fusion,
                    ).await?;
                }
            }
            _ = idle => {
                anyhow::bail!("read timed out");
            }
        }
    }
}

async fn publish_line(
    line: &str,
    cfg: &Config,
    mount: &cev_config::FixpositionMount,
    lidar: &cev_config::LidarMount,
    pose_pub: &zenoh::pubsub::Publisher<'_>,
    state_pub: &zenoh::pubsub::Publisher<'_>,
    world_pub: &zenoh::pubsub::Publisher<'_>,
    gps_pub: &zenoh::pubsub::Publisher<'_>,
    steering: &Mutex<Option<Steer>>,
    origin: &mut Option<(f64, f64)>,
    announced_gap: &mut bool,
    last_fusion: &mut Option<i32>,
) -> Result<()> {
    match fixposition::parse_line(line) {
        Ok(Sentence::Odom(odom)) => {
            if *last_fusion != Some(odom.fusion) {
                eprintln!(
                    "fixposition: fusion {} gnss {} {}",
                    odom.fusion, odom.gnss1, odom.gnss2
                );
                *last_fusion = Some(odom.fusion);
            }
            if !odom.usable(cfg.require_rtk) {
                return Ok(());
            }
            let mut axle: Axle = fixposition::rear_axle(&odom, mount);
            fixposition::apply_origin(&mut axle, origin, cfg.zero_origin);
            let stamp = stamp_ns();
            let steer = steer_now(steering);
            ze(
                pose_pub.put(fixposition::encode_pose(&axle, stamp)).await,
                "publish pose",
            )?;
            ze(
                state_pub
                    .put(fixposition::encode_state(&axle, steer, stamp))
                    .await,
                "publish state",
            )?;
            ze(
                world_pub
                    .put(fixposition::encode_pose_world(&axle, lidar, stamp))
                    .await,
                "publish pose_world",
            )?;
        }
        Ok(Sentence::Llh(llh)) => {
            ze(
                gps_pub.put(fixposition::encode_gps(&llh, stamp_ns())).await,
                "publish gps",
            )?;
        }
        Ok(Sentence::NotReady) => {
            if !*announced_gap {
                eprintln!("fixposition: fusion output is not ready");
                *announced_gap = true;
            }
        }
        Ok(Sentence::Other) => {}
        Err(err) => eprintln!("fixposition: {err}"),
    }
    Ok(())
}
