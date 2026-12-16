//! Live read-only smoke test against real bench hardware over Orion:
//! - Raze #2 (`orion+tcp://172.31.209.217:9200`)
//! - 5 ESP32s (`orion+tcp://127.0.0.1:9210`)
//!
//! Uses `/home/sozo/.local/share/atlas/orion-operator.key` automatically (or `PDLIB_KEY`).
//! Strictly read-only: never mutates board state or flashes anything.

use pdlib::{Imu, Raze, Sensor};
use std::thread;
use std::time::{Duration, Instant};

fn main() {
    let raze_addr = std::env::var("PDLIB_RAZE_ADDR")
        .unwrap_or_else(|_| "orion+tcp://172.31.209.217:9200".to_owned());
    let esp_addr =
        std::env::var("PDLIB_ESP_ADDR").unwrap_or_else(|_| "orion+tcp://127.0.0.1:9210".to_owned());

    println!("=== PDLib Live Read-Only Smoke Test ===");
    println!("Raze endpoint:  {raze_addr}");
    println!("ESP32 endpoint: {esp_addr}");

    // Zero connect() ceremony: just construct devices directly!
    let raze = Raze::new(&raze_addr);
    let raze_imu = Imu::new(&raze_addr);
    let raze_power = Sensor::new(&raze_addr);
    let esp_board = Raze::new(&esp_addr);
    let esp_telemetry = Sensor::new(&esp_addr);

    let raze_ok = raze.wait_connected(Duration::from_secs(5));
    let esp_ok = esp_board.wait_connected(Duration::from_secs(5));
    println!("Connected: raze={raze_ok}, esp32_gateway={esp_ok}");

    // Allow resource discovery and initial topic samples to stream in.
    let deadline = Instant::now() + Duration::from_secs(3);
    while Instant::now() < deadline {
        thread::sleep(Duration::from_millis(100));
        let devs = pdlib::devices();
        if devs.iter().any(|d| d.name.starts_with("helios-raze"))
            && devs.iter().any(|d| d.name.starts_with("helios-esp32"))
        {
            break;
        }
    }
    thread::sleep(Duration::from_millis(800));

    let devices = pdlib::devices();
    let raze_devs: Vec<_> = devices.iter().filter(|d| d.endpoint == raze_addr).collect();
    let esp_devs: Vec<_> = devices.iter().filter(|d| d.endpoint == esp_addr).collect();
    let esp_helios: Vec<_> = esp_devs
        .iter()
        .filter(|d| d.name.starts_with("helios-esp32"))
        .collect();

    println!(
        "Discovered {} total resources ({} on Raze #2, {} on ESP32 gateway incl. {} helios-esp32-* boards):",
        devices.len(),
        raze_devs.len(),
        esp_devs.len(),
        esp_helios.len(),
    );
    for d in &raze_devs {
        if d.name.starts_with("helios-") || d.name == "lemnos.imu" || d.name == "lemnos.power" {
            println!(
                "  [Raze] {} (kind={}, topics={}, actions={})",
                d.name,
                d.kind,
                d.topics.len(),
                d.actions.len()
            );
        }
    }
    for d in &esp_helios {
        println!(
            "  [ESP32] {} (kind={}, topics={}, actions={})",
            d.name,
            d.kind,
            d.topics.len(),
            d.actions.len()
        );
    }

    // Read live Raze #2 pipelines, detections, IMU, and scalars (strictly read-only):
    if raze_ok {
        let pipes = raze.pipelines();
        println!("Raze #2 pipelines ({}): {:?}", pipes.len(), pipes);

        let pose_sig = raze.robot_pose();
        let tags_sig = raze.april_tags();
        let imu_sig = raze_imu.sample();
        let _ = (pose_sig.refresh(), tags_sig.refresh(), imu_sig.refresh());

        println!(
            "Raze #2 vision stream: tags_present={} tag_count={} pose_present={} age={:.3}s",
            tags_sig.is_present(),
            tags_sig.get().len(),
            pose_sig.is_present(),
            tags_sig.age_seconds(),
        );
        if let Ok(s) = imu_sig.require() {
            println!(
                "Raze #2 IMU: roll={:.3} pitch={:.3} yaw={:.3} rad | accel=({:.2},{:.2},{:.2}) m/s^2 | rate={:.1}Hz | seq={} age={:.3}s",
                s.roll_rad,
                s.pitch_rad,
                s.yaw_rad,
                s.accel_mps2.x,
                s.accel_mps2.y,
                s.accel_mps2.z,
                s.rate_hz,
                imu_sig.sequence(),
                imu_sig.age_seconds(),
            );
        } else {
            println!("Raze #2 IMU status: {:?}", imu_sig.status());
        }

        let raze_fields = raze_power.fields();
        println!(
            "Raze #2 observed scalar fields ({}): {:?}",
            raze_fields.len(),
            &raze_fields[..raze_fields.len().min(8)]
        );
        if let Ok((pose, tags)) = raze.query_detections() {
            println!(
                "Raze #2 action board.pipeline.detections: tags={} has_robot_pose={}",
                tags.len(),
                pose.is_some()
            );
        }
    }

    // Read live ESP32 telemetry & detections per board:
    if esp_ok {
        let esp_fields = esp_telemetry.fields();
        println!(
            "ESP32 gateway observed scalar fields ({}): {:?}",
            esp_fields.len(),
            esp_fields
        );
        for d in &esp_helios {
            let target = format!("{esp_addr}/{}", d.name);
            let board_cam = Raze::new(&target);
            let board_sensor = Sensor::new(&target);
            let fps_sig = board_sensor.scalar("fps");
            let det_summary = board_cam.query_detections().map(|(_, t)| t.len());
            println!(
                "  [ESP32 {}] fps={:?} (status={:?}) detections_action={:?}",
                d.name,
                fps_sig.refresh().try_get(),
                fps_sig.status(),
                det_summary
            );
        }
    }
}
