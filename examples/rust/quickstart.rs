//! PDLib Rust quickstart — zero connect() ceremony, multiple pipelines,
//! per-signal chainable `.refresh()`, `age_seconds()` / `has_updated()`, and fail-loud reads.

use pdlib::{
    Color, Imu, ImuSample, LedPattern, LedRing, Pipeline, Pose3d, PoseEstimate, Quaternion, Raze,
    Sensor, SignalError, Vec3, use_simulated,
};
use std::assert_matches;
use std::time::Duration;

fn main() {
    // Optional: deterministic offline simulation for local development & CI.
    // Omit this line on a real SystemCore / Raze / PC and PDLib auto-connects over Orion.
    let sim = use_simulated();

    let front = Raze::new("raze-front");
    let reef = front.pipeline("reef-loc");
    let barge = front.pipeline("barge-loc");
    let algae = Pipeline::new("172.31.209.217", "algae-detector");
    let imu = Imu::new("systemcore");
    let led = LedRing::new("esp32-p4");
    let power = Sensor::new("lemnos.power");

    let reef_pose = reef.pose();
    let barge_pose = barge.pose();
    let algae_x = algae.output("centroid_x");
    let imu_sig = imu.sample();
    let bus_v = power.scalar("bus_voltage");

    // Checked fail-loud read before any frame arrives:
    assert_matches!(
        algae_x.refresh().require_f64(),
        Err(SignalError::Missing { .. })
    );
    assert!(!algae_x.is_present());

    // Simulate incoming hardware frames:
    sim.inject_pose(
        "raze-front",
        "reef-loc",
        PoseEstimate {
            pose: Pose3d::from_xyz_rpy(3.45, 2.10, 0.0, 0.0, 0.0, 0.25),
            timestamp_ns: 10_000_000_000,
            tag_count: 2,
            avg_tag_dist_m: 1.9,
            ambiguity: 0.02,
            tag_ids: vec![7, 8],
            ..PoseEstimate::default()
        },
    );
    sim.inject_pose(
        "raze-front",
        "barge-loc",
        PoseEstimate {
            pose: Pose3d::from_xyz_rpy(8.50, 4.00, 0.0, 0.0, 0.0, -0.4),
            timestamp_ns: 10_010_000_000,
            tag_count: 1,
            avg_tag_dist_m: 3.1,
            ambiguity: 0.04,
            tag_ids: vec![14],
            ..PoseEstimate::default()
        },
    );
    sim.inject_port(
        "172.31.209.217",
        "algae-detector",
        "centroid_x",
        318.5_f64,
        10_020_000_000,
    );
    sim.inject_imu(
        "systemcore",
        ImuSample {
            orientation: Quaternion::from_rpy(0.0, 0.0, 0.52),
            yaw_rad: 0.52,
            accel_mps2: Vec3::new(0.0, 0.0, 9.81),
            rate_hz: 200.0,
            ..ImuSample::default()
        },
        10_020_000_000,
    );
    sim.inject_scalar("lemnos.power", "bus_voltage", 12.42, 10_020_000_000);

    // Per-signal chainable .refresh() + checked reads + has_updated() deduplication:
    let pose = reef_pose.refresh().require().expect("fresh reef pose");
    assert!(reef_pose.has_updated());
    assert_eq!(reef_pose.sequence(), 1);
    assert!(reef_pose.is_fresh_within(Duration::from_millis(250)));

    // Second tick with no new sample -> has_updated() is false so we don't re-process duplicates:
    let _ = reef_pose.refresh();
    assert!(!reef_pose.has_updated());

    let cx = algae_x.refresh().require_f64().expect("fresh centroid_x");
    let bpose = barge_pose.refresh().require().expect("fresh barge pose");
    let yaw = imu_sig.refresh().require().expect("fresh imu").yaw_rad;
    let volts = bus_v.refresh().require().expect("fresh voltage");

    led.set(LedPattern::Solid(Color::GREEN)).expect("led set");

    println!(
        "Rust quickstart OK: reef=({:.2},{:.2}) barge=({:.2},{:.2}) algae_x={:.1} age={:.4}s yaw={:.2}rad bus={:.2}V",
        pose.pose.x(),
        pose.pose.y(),
        bpose.pose.x(),
        bpose.pose.y(),
        cx,
        algae_x.age_seconds(),
        yaw,
        volts,
    );
}
