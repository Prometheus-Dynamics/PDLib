//! PDLib — pure Rust client library for Prometheus Dynamics hardware over Orion.
//!
//! Zero required `connect()` ceremony, zero FRC/WPILib dependencies, pure SI + FLU units.
//! Construct any device or pipeline directly and read Phoenix 6-style timestamped [`Signal`]s:
//!
//! ```no_run
//! use pdlib::{Imu, Pipeline, Raze, Signal};
//!
//! let front = Raze::new("raze-front");
//! let reef = front.pipeline("reef-loc");
//! let algae = Pipeline::new("172.31.209.217", "algae-detector");
//! let imu = Imu::new("systemcore");
//!
//! // Per-signal chainable .refresh() + fail-loud checked reads:
//! let pose_sig = reef.pose();
//! let cx_sig = algae.output("centroid_x");
//! let yaw_sig = imu.orientation();
//! if let Ok(x) = cx_sig.refresh().require_f64() {
//!     println!("algae centroid_x = {x} (updated={})", cx_sig.has_updated());
//! }
//! // Optional batched refresh:
//! Signal::refresh_all(&[&pose_sig, &cx_sig, &yaw_sig]);
//! ```

pub mod decode;
pub mod devices;
pub mod error;
mod fast_decode;
mod orion_worker;
pub mod runtime;
pub mod signal;
pub mod sim;
pub mod target;
pub mod types;
pub mod value;

pub use devices::{Imu, LedRing, Pipeline, Raze, Sensor, VisionCamera};
pub use error::{Error, Result};
pub use runtime::{Config, configure, discovered_devices as devices, is_simulated, use_live};
pub use signal::{Refreshable, Sample, Signal, SignalError, SignalStatus};
pub use sim::{SimWorld, use_simulated};
pub use target::TargetSpec;
pub use types::{
    Color, DeviceInfo, ImuSample, LedPattern, Point2d, PortInfo, Pose2d, Pose3d, PoseEstimate,
    Quaternion, TagDetection, Transform3d, ValueType, Vec3,
};
pub use value::Value;

/// Refresh a batch of signals in one call (alias for [`Signal::refresh_all`]).
pub fn refresh_all(signals: &[&dyn Refreshable]) -> Vec<SignalStatus> {
    Signal::<()>::refresh_all(signals)
}

#[cfg(test)]
mod tests {
    use super::*;
    use std::assert_matches;
    use std::sync::Mutex;

    // Serialize tests that touch the process-global simulated runtime.
    static TEST_LOCK: Mutex<()> = Mutex::new(());

    #[test]
    fn multiple_pipelines_and_custom_ports_do_not_collide() {
        let _guard = TEST_LOCK.lock().unwrap();
        let sim = use_simulated();

        let front = Raze::new("raze-front");
        let reef = front.pipeline("reef-loc");
        let barge = front.pipeline("barge-loc");
        let algae = Pipeline::new("raze-front", "algae-detector");

        sim.inject_pose(
            "raze-front",
            "reef-loc",
            PoseEstimate {
                pose: Pose3d::from_xyz_rpy(1.5, 2.5, 0.0, 0.0, 0.0, 0.4),
                timestamp_ns: 1_000_000_000,
                tag_count: 2,
                avg_tag_dist_m: 1.8,
                ambiguity: 0.02,
                tag_ids: vec![7, 8],
                ..PoseEstimate::default()
            },
        );
        sim.inject_pose(
            "raze-front",
            "barge-loc",
            PoseEstimate {
                pose: Pose3d::from_xyz_rpy(8.2, 4.1, 0.0, 0.0, 0.0, -0.5),
                timestamp_ns: 1_050_000_000,
                tag_count: 1,
                avg_tag_dist_m: 3.2,
                ambiguity: 0.05,
                tag_ids: vec![14],
                ..PoseEstimate::default()
            },
        );
        sim.inject_port(
            "raze-front",
            "algae-detector",
            "centroid_x",
            320.5_f64,
            1_100_000_000,
        );
        sim.inject_port(
            "raze-front",
            "algae-detector",
            "detected",
            true,
            1_100_000_000,
        );
        sim.inject_port(
            "raze-front",
            "algae-detector",
            "bbox",
            vec![100.0, 120.0, 80.0, 75.0],
            1_100_000_000,
        );

        let reef_pose = reef.pose();
        let barge_pose = barge.pose();
        let algae_x = algae.output("centroid_x");
        let algae_det = algae.output("detected");
        let algae_bbox = algae.output("bbox");

        let statuses = refresh_all(&[&reef_pose, &barge_pose, &algae_x, &algae_det, &algae_bbox]);
        assert!(statuses.iter().all(|&s| s == SignalStatus::Ok));

        assert!((reef_pose.get().pose.x() - 1.5).abs() < 1e-9);
        assert_eq!(reef_pose.get().tag_ids, vec![7, 8]);
        assert!((barge_pose.get().pose.x() - 8.2).abs() < 1e-9);
        assert_eq!(barge_pose.get().tag_ids, vec![14]);

        assert_eq!(algae_x.as_f64(), Some(320.5));
        assert_eq!(algae_det.as_bool(), Some(true));
        assert_eq!(
            algae_bbox.as_f64_vec(),
            Some(vec![100.0, 120.0, 80.0, 75.0])
        );

        let ports = algae.ports();
        assert_eq!(ports.len(), 3);
        assert!(
            ports
                .iter()
                .any(|p| p.name == "centroid_x" && p.value_type == ValueType::Float)
        );
        assert!(
            ports
                .iter()
                .any(|p| p.name == "detected" && p.value_type == ValueType::Bool)
        );

        algae.set_param("min_area", 250_i64).unwrap();
        assert_eq!(
            sim.last_param("raze-front", "algae-detector", "min_area"),
            Some(Value::Int(250))
        );
        algae.activate().unwrap();
        assert_eq!(
            sim.active_pipeline("raze-front").as_deref(),
            Some("algae-detector")
        );
    }

    #[test]
    fn custom_pose_on_and_april_tags_on_ports_work() {
        let _guard = TEST_LOCK.lock().unwrap();
        let sim = use_simulated();

        let p = Pipeline::new("172.31.209.217", "custom-graph");
        let custom_pose = p.pose_on("fused_pose");
        let custom_tags = p.april_tags_on("filtered_tags");

        sim.inject_port(
            "172.31.209.217",
            "custom-graph",
            "fused_pose",
            serde_json::json!({
                "valid": true,
                "translation": [3.0, 1.2, 0.0],
                "quat": [1.0, 0.0, 0.0, 0.0],
                "inlier_tags": 3,
                "inlier_ids": [1, 2, 3]
            }),
            2_000_000_000,
        );
        sim.inject_port(
            "172.31.209.217",
            "custom-graph",
            "filtered_tags",
            serde_json::json!([
                {
                    "id": 42,
                    "decision_margin": 60.0,
                    "hamming": 0,
                    "translation": [1.0, 0.0, 0.2],
                    "quat": [1.0, 0.0, 0.0, 0.0]
                }
            ]),
            2_000_000_000,
        );

        assert!(custom_pose.is_fresh());
        assert!((custom_pose.get().pose.x() - 3.0).abs() < 1e-9);
        assert_eq!(custom_pose.get().tag_count, 3);

        let tags = custom_tags.get();
        assert_eq!(tags.len(), 1);
        assert_eq!(tags[0].id, 42);
        assert!(tags[0].has_pose);
    }

    #[test]
    fn imu_led_and_dynamic_lemnos_sensor_work_in_sim() {
        let _guard = TEST_LOCK.lock().unwrap();
        let sim = use_simulated();

        let imu = Imu::new("systemcore");
        let led = LedRing::new("esp32-p4");
        let power = Sensor::new("lemnos.power");

        sim.inject_imu(
            "systemcore",
            ImuSample {
                orientation: Quaternion::from_rpy(0.0, 0.0, 0.5),
                roll_rad: 0.0,
                pitch_rad: 0.0,
                yaw_rad: 0.5,
                accel_mps2: Vec3::new(0.0, 0.0, 9.81),
                gyro_radps: Vec3::new(0.0, 0.0, 0.1),
                mag_ut: Vec3::new(25.0, 0.0, -40.0),
                temperature_c: 32.5,
                rate_hz: 200.0,
            },
            3_000_000_000,
        );
        assert!((imu.sample().get().yaw_rad - 0.5).abs() < 1e-9);
        assert!((imu.rate_hz() - 200.0).abs() < 1e-9);

        imu.zero_yaw().unwrap();
        sim.inject_imu(
            "systemcore",
            ImuSample {
                orientation: Quaternion::from_rpy(0.0, 0.0, 0.75),
                yaw_rad: 0.75,
                ..ImuSample::default()
            },
            3_010_000_000,
        );
        assert!((imu.sample().get().yaw_rad - 0.25).abs() < 1e-9);

        led.set(LedPattern::Solid(Color::GREEN)).unwrap();
        assert_eq!(
            sim.last_led_pattern("esp32-p4"),
            Some(LedPattern::Solid(Color::GREEN))
        );
        led.set_brightness(0.5).unwrap();
        assert!((led.brightness() - 0.5).abs() < 1e-9);

        sim.inject_scalar("lemnos.power", "bus_voltage", 12.35, 4_000_000_000);
        assert!((power.scalar("bus_voltage").get() - 12.35).abs() < 1e-9);
        assert_eq!(power.fields(), vec!["bus_voltage".to_owned()]);

        sim.set_connected("lemnos.power", false);
        assert_eq!(
            power.scalar("bus_voltage").status(),
            SignalStatus::Disconnected
        );
    }

    #[test]
    fn per_signal_chainable_refresh_updated_tracking_and_fail_loud_errors() {
        let _guard = TEST_LOCK.lock().unwrap();
        let sim = use_simulated();

        let algae = Pipeline::new("raze-front", "algae-detector");
        let cx = algae.output("centroid_x");
        let label = algae.output("label");

        // Before any sample arrives: Missing error, not present, infinite age.
        assert!(!cx.is_present());
        assert!(cx.age_seconds().is_infinite());
        assert_matches!(cx.refresh().require_f64(), Err(SignalError::Missing { .. }));
        assert!(!cx.has_updated());
        assert_eq!(cx.sequence(), 0);

        // First sample arrives -> refresh() returns &Self, has_updated() is true, sequence == 1.
        sim.inject_port(
            "raze-front",
            "algae-detector",
            "centroid_x",
            123.5_f64,
            5_000_000_000,
        );
        assert_eq!(cx.refresh().require_f64().unwrap(), 123.5);
        assert!(cx.has_updated());
        assert_eq!(cx.sequence(), 1);
        assert!(cx.is_present());
        assert!(cx.age_seconds() < 1.0);
        assert!(cx.is_fresh_within(std::time::Duration::from_secs(1)));
        assert!(!cx.is_stale(std::time::Duration::from_secs(1)));

        // Second tick with NO new sample -> has_updated() flips to false, sequence stays 1.
        assert_eq!(cx.refresh().require_f64().unwrap(), 123.5);
        assert!(!cx.has_updated());
        assert_eq!(cx.sequence(), 1);

        // Next sample arrives -> has_updated() is true again, sequence == 2.
        sim.inject_port(
            "raze-front",
            "algae-detector",
            "centroid_x",
            200.0_f64,
            5_020_000_000,
        );
        assert_eq!(cx.refresh().require_f64().unwrap(), 200.0);
        assert!(cx.has_updated());
        assert_eq!(cx.sequence(), 2);

        // Type mismatch fails loudly.
        sim.inject_port(
            "raze-front",
            "algae-detector",
            "label",
            "algae",
            5_020_000_000,
        );
        assert_matches!(
            label.refresh().require_f64(),
            Err(SignalError::TypeMismatch {
                expected: "f64",
                ..
            })
        );
        assert_eq!(label.require_string().unwrap(), "algae");

        // Stale window check fails loudly with Stale.
        assert_matches!(
            cx.require_within(std::time::Duration::ZERO),
            Err(SignalError::Stale { .. })
        );

        // Disconnected fails loudly with Disconnected.
        sim.set_connected("raze-front", false);
        assert_matches!(
            cx.refresh().require_f64(),
            Err(SignalError::Disconnected { .. })
        );
    }

    #[test]
    fn helios_outputs_topic_multi_port_per_port_independence_and_discovery() {
        let _guard = TEST_LOCK.lock().unwrap();
        let _sim = use_simulated();

        let ep = "orion+tcp://172.31.209.217:9200";
        let res = "helios-raze-a317bcbee5226d57";

        let algae = Pipeline::new(ep, "algae-tracker");
        let other = Pipeline::new(ep, "reef-loc");
        let algae_x = algae.output("algae_x");
        let algae_seen = algae.output("algae_seen");
        let other_x = other.output("algae_x");

        // Event 1: `algae_x` triggers at ts=123, `ports` summary also carries `algae_seen` at ts=120.
        let ev1 = serde_json::json!({
            "graph": "algae-tracker",
            "run_id": 7,
            "port": "algae_x",
            "type": "f64",
            "value": 0.42,
            "timestamp_ns": 123,
            "at_ms": 1765080000000_u64,
            "ports": {
                "algae_x": { "type": "f64", "value": 0.42, "timestamp_ns": 123, "at_ms": 1765080000000_u64 },
                "algae_seen": { "type": "bool", "value": true, "timestamp_ns": 120, "at_ms": 1765080000000_u64 }
            }
        });
        let f1 = decode::decode_outputs_json(&ev1, 123, Transform3d::identity());
        runtime::global().route_pipeline_frame(ep, res, &f1);

        // Both ports are immediately discovered via `ports()` and populated.
        let ports = algae.ports();
        assert_eq!(ports.len(), 2);
        assert!(
            ports
                .iter()
                .any(|p| p.name == "algae_x" && p.value_type == ValueType::Float)
        );
        assert!(
            ports
                .iter()
                .any(|p| p.name == "algae_seen" && p.value_type == ValueType::Bool)
        );

        assert_eq!(algae_x.refresh().require_f64().unwrap(), 0.42);
        assert!(algae_x.has_updated());
        assert_eq!(algae_x.sequence(), 1);
        assert_eq!(algae_x.timestamp_ns(), 123);

        assert!(algae_seen.refresh().require_bool().unwrap());
        assert!(algae_seen.has_updated());
        assert_eq!(algae_seen.sequence(), 1);
        assert_eq!(algae_seen.timestamp_ns(), 120);

        // Graph filtering: `reef-loc` MUST NOT receive `algae-tracker`'s ports.
        assert!(!other_x.is_present());

        // Event 2: ONLY `algae_x` updates at ts=150; `ports` still carries `algae_seen` at ts=120.
        let ev2 = serde_json::json!({
            "graph": "algae-tracker",
            "run_id": 7,
            "port": "algae_x",
            "type": "f64",
            "value": 0.68,
            "timestamp_ns": 150,
            "at_ms": 1765080000020_u64,
            "ports": {
                "algae_x": { "type": "f64", "value": 0.68, "timestamp_ns": 150, "at_ms": 1765080000020_u64 },
                "algae_seen": { "type": "bool", "value": true, "timestamp_ns": 120, "at_ms": 1765080000000_u64 }
            }
        });
        let f2 = decode::decode_outputs_json(&ev2, 150, Transform3d::identity());
        runtime::global().route_pipeline_frame(ep, res, &f2);

        // `algae_x` updated -> sequence 2, has_updated == true!
        assert_eq!(algae_x.refresh().require_f64().unwrap(), 0.68);
        assert!(algae_x.has_updated());
        assert_eq!(algae_x.sequence(), 2);
        assert_eq!(algae_x.timestamp_ns(), 150);

        // `algae_seen` did NOT change -> sequence stays 1, has_updated == false!
        assert!(algae_seen.refresh().require_bool().unwrap());
        assert!(!algae_seen.has_updated());
        assert_eq!(algae_seen.sequence(), 1);
        assert_eq!(algae_seen.timestamp_ns(), 120);
    }

    #[test]
    fn streaming_packet_ingestor_matches_all_topic_schemas() {
        let _guard = TEST_LOCK.lock().unwrap();
        let _sim = use_simulated();
        let rt = runtime::global();
        let ep = "orion+tcp://172.31.209.217:9200";
        let res = "helios-raze-streamtest";

        let reef = Pipeline::new(ep, "reef-loc");
        let algae = Pipeline::new(ep, "algae-tracker");
        let imu = Imu::new(ep);
        let power = Sensor::new(format!("{ep}/lemnos.power"));

        let mut ingestor = decode::PacketIngestor::new();

        // 1. Streaming detections + poses + robot_pose
        let det_json = br#"{
            "graph": "reef-loc",
            "timestamp_ns": 777000,
            "rate_hz": 120.0,
            "detections": [
                {"id": 7, "corners": [[10.0, 20.0], [30.0, 20.0], [30.0, 40.0], [10.0, 40.0]], "decision_margin": 48.2, "hamming": 0}
            ],
            "poses": [
                {"id": 7, "translation": [1.5, -0.2, 0.4], "quat": [1.0, 0.0, 0.0, 0.0], "ambiguity": 0.03}
            ],
            "robot_pose": {
                "valid": true,
                "translation": [2.25, 4.10, 0.0],
                "quat": [1.0, 0.0, 0.0, 0.0],
                "inlier_tags": 1,
                "inlier_ids": [7]
            }
        }"#;
        ingestor.ingest_detections(ep, res, det_json, 777000, rt);
        let est = reef.pose().refresh().require().unwrap();
        assert!((est.pose.x() - 2.25).abs() < 1e-9);
        assert_eq!(est.tag_ids, vec![7]);
        let tags = reef.april_tags().refresh().require().unwrap();
        assert_eq!(tags.len(), 1);
        assert_eq!(tags[0].id, 7);
        assert!(tags[0].has_pose);
        assert!((tags[0].center.x - 20.0).abs() < 1e-9);

        // 2. Streaming `.outputs` trigger + summary per-port independence
        let ax = algae.output("algae_x");
        let seen = algae.output("algae_seen");
        let out1 = br#"{"graph":"algae-tracker","port":"algae_x","type":"f64","value":0.42,"timestamp_ns":100,"ports":{"algae_x":{"type":"f64","value":0.42,"timestamp_ns":100},"algae_seen":{"type":"bool","value":true,"timestamp_ns":90}}}"#;
        ingestor.ingest_outputs(ep, res, out1, 100, rt);
        assert_eq!(ax.refresh().require_f64().unwrap(), 0.42);
        assert!(ax.has_updated());
        assert!(seen.refresh().require_bool().unwrap());
        assert!(seen.has_updated());

        let out2 = br#"{"graph":"algae-tracker","port":"algae_x","type":"f64","value":0.75,"timestamp_ns":200,"ports":{"algae_x":{"type":"f64","value":0.75,"timestamp_ns":200},"algae_seen":{"type":"bool","value":true,"timestamp_ns":90}}}"#;
        ingestor.ingest_outputs(ep, res, out2, 200, rt);
        assert_eq!(ax.refresh().require_f64().unwrap(), 0.75);
        assert!(ax.has_updated());
        assert!(seen.refresh().require_bool().unwrap());
        assert!(!seen.has_updated());

        // 3. Streaming `.board_fast` IMU + scalars
        let bf = br#"{"ts_ms":1234,"imu":{"euler":[0.0,0.0,90.0],"accel":[0.0,0.0,9.81],"rate_hz":200.0},"scalars":{"fps":119.5}}"#;
        ingestor.ingest_board_fast(ep, res, bf, 0, rt);
        let sample = imu.sample().refresh().require().unwrap();
        assert!((sample.yaw_rad - std::f64::consts::FRAC_PI_2).abs() < 1e-9);
        assert!((sample.rate_hz - 200.0).abs() < 1e-9);

        // 4. Binary Lemnos float field
        ingestor.ingest_lemnos_field(
            ep,
            "lemnos.power",
            "bus_voltage",
            decode::FieldType::Float,
            &12.48_f64.to_le_bytes(),
            999,
            rt,
        );
        assert!((power.scalar("bus_voltage").refresh().require().unwrap() - 12.48).abs() < 1e-9);
    }
}
