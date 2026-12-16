//! Rust example covering AprilTag detections (`april_tags`, `april_tags_on`, `has_tag`),
//! multi-camera pose fusion inputs, custom pipeline outputs + triggers, and IMU/LED feedback.

use pdlib::{
    Imu, LedRing, Pipeline, Point2d, Pose3d, PoseEstimate, Raze, TagDetection, use_simulated,
};
use std::time::Duration;

fn main() {
    let sim = use_simulated();

    let front = Raze::new("raze-front");
    let rear = Raze::new("raze-rear");
    let front_loc = front.pipeline("apriltag-loc");
    let rear_loc = rear.pipeline("apriltag-loc");
    let ml = Pipeline::new("raze-front", "gamepiece-ml");
    let imu = Imu::new("systemcore");
    let led = LedRing::new("raze-front");

    let ts_ns = 8_000_000_000_u64;
    sim.inject_tags(
        "raze-front",
        "apriltag-loc",
        vec![TagDetection {
            id: 7,
            decision_margin: 88.0,
            hamming: 0,
            ambiguity: 0.03,
            center: Point2d { x: 640.0, y: 390.0 },
            corners: [Point2d::default(); 4],
            camera_to_tag: Pose3d::from_xyz_rpy(1.85, -0.25, 0.30, 0.0, 0.0, 0.0),
            robot_to_tag: Pose3d::from_xyz_rpy(2.15, -0.25, 0.55, 0.0, 0.0, 0.0),
            has_pose: true,
        }],
        ts_ns,
    );
    sim.inject_pose(
        "raze-front",
        "apriltag-loc",
        PoseEstimate {
            pose: Pose3d::from_xyz_rpy(3.60, 2.50, 0.0, 0.0, 0.0, 0.12),
            timestamp_ns: ts_ns,
            tag_count: 2,
            avg_tag_dist_m: 1.9,
            ambiguity: 0.02,
            std_devs: [0.05, 0.05, 0.08, 0.01, 0.01, 0.03],
            tag_ids: vec![7, 8],
            ..PoseEstimate::default()
        },
    );
    sim.inject_port("raze-front", "gamepiece-ml", "detected", true, ts_ns);
    sim.inject_port(
        "raze-front",
        "gamepiece-ml",
        "bearing_rad",
        -0.08_f64,
        ts_ns,
    );

    let front_pose = front_loc.pose();
    let rear_pose = rear_loc.pose();
    let ml_detected = ml.output("detected");
    let ml_bearing = ml.output("bearing_rad");
    let imu_sig = imu.sample();

    // Optional single-call batched refresh across heterogeneous signals:
    pdlib::refresh_all(&[&front_pose, &rear_pose, &ml_detected, &ml_bearing, &imu_sig]);

    if let Some(best_tag) = front_loc
        .april_tags()
        .refresh()
        .get()
        .into_iter()
        .filter(|t| t.has_pose && t.ambiguity < 0.18 && t.decision_margin > 35.0)
        .min_by(|a, b| {
            let da = a.camera_to_tag.translation;
            let db = b.camera_to_tag.translation;
            (da.x * da.x + da.y * da.y + da.z * da.z)
                .total_cmp(&(db.x * db.x + db.y * db.y + db.z * db.z))
        })
    {
        let bearing = best_tag
            .camera_to_tag
            .translation
            .y
            .atan2(best_tag.camera_to_tag.translation.x);
        println!(
            "Rust example OK: tag={} dist_x={:.2}m yaw={:.3}rad has_tag={}",
            best_tag.id,
            best_tag.camera_to_tag.translation.x,
            bearing,
            front_loc.has_tag(best_tag.id)
        );
    }

    if front_pose.is_fresh_within(Duration::from_millis(200))
        && let Ok(est) = front_pose.require()
    {
        assert!(est.has_std_devs());
        let _ = led.play_animation("target", "interrupt", 80, 300);
    }
}
