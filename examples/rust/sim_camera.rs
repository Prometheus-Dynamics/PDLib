//! Live `helios-sim` simulation bridge example (runs offline by default, or against a real
//! `helios-sim` Orion node when `PDLIB_SIM_TARGET` is passed, e.g. `127.0.0.1:9210`).

use pdlib::{Pose3d, Quaternion, SimCamera, SimSensorConfig, Transform3d, Vec3};
use std::time::Duration;

fn main() -> pdlib::Result<()> {
    let live_target = std::env::var("PDLIB_SIM_TARGET").ok();
    let target = live_target.as_deref().unwrap_or("127.0.0.1:9210");
    let _offline_sim = live_target.is_none().then(pdlib::use_simulated);

    let sim_cam = SimCamera::new(target);
    let raze = sim_cam.raze();
    let apriltags = raze.pipeline("apriltag-live");
    let pose_sig = apriltags.pose();

    sim_cam.set_camera_mount(Transform3d::new(
        Vec3::new(0.28, 0.0, 0.52),
        Quaternion::from_rpy(0.0, -0.21, 0.0),
    ))?;
    sim_cam.set_sensor_config(&SimSensorConfig {
        width: 1280,
        height: 800,
        fps: 60.0,
        hfov_deg: 78.0,
        lens_model: "pinhole".to_owned(),
        exposure_us: 1500.0,
        gain_db: 2.0,
        scene: "frc2026_rebuilt".to_owned(),
    })?;

    for step in 0..5 {
        let x = 2.0 + f64::from(step) * 0.25;
        let robot = Pose3d::from_xyz_rpy(x, 4.0, 0.0, 0.0, 0.0, 0.1 * f64::from(step));
        sim_cam.set_robot_pose_3d(robot)?;
        if let Ok(est) = pose_sig
            .refresh()
            .require_within(Duration::from_millis(250))
        {
            println!(
                "step {step}: vision pose=({:.2}, {:.2}) tags={}",
                est.pose.x(),
                est.pose.y(),
                est.tag_count
            );
        }
    }

    println!(
        "SimCamera example OK (target={target}, connected={})",
        sim_cam.is_connected()
    );
    Ok(())
}
