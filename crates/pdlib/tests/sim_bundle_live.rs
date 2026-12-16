//! Integration tests for managed `helios-sim` `.simbundle` discovery, Ed25519 verification,
//! extraction, live process launch, Orion control, and clean teardown.

use pdlib::{SimBundle, SimCamera, SimLaunchOptions, SimSensorConfig};
use std::path::Path;
use std::time::Duration;

const REAL_BENCH_BUNDLE: &str =
    "/mnt/nvme-wd/agy/target/helios/out-sim/helios-sim-2026.1.0-x86_64.simbundle";

#[test]
fn locate_finds_explicit_dir_with_helios_sim_binary() {
    let dir = std::env::temp_dir().join(format!("pdlib-sim-locate-test-{}", std::process::id()));
    let bin_dir = dir.join("bin");
    std::fs::create_dir_all(&bin_dir).unwrap();
    std::fs::write(bin_dir.join("helios-sim"), b"#!/bin/sh\n").unwrap();

    let found = SimBundle::locate(Some(&dir)).expect("should locate explicit extracted dir");
    assert_eq!(found, dir);

    let _ = std::fs::remove_dir_all(&dir);
}

#[test]
fn download_rejects_invalid_version() {
    assert!(SimBundle::download_release_bundle("", None).is_err());
    assert!(SimBundle::download_release_bundle("../evil", None).is_err());
}

#[test]
fn launches_real_signed_simbundle_drives_pose_and_cleans_up_on_drop() {
    let bundle = Path::new(REAL_BENCH_BUNDLE);
    if !bundle.is_file() {
        eprintln!(
            "SKIP live simbundle test: {} not present on this host",
            bundle.display()
        );
        return;
    }

    // 1. Verify signature, SHA256SUMS, and extract into cache.
    let extracted = SimBundle::verify_and_extract(bundle, None, &[], false)
        .expect("signed bench .simbundle must verify and extract cleanly");
    assert_eq!(extracted.manifest.format, "helios-sim");
    assert_eq!(extracted.manifest.name, "helios-sim");
    assert_eq!(extracted.manifest.version, "2026.1.0");
    assert!(extracted.binary_path.is_file());

    // 2. Launch managed `helios-sim` process on free localhost ports.
    let opts = SimLaunchOptions::new("pdlib-simbundle-it")
        .with_bundle_path(bundle)
        .with_scene("frc2026")
        .with_ready_timeout(Duration::from_secs(20));

    let pid = {
        let managed = SimCamera::launch(opts).expect("launch real helios-sim bundle");
        let pid = managed.pid().expect("running child pid");
        assert!(managed.is_connected(), "SimCamera should be connected");
        assert!(managed.orion_addr().starts_with("127.0.0.1:"));
        assert!(managed.http_url().starts_with("http://127.0.0.1:"));
        assert!(managed.sim_url().starts_with("http://127.0.0.1:"));

        // Drive robot pose, camera pose, and sensor config over live Orion topics.
        managed
            .set_robot_pose(4.25, 2.10, 0.0, 1.0, 0.0, 0.0, 0.0)
            .expect("set_robot_pose over Orion");
        managed
            .set_camera_pose(0.28, 0.0, 0.52, 1.0, 0.0, 0.0, 0.0)
            .expect("set_camera_pose over Orion");
        managed
            .set_sensor_config(&SimSensorConfig {
                width: 1280,
                height: 800,
                fps: 60.0,
                hfov_deg: 78.0,
                lens_model: "pinhole".to_owned(),
                exposure_us: 1500.0,
                gain_db: 1.5,
                scene: "frc2026".to_owned(),
            })
            .expect("set_sensor_config over Orion");

        // Verify a standard Raze handle connects seamlessly to the same live Orion node.
        let raze = managed.raze();
        assert!(
            raze.wait_connected(Duration::from_secs(5)),
            "Raze handle should connect to spawned helios-sim Orion node"
        );

        // Give Orion a moment to deliver the published pose topics, then drop `managed`.
        std::thread::sleep(Duration::from_millis(150));
        pid
    };

    // 3. Verify child `helios-sim` terminated cleanly on Drop.
    #[cfg(target_os = "linux")]
    {
        let proc_dir = format!("/proc/{pid}");
        assert!(
            !Path::new(&proc_dir).exists(),
            "helios-sim pid {pid} should be gone after ManagedSimCamera drop"
        );
    }
    let _ = pid;
}
