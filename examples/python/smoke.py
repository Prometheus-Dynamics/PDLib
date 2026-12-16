#!/usr/bin/env python3
"""Python smoke test verifying pdlib ctypes bindings against real libpdlib.so:
zero connect() ceremony, multiple pipelines, chainable .refresh(),
age_seconds()/has_updated()/sequence(), and fail-loud strict/require reads."""

import math
import pdlib


def main() -> None:
    pdlib.use_simulated()

    front = pdlib.Raze("raze-front")
    reef = front.pipeline("reef-loc")
    algae = pdlib.Pipeline("172.31.209.217", "algae-detector")
    imu = pdlib.Imu("systemcore")
    led = pdlib.LedRing("esp32-p4")
    power = pdlib.Sensor("lemnos.power")

    reef_pose = reef.pose()
    algae_x = algae.output("centroid_x")
    imu_sig = imu.sample()
    bus_v = power.scalar("bus_voltage")

    # Checked fail-loud read before any sample arrives
    try:
        algae_x.refresh().as_float(strict=True)
        raise AssertionError("expected SignalError on missing port")
    except pdlib.SignalError as exc:
        assert exc.kind == "missing", f"unexpected kind: {exc.kind}"
    assert not algae_x.is_present()

    # Inject simulated samples
    pdlib.sim_inject_pose(
        "raze-front",
        "reef-loc",
        pdlib.Pose3d(x=6.25, y=3.1, z=0.0, qw=1.0),
        timestamp_ns=4_000_000_000,
        tag_count=2,
        avg_dist_m=1.6,
        ambiguity=0.01,
        std_devs=(0.04, 0.05, 0.07, 0.01, 0.01, 0.02),
    )
    pdlib.sim_inject_port("172.31.209.217", "algae-detector", "centroid_x", 275.25, 4_000_000_000)
    pdlib.sim_inject_port("172.31.209.217", "algae-detector", "label", "algae", 4_000_000_000)
    pdlib.sim_inject_imu("systemcore", yaw_rad=0.65, rate_hz=200.0, timestamp_ns=4_000_000_000)
    pdlib.sim_inject_scalar("lemnos.power", "bus_voltage", 12.51, 4_000_000_000)

    # Per-signal chainable .refresh() + strict read + has_updated()
    cx = algae_x.refresh().as_float(strict=True)
    assert cx is not None and math.isclose(cx, 275.25)
    assert algae_x.has_updated()
    assert algae_x.sequence() == 1
    assert algae_x.is_fresh(0.25)
    assert algae_x.age_seconds() < 1.0

    # Second tick without new sample -> has_updated() flips to False
    assert math.isclose(algae_x.refresh().as_float(strict=True) or 0.0, 275.25)
    assert not algae_x.has_updated()

    # Type mismatch fails loudly
    label = algae.output("label")
    try:
        label.refresh().as_float(strict=True)
        raise AssertionError("expected SignalError on type mismatch")
    except pdlib.SignalError as exc:
        assert exc.kind == "type_mismatch", f"unexpected kind: {exc.kind}"

    est = reef_pose.refresh().require()
    assert math.isclose(est.pose.x, 6.25)
    assert est.tag_count == 2
    assert est.has_std_devs
    assert math.isclose(est.std_devs[0], 0.04)
    assert math.isclose(est.std_devs[5], 0.02)
    assert reef_pose.has_updated()

    pdlib.sim_inject_tags(
        "raze-front",
        "reef-loc",
        [
            pdlib.TagDetection(
                id=7,
                hamming=0,
                has_pose=True,
                decision_margin=82.5,
                ambiguity=0.03,
                center=(642.0, 395.0),
                corners=((610.0, 360.0), (674.0, 360.0), (674.0, 430.0), (610.0, 430.0)),
                camera_to_tag=pdlib.Pose3d(x=1.80, y=-0.30, z=0.25),
                robot_to_tag=pdlib.Pose3d(x=2.05, y=-0.30, z=0.45),
            )
        ],
        timestamp_ns=4_100_000_000,
    )
    tags = reef.april_tags()
    assert len(tags) == 1 and tags[0].id == 7
    assert reef.has_tag(7) and front.has_tag(7)
    assert math.isclose(tags[0].distance_m, math.hypot(1.80, -0.30, 0.25))

    sample = imu_sig.refresh().require()
    assert math.isclose(sample.yaw_rad, 0.65, abs_tol=1e-6)

    volts = bus_v.refresh().require()
    assert math.isclose(volts, 12.51)

    led.set_solid(0, 255, 0)
    led.play_animation("target", mode="interrupt", priority=80, duration_ms=500)
    assert "target" in led.animations()
    led.release()
    reef.trigger("trigger.mapping.reset", True)

    with pdlib.SimCamera("127.0.0.1:9210") as sim_cam:
        assert sim_cam.is_connected()
        assert sim_cam.wait_connected(50)
        sim_cam.set_robot_pose(pdlib.Pose3d(x=4.25, y=2.10, z=0.0, qw=1.0))
        sim_cam.set_camera_pose(0.25, 0.0, 0.55, 1.0, 0.0, 0.0, 0.0)
        sim_cam.set_sensor_config(
            width=1280,
            height=800,
            fps=60.0,
            hfov_deg=75.0,
            lens_model="pinhole",
            exposure_us=1500.0,
            gain_db=2.0,
            scene="frc2026_rebuilt",
        )
    try:
        pdlib.locate_sim_bundle("/nonexistent/pdlib-sim-bundle.simbundle")
        raise AssertionError("expected RuntimeError for missing explicit sim bundle")
    except RuntimeError:
        pass

    print(
        f"Python smoke test OK (pose_x={est.pose.x:.2f}, algae_x={cx:.2f}, "
        f"age={algae_x.age_seconds():.4f}s, yaw={sample.yaw_rad:.2f}rad, bus={volts:.2f}V)"
    )


if __name__ == "__main__":
    main()
