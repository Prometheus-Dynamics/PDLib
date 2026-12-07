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
    assert reef_pose.has_updated()

    sample = imu_sig.refresh().require()
    assert math.isclose(sample.yaw_rad, 0.65, abs_tol=1e-6)

    volts = bus_v.refresh().require()
    assert math.isclose(volts, 12.51)

    led.set_solid(0, 255, 0)

    print(
        f"Python smoke test OK (pose_x={est.pose.x:.2f}, algae_x={cx:.2f}, "
        f"age={algae_x.age_seconds():.4f}s, yaw={sample.yaw_rad:.2f}rad, bus={volts:.2f}V)"
    )


if __name__ == "__main__":
    main()
