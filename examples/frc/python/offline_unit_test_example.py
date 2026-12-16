#!/usr/bin/env python3
"""Standalone runnable Python offline simulation test covering AprilTags, localization pose,
custom Daedalus output ports, IMU, and Lemnos telemetry."""

from __future__ import annotations

import math

import pdlib


def main() -> None:
    pdlib.use_simulated()

    front = pdlib.Raze("raze-front")
    tag_pipe = front.pipeline("apriltag-live")
    ml_pipe = front.pipeline("gamepiece-ml")
    imu = pdlib.Imu("systemcore")
    power = pdlib.Sensor("lemnos.power")

    ts_ns = 5_000_000_000

    pdlib.sim_inject_tags(
        "raze-front",
        "apriltag-live",
        [
            pdlib.TagDetection(
                id=4,
                hamming=0,
                has_pose=True,
                decision_margin=92.0,
                ambiguity=0.02,
                center=(612.0, 388.0),
                corners=((580.0, 356.0), (644.0, 356.0), (644.0, 420.0), (580.0, 420.0)),
                camera_to_tag=pdlib.Pose3d(x=2.20, y=0.35, z=0.40),
                robot_to_tag=pdlib.Pose3d(x=2.45, y=0.35, z=0.65),
            )
        ],
        timestamp_ns=ts_ns,
    )
    pdlib.sim_inject_pose(
        "raze-front",
        "apriltag-live",
        pdlib.Pose3d(x=3.15, y=5.40, z=0.0, qw=math.cos(0.09), qz=math.sin(0.09)),
        timestamp_ns=ts_ns,
        tag_count=2,
        avg_dist_m=2.1,
        ambiguity=0.03,
    )
    pdlib.sim_inject_port("raze-front", "gamepiece-ml", "detected", True, ts_ns)
    pdlib.sim_inject_port("raze-front", "gamepiece-ml", "bearing_rad", -0.12, ts_ns)
    pdlib.sim_inject_imu("systemcore", yaw_rad=0.18, rate_hz=200.0, timestamp_ns=ts_ns)
    pdlib.sim_inject_scalar("lemnos.power", "bus_voltage", 12.6, ts_ns)

    tags = tag_pipe.april_tags()
    assert len(tags) == 1 and tags[0].id == 4
    assert tag_pipe.has_tag(4) and front.has_tag(4)

    pose_sig = tag_pipe.pose()
    assert pose_sig.refresh().has_updated() and pose_sig.is_fresh(0.25)
    est = pose_sig.require()
    assert math.isclose(est.pose.x, 3.15) and est.tag_count == 2

    det = ml_pipe.output("detected").refresh().as_bool(strict=True)
    bearing = ml_pipe.output("bearing_rad").refresh().as_float(strict=True)
    assert det is True and bearing is not None and math.isclose(bearing, -0.12)

    assert math.isclose(imu.sample().refresh().require().yaw_rad, 0.18, abs_tol=1e-6)
    assert math.isclose(power.scalar("bus_voltage").refresh().require(), 12.6)

    print(
        f"offline_unit_test_example.py OK (tag={tags[0].id} dist={tags[0].distance_m:.2f}m "
        f"pose=({est.pose.x:.2f}, {est.pose.y:.2f}))"
    )


if __name__ == "__main__":
    main()
