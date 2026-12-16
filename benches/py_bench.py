#!/usr/bin/env python3
"""Python ctypes hot-path latency benchmark against release libpdlib.so."""

import time
import pdlib


def bench(name: str, warmup: int, iters: int, fn) -> None:
    for _ in range(warmup):
        fn()
    t0 = time.perf_counter_ns()
    for _ in range(iters):
        fn()
    dt = time.perf_counter_ns() - t0
    print(f"{name:<32} {dt / iters:9.1f} ns/op")


def main() -> None:
    pdlib.use_simulated()
    pdlib.sim_inject_pose(
        "raze-py-bench",
        "reef-loc",
        pdlib.Pose3d(x=4.25, y=2.10, z=0.0, qw=1.0),
        timestamp_ns=9_000_000_000,
        tag_count=4,
    )
    pdlib.sim_inject_port("raze-py-bench", "algae-tracker", "algae_x", 312.5, 9_000_000_000)
    pdlib.sim_inject_imu("systemcore-py-bench", yaw_rad=0.785, rate_hz=200.0, timestamp_ns=9_000_000_000)
    pdlib.sim_inject_scalar("lemnos.power-py-bench", "bus_voltage", 12.48, 9_000_000_000)

    reef = pdlib.Pipeline("raze-py-bench", "reef-loc")
    algae = pdlib.Pipeline("raze-py-bench", "algae-tracker")
    imu = pdlib.Imu("systemcore-py-bench")
    power = pdlib.Sensor("lemnos.power-py-bench")

    pose_sig = reef.pose()
    port_sig = algae.output("algae_x")
    imu_sig = imu.sample()
    sc_sig = power.scalar("bus_voltage")

    print("\n=== Python ctypes Microbenchmarks (libpdlib.so) ===")
    bench("py_pose_refresh", 1000, 50_000, lambda: pose_sig.refresh().get())
    bench("py_port_f64_refresh", 1000, 50_000, lambda: port_sig.refresh().as_float())
    bench("py_imu_refresh", 1000, 50_000, lambda: imu_sig.refresh().get())
    bench("py_scalar_refresh", 1000, 50_000, lambda: sc_sig.refresh().get())


if __name__ == "__main__":
    main()
