// C++20 wrapper hot-path latency benchmark against release libpdlib.so.
#include <pdlib/pdlib.hpp>
#include <chrono>
#include <cstdio>

int main() {
    pdlib::sim::use_simulated();

    pdlib::Pipeline reef("raze-cpp-bench", "reef-loc");
    pdlib::Pipeline algae("raze-cpp-bench", "algae-tracker");
    pdlib::Imu imu("systemcore-cpp-bench");
    pdlib::Sensor power("lemnos.power-cpp-bench");

    pdlib::PoseEstimate pe{};
    pe.pose.translation = {4.25, 2.10, 0.0};
    pe.pose.rotation = {1.0, 0.0, 0.0, 0.0};
    pe.timestamp_ns = 9000000000ULL;
    pe.tag_count = 4;
    pdlib::sim::inject_pose("raze-cpp-bench", "reef-loc", pe);
    pdlib::sim::inject_port_json("raze-cpp-bench", "algae-tracker", "algae_x", "312.5", 9000000000ULL);

    pdlib::ImuSample is{};
    is.orientation = {1.0, 0.0, 0.0, 0.0};
    is.yaw_rad = 0.785;
    is.rate_hz = 200.0;
    is.timestamp_ns = 9000000000ULL;
    pdlib::sim::inject_imu("systemcore-cpp-bench", is);
    pdlib::sim::inject_scalar("lemnos.power-cpp-bench", "bus_voltage", 12.48, 9000000000ULL);

    auto pose_sig = reef.Pose();
    auto port_sig = algae.Output("algae_x");
    auto imu_sig = imu.Sample();
    auto sc_sig = power.Scalar("bus_voltage");

    constexpr int WARMUP = 2000;
    constexpr int ITERS = 100000;
    volatile double sink = 0.0;

    std::printf("\n=== C++20 Wrapper Microbenchmarks (libpdlib.so) ===\n");

    auto run = [&](const char *name, auto &&fn) {
        for (int i = 0; i < WARMUP; ++i) fn();
        auto t0 = std::chrono::steady_clock::now();
        for (int i = 0; i < ITERS; ++i) fn();
        auto dt = std::chrono::duration_cast<std::chrono::nanoseconds>(
            std::chrono::steady_clock::now() - t0
        ).count();
        std::printf("%-32s %9.1f ns/op\n", name, static_cast<double>(dt) / ITERS);
    };

    run("cpp_pose_refresh", [&] { sink += pose_sig.Refresh().Get().pose.x(); });
    run("cpp_port_f64_refresh", [&] { sink += port_sig.Refresh().AsDouble(0.0); });
    run("cpp_imu_refresh", [&] { sink += imu_sig.Refresh().Get().yaw_rad; });
    run("cpp_scalar_refresh", [&] { sink += sc_sig.Refresh().Get(); });

    (void)sink;
    return 0;
}
