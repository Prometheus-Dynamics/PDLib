// C++20 smoke test verifying pdlib.hpp against real libpdlib.so:
// zero connect() ceremony, multiple pipelines, chainable .Refresh(),
// AgeSeconds()/HasUpdated()/Sequence(), and fail-loud *OrThrow() reads.

#include <pdlib/pdlib.hpp>

#include <cassert>
#include <cmath>
#include <iostream>

int main() {
    pdlib::sim::use_simulated();

    pdlib::Raze front{"raze-front"};
    auto reef = front.pipeline("reef-loc");
    pdlib::Pipeline algae{"172.31.209.217", "algae-detector"};
    pdlib::Imu imu{"systemcore"};
    pdlib::LedRing led{"esp32-p4"};
    pdlib::Sensor power{"lemnos.power"};

    auto reefPose = reef.Pose();
    auto algaeX = algae.Output("centroid_x");
    auto imuSig = imu.Sample();
    auto busV = power.Scalar("bus_voltage");

    // Fail-loud before any sample arrives
    bool threw_missing = false;
    try {
        (void)algaeX.Refresh().AsDoubleOrThrow();
    } catch (const pdlib::SignalException &ex) {
        threw_missing = (ex.Status() == pdlib::SignalStatus::NotAvailable);
    }
    assert(threw_missing);
    assert(!algaeX.IsPresent());

    // Inject samples
    pdlib::PoseEstimate inj{};
    inj.pose = pdlib::Pose3d{{4.5, 2.25, 0.0}, {1.0, 0.0, 0.0, 0.0}};
    inj.timestamp_ns = 2'000'000'000ULL;
    inj.tag_count = 3;
    inj.std_devs = {0.05, 0.06, 0.08, 0.01, 0.01, 0.02};
    pdlib::sim::inject_pose("raze-front", "reef-loc", inj);
    pdlib::sim::inject_port_json("172.31.209.217", "algae-detector", "centroid_x", "312.75", 2'000'000'000ULL);
    pdlib::sim::inject_port_json("172.31.209.217", "algae-detector", "label", "\"algae\"", 2'000'000'000ULL);

    pdlib::ImuSample imu_in{};
    imu_in.yaw_rad = 1.1;
    imu_in.rate_hz = 200.0;
    imu_in.timestamp_ns = 2'000'000'000ULL;
    pdlib::sim::inject_imu("systemcore", imu_in);
    pdlib::sim::inject_scalar("lemnos.power", "bus_voltage", 12.55, 2'000'000'000ULL);

    // Per-signal chainable .Refresh() + checked reads + HasUpdated()
    double cx = algaeX.Refresh().AsDoubleOrThrow();
    assert(std::abs(cx - 312.75) < 1e-9);
    assert(algaeX.HasUpdated());
    assert(algaeX.Sequence() == 1);
    assert(algaeX.IsFresh(0.25));
    assert(algaeX.AgeSeconds() < 1.0);

    // Second tick without new frame -> HasUpdated() becomes false
    assert(std::abs(algaeX.Refresh().AsDoubleOrThrow() - 312.75) < 1e-9);
    assert(!algaeX.HasUpdated());

    // Type mismatch fails loudly
    auto label = algae.Output("label");
    bool threw_type = false;
    try {
        (void)label.Refresh().AsDoubleOrThrow();
    } catch (const pdlib::SignalException &) {
        threw_type = true;
    }
    assert(threw_type);

    auto pose = reefPose.Refresh().GetOrThrow();
    assert(std::abs(pose.pose.x() - 4.5) < 1e-9);
    assert(pose.tag_count == 3);
    assert(pose.has_std_devs());
    assert(std::abs(pose.std_devs[0] - 0.05) < 1e-9);
    assert(std::abs(pose.std_devs[5] - 0.02) < 1e-9);

    PdTagDetection tag{};
    tag.id = 7;
    tag.has_pose = 1;
    tag.decision_margin = 82.5;
    tag.ambiguity = 0.03;
    tag.center = {642.0, 395.0};
    tag.camera_to_tag = {{1.80, -0.30, 0.25}, {1.0, 0.0, 0.0, 0.0}};
    tag.robot_to_tag = {{2.05, -0.30, 0.45}, {1.0, 0.0, 0.0, 0.0}};
    pdlib::sim::inject_tags("raze-front", "reef-loc", {tag}, 2'100'000'000ULL);
    auto tags = reef.april_tags();
    assert(tags.size() == 1 && tags[0].id == 7);
    assert(reef.has_tag(7) && front.has_tag(7));

    auto imu_out = imuSig.Refresh().GetOrThrow();
    assert(std::abs(imu_out.yaw_rad - 1.1) < 1e-9);

    double volts = busV.Refresh().GetOrThrow();
    assert(std::abs(volts - 12.55) < 1e-9);

    led.set_solid(0, 255, 128);
    led.play_animation("target", "interrupt", 80, 500);
    assert(led.animations_json().find("target") != std::string::npos);
    led.release();
    reef.trigger_json("trigger.mapping.reset", "true");

    // Live SimCamera bridge C++20 API
    pdlib::SimCamera sim_cam{"127.0.0.1:9210"};
    assert(sim_cam.is_connected());
    assert(sim_cam.wait_connected(50));
    sim_cam.set_robot_pose(4.25, 2.10, 0.0, 1.0, 0.0, 0.0, 0.0);
    sim_cam.set_camera_pose(0.25, 0.0, 0.55, 1.0, 0.0, 0.0, 0.0);
    sim_cam.set_sensor_config(1280, 800, 60.0, 75.0, "pinhole", 1500.0, 2.0, "frc2026_rebuilt");
    bool threw_missing_bundle = false;
    try {
        (void)pdlib::sim::locate_bundle("/nonexistent/pdlib-sim-bundle.simbundle");
    } catch (const std::runtime_error &) {
        threw_missing_bundle = true;
    }
    assert(threw_missing_bundle);

    std::cout << "C++20 smoke test OK (pose_x=" << pose.pose.x()
              << ", algae_x=" << cx
              << ", age_s=" << algaeX.AgeSeconds()
              << ", bus_v=" << volts << ")\n";
    return 0;
}
