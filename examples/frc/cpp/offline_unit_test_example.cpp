// Standalone runnable C++20 offline simulation test demonstrating tag detections,
// localization pose estimates, custom Daedalus ports, IMU, and Lemnos telemetry.

#include <pdlib/pdlib.hpp>

#include <cassert>
#include <cmath>
#include <iostream>

int main() {
    pdlib::sim::use_simulated();

    pdlib::Raze front{"raze-front"};
    auto tag_pipe = front.pipeline("apriltag-live");
    pdlib::Pipeline ml_pipe{"raze-front", "gamepiece-ml"};
    pdlib::Imu imu{"systemcore"};
    pdlib::Sensor power{"lemnos.power"};

    constexpr uint64_t ts_ns = 5'000'000'000ULL;

    PdTagDetection tag{};
    tag.id = 4;
    tag.has_pose = 1;
    tag.decision_margin = 92.0;
    tag.ambiguity = 0.02;
    tag.center = {612.0, 388.0};
    tag.camera_to_tag = {{2.20, 0.35, 0.40}, {1.0, 0.0, 0.0, 0.0}};
    tag.robot_to_tag = {{2.45, 0.35, 0.65}, {1.0, 0.0, 0.0, 0.0}};
    pdlib::sim::inject_tags("raze-front", "apriltag-live", {tag}, ts_ns);

    pdlib::PoseEstimate est_in{};
    est_in.pose = pdlib::Pose3d{{3.15, 5.40, 0.0}, {std::cos(0.09), 0.0, 0.0, std::sin(0.09)}};
    est_in.timestamp_ns = ts_ns;
    est_in.tag_count = 2;
    est_in.avg_tag_dist_m = 2.1;
    est_in.ambiguity = 0.03;
    pdlib::sim::inject_pose("raze-front", "apriltag-live", est_in);

    pdlib::sim::inject_port_json("raze-front", "gamepiece-ml", "detected", "true", ts_ns);
    pdlib::sim::inject_port_json("raze-front", "gamepiece-ml", "bearing_rad", "-0.12", ts_ns);

    pdlib::ImuSample imu_in{};
    imu_in.yaw_rad = 0.18;
    imu_in.rate_hz = 200.0;
    imu_in.timestamp_ns = ts_ns;
    pdlib::sim::inject_imu("systemcore", imu_in);
    pdlib::sim::inject_scalar("lemnos.power", "bus_voltage", 12.6, ts_ns);

    auto tags = tag_pipe.april_tags();
    assert(tags.size() == 1 && tags[0].id == 4);
    assert(tag_pipe.has_tag(4) && front.has_tag(4));

    auto pose_sig = tag_pipe.Pose();
    assert(pose_sig.Refresh().HasUpdated() && pose_sig.IsFresh(0.25));
    const auto pose = pose_sig.GetOrThrow();
    assert(std::abs(pose.pose.x() - 3.15) < 1e-9 && pose.tag_count == 2);

    auto det_sig = ml_pipe.Output("detected");
    auto bear_sig = ml_pipe.Output("bearing_rad");
    assert(det_sig.Refresh().AsBoolOrThrow());
    assert(std::abs(bear_sig.Refresh().AsDoubleOrThrow() + 0.12) < 1e-9);

    auto imu_sig = imu.Sample();
    auto bus_sig = power.Scalar("bus_voltage");
    assert(std::abs(imu_sig.Refresh().GetOrThrow().yaw_rad - 0.18) < 1e-9);
    assert(std::abs(bus_sig.Refresh().GetOrThrow() - 12.6) < 1e-9);

    std::cout << "offline_unit_test_example OK (tag=" << tags[0].id
              << ", pose=(" << pose.pose.x() << ", " << pose.pose.y() << "))\n";
    return 0;
}
