// C11 FFI boundary latency benchmark against release libpdlib.so.
#define _POSIX_C_SOURCE 200809L
#include <pdlib.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <time.h>

static uint64_t now_ns(void) {
    struct timespec ts;
    clock_gettime(CLOCK_MONOTONIC, &ts);
    return (uint64_t)ts.tv_sec * 1000000000ULL + (uint64_t)ts.tv_nsec;
}

int main(void) {
    if (pdlib_use_simulated() != PDLIB_OK) {
        fprintf(stderr, "pdlib_use_simulated failed\n");
        return 1;
    }

    PdPipeline *reef = pdlib_pipeline_new("raze-bench", "reef-loc");
    PdPipeline *algae = pdlib_pipeline_new("raze-bench", "algae-tracker");
    PdImu *imu = pdlib_imu_new("systemcore-bench");
    PdSensor *power = pdlib_sensor_new("lemnos.power-bench");

    PdPoseEstimate inj_pose;
    memset(&inj_pose, 0, sizeof(inj_pose));
    inj_pose.pose.translation.x = 4.25;
    inj_pose.pose.translation.y = 2.10;
    inj_pose.pose.rotation.w = 1.0;
    inj_pose.timestamp_ns = 9000000000ULL;
    inj_pose.tag_count = 4;
    pdlib_sim_inject_pose("raze-bench", "reef-loc", &inj_pose);

    PdTagDetection inj_tags[4];
    memset(inj_tags, 0, sizeof(inj_tags));
    for (int i = 0; i < 4; ++i) {
        inj_tags[i].id = 7 + i;
        inj_tags[i].has_pose = 1;
        inj_tags[i].camera_to_tag.rotation.w = 1.0;
        inj_tags[i].robot_to_tag.rotation.w = 1.0;
    }
    pdlib_sim_inject_tags("raze-bench", "reef-loc", inj_tags, 4, 9000000000ULL);
    pdlib_sim_inject_port_json("raze-bench", "algae-tracker", "algae_x", "312.5", 9000000000ULL);

    PdImuSample inj_imu;
    memset(&inj_imu, 0, sizeof(inj_imu));
    inj_imu.orientation.w = 1.0;
    inj_imu.yaw_rad = 0.785;
    inj_imu.rate_hz = 200.0;
    inj_imu.timestamp_ns = 9000000000ULL;
    pdlib_sim_inject_imu("systemcore-bench", &inj_imu);
    pdlib_sim_inject_scalar("lemnos.power-bench", "bus_voltage", 12.48, 9000000000ULL);

    const int WARMUP = 2000;
    const int ITERS = 200000;
    volatile double sink = 0.0;

    printf("\n=== C11 FFI Microbenchmarks (libpdlib.so) ===\n");

    PdPoseEstimate pose_out;
    for (int i = 0; i < WARMUP; ++i) pdlib_pipeline_pose(reef, &pose_out);
    uint64_t t0 = now_ns();
    for (int i = 0; i < ITERS; ++i) {
        pdlib_pipeline_pose(reef, &pose_out);
        sink += pose_out.pose.translation.x;
    }
    printf("c_pipeline_pose                  %9.1f ns/op\n", (double)(now_ns() - t0) / ITERS);

    PdTagDetection tags_out[8];
    size_t tags_len = 0;
    uint64_t tags_ts = 0;
    int32_t tags_st = 0;
    for (int i = 0; i < WARMUP; ++i) pdlib_pipeline_tags(reef, tags_out, 8, &tags_len, &tags_ts, &tags_st);
    t0 = now_ns();
    for (int i = 0; i < ITERS; ++i) {
        pdlib_pipeline_tags(reef, tags_out, 8, &tags_len, &tags_ts, &tags_st);
        sink += (double)tags_len;
    }
    printf("c_pipeline_tags_4                %9.1f ns/op\n", (double)(now_ns() - t0) / ITERS);

    PdPortMeta meta;
    for (int i = 0; i < WARMUP; ++i) pdlib_pipeline_output(algae, "algae_x", &meta, NULL, 0, NULL);
    t0 = now_ns();
    for (int i = 0; i < ITERS; ++i) {
        pdlib_pipeline_output(algae, "algae_x", &meta, NULL, 0, NULL);
        sink += meta.float_val;
    }
    printf("c_pipeline_output_meta           %9.1f ns/op\n", (double)(now_ns() - t0) / ITERS);

    PdImuSample imu_out;
    for (int i = 0; i < WARMUP; ++i) pdlib_imu_sample(imu, &imu_out);
    t0 = now_ns();
    for (int i = 0; i < ITERS; ++i) {
        pdlib_imu_sample(imu, &imu_out);
        sink += imu_out.yaw_rad;
    }
    printf("c_imu_sample                     %9.1f ns/op\n", (double)(now_ns() - t0) / ITERS);

    PdScalarSample sc_out;
    for (int i = 0; i < WARMUP; ++i) pdlib_sensor_scalar(power, "bus_voltage", &sc_out);
    t0 = now_ns();
    for (int i = 0; i < ITERS; ++i) {
        pdlib_sensor_scalar(power, "bus_voltage", &sc_out);
        sink += sc_out.value;
    }
    printf("c_sensor_scalar                  %9.1f ns/op\n", (double)(now_ns() - t0) / ITERS);

    (void)sink;
    pdlib_sensor_free(power);
    pdlib_imu_free(imu);
    pdlib_pipeline_free(algae);
    pdlib_pipeline_free(reef);
    return 0;
}
