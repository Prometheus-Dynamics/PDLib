/* C11 smoke test verifying libpdlib.so ABI, zero-ceremony handles,
 * multiple pipelines, custom ports, per-signal refresh + has_updated, and batched refresh_all. */
#include <assert.h>
#include <math.h>
#include <stdio.h>
#include <string.h>

#include <pdlib.h>

int main(void) {
    uint32_t major = 0, minor = 0;
    pdlib_abi_version(&major, &minor);
    assert(major == PDLIB_ABI_MAJOR && minor == PDLIB_ABI_MINOR);
    assert(pdlib_check_version(PDLIB_ABI_MAJOR, PDLIB_ABI_MINOR) == PDLIB_OK);
    assert(pdlib_check_version(PDLIB_ABI_MAJOR + 1u, 0u) == PDLIB_E_VERSION);

    assert(pdlib_use_simulated() == PDLIB_OK);

    /* Zero connect() ceremony: construct handles directly */
    PdRaze *front = pdlib_raze_new("raze-front");
    assert(front != NULL);
    PdPipeline *reef = pdlib_raze_pipeline(front, "reef-loc");
    PdPipeline *algae = pdlib_pipeline_new("172.31.209.217", "algae-detector");
    PdImu *imu = pdlib_imu_new("systemcore");
    PdLedRing *led = pdlib_led_new("esp32-p4");
    PdSensor *power = pdlib_sensor_new("lemnos.power");
    assert(reef && algae && imu && led && power);

    /* Missing signal before injection */
    PdPortMeta meta = {0};
    size_t json_len = 0;
    assert(pdlib_pipeline_output(algae, "centroid_x", &meta, NULL, 0, &json_len) == PDLIB_OK);
    assert(meta.status == PDLIB_SIGNAL_NOT_AVAILABLE);
    assert(meta.sequence == 0);
    assert(isinf(meta.age_s));

    /* Inject simulated frames */
    PdPoseEstimate inj_pose = {0};
    inj_pose.pose.translation = (PdVec3){3.25, 1.75, 0.0};
    inj_pose.pose.rotation = (PdQuaternion){1.0, 0.0, 0.0, 0.0};
    inj_pose.timestamp_ns = 1234567890ULL;
    inj_pose.tag_count = 2;
    assert(pdlib_sim_inject_pose("raze-front", "reef-loc", &inj_pose) == PDLIB_OK);
    assert(pdlib_sim_inject_port_json("172.31.209.217", "algae-detector", "centroid_x", "285.5", 1234567890ULL) == PDLIB_OK);

    PdImuSample inj_imu = {0};
    inj_imu.orientation = (PdQuaternion){1.0, 0.0, 0.0, 0.0};
    inj_imu.yaw_rad = 0.75;
    inj_imu.rate_hz = 200.0;
    inj_imu.timestamp_ns = 1234567890ULL;
    assert(pdlib_sim_inject_imu("systemcore", &inj_imu) == PDLIB_OK);
    assert(pdlib_sim_inject_scalar("lemnos.power", "bus_voltage", 12.6, 1234567890ULL) == PDLIB_OK);

    /* Per-signal refresh + has_updated deduplication */
    PdSignal *sig_cx = pdlib_signal_from_pipeline_output(algae, "centroid_x");
    PdSignal *sig_pose = pdlib_signal_from_pipeline_pose(reef);
    PdSignal *sig_imu = pdlib_signal_from_imu(imu);
    PdSignal *sig_v = pdlib_signal_from_sensor_scalar(power, "bus_voltage");
    assert(sig_cx && sig_pose && sig_imu && sig_v);

    assert(pdlib_signal_refresh(sig_cx) == PDLIB_SIGNAL_OK);
    assert(pdlib_signal_has_updated(sig_cx) == 1);
    assert(pdlib_signal_sequence(sig_cx) == 1);
    assert(pdlib_signal_age_s(sig_cx) < 1.0);
    /* Second refresh without new frame -> has_updated == 0 */
    assert(pdlib_signal_refresh(sig_cx) == PDLIB_SIGNAL_OK);
    assert(pdlib_signal_has_updated(sig_cx) == 0);

    /* Optional batched refresh_all */
    PdSignal *batch[3] = {sig_pose, sig_imu, sig_v};
    int32_t statuses[3] = {-1, -1, -1};
    assert(pdlib_refresh_all(batch, 3, statuses) == PDLIB_OK);
    assert(statuses[0] == PDLIB_SIGNAL_OK && statuses[1] == PDLIB_SIGNAL_OK && statuses[2] == PDLIB_SIGNAL_OK);

    /* Read typed outputs */
    PdPoseEstimate out_pose = {0};
    assert(pdlib_pipeline_pose(reef, &out_pose) == PDLIB_OK);
    assert(fabs(out_pose.pose.translation.x - 3.25) < 1e-9);
    assert(out_pose.tag_count == 2);

    char json_buf[64] = {0};
    assert(pdlib_pipeline_output(algae, "centroid_x", &meta, json_buf, sizeof(json_buf), &json_len) == PDLIB_OK);
    assert(fabs(meta.float_val - 285.5) < 1e-9);

    PdImuSample out_imu = {0};
    assert(pdlib_imu_sample(imu, &out_imu) == PDLIB_OK);
    assert(fabs(out_imu.yaw_rad - 0.75) < 1e-9);

    PdScalarSample out_v = {0};
    assert(pdlib_sensor_scalar(power, "bus_voltage", &out_v) == PDLIB_OK);
    assert(fabs(out_v.value - 12.6) < 1e-9);

    PdLedPattern green = {PDLIB_LED_SOLID, 0, 255, 0, 0, 0.0};
    assert(pdlib_led_set(led, &green) == PDLIB_OK);
    assert(pdlib_led_play_animation(led, "target", "interrupt", 80, 500) == PDLIB_OK);
    assert(pdlib_led_release(led) == PDLIB_OK);
    size_t anims_len = 0;
    assert(pdlib_led_animations_json(led, NULL, 0, &anims_len) == PDLIB_OK);
    assert(anims_len > 2);
    assert(pdlib_pipeline_trigger_json(reef, "trigger.mapping.reset", "true") == PDLIB_OK);

    /* Live SimCamera bridge C ABI */
    PdSimCamera *sim_cam = pdlib_sim_camera_new("127.0.0.1:9210");
    assert(sim_cam != NULL);
    assert(pdlib_sim_camera_is_connected(sim_cam) == 1);
    assert(pdlib_sim_camera_wait_connected(sim_cam, 50) == 1);
    assert(pdlib_sim_camera_set_robot_pose(sim_cam, 4.25, 2.10, 0.0, 1.0, 0.0, 0.0, 0.0) == PDLIB_OK);
    assert(pdlib_sim_camera_set_camera_pose(sim_cam, 0.25, 0.0, 0.55, 1.0, 0.0, 0.0, 0.0) == PDLIB_OK);
    assert(pdlib_sim_camera_set_sensor_config(
        sim_cam, 1280, 800, 60.0, 75.0, "pinhole", 1500.0, 2.0, "frc2026_rebuilt"
    ) == PDLIB_OK);
    pdlib_sim_camera_free(sim_cam);
    size_t missing_len = 0;
    assert(pdlib_sim_locate_bundle("/nonexistent/pdlib-sim-bundle.simbundle", NULL, 0, &missing_len) == PDLIB_E_NOT_FOUND);
    assert(pdlib_sim_managed_stop(NULL) == PDLIB_E_ARGUMENT);

    pdlib_signal_free(sig_cx);
    pdlib_signal_free(sig_pose);
    pdlib_signal_free(sig_imu);
    pdlib_signal_free(sig_v);
    pdlib_sensor_free(power);
    pdlib_led_free(led);
    pdlib_imu_free(imu);
    pdlib_pipeline_free(algae);
    pdlib_pipeline_free(reef);
    pdlib_raze_free(front);

    printf("C11 smoke test OK (ABI %u.%u, pose_x=%.2f, algae_x=%.1f, bus_v=%.2f)\n",
           major, minor, out_pose.pose.translation.x, meta.float_val, out_v.value);
    return 0;
}
