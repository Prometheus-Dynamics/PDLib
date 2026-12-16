//! Emits `bindings/c/include/pdlib.h` (C11 / C++ compatible flat ABI header).

use crate::spec::{
    ABI_MAJOR, ABI_MINOR, GENERATED_BANNER, GeneratedFile, LED_MODES, SIGNAL_STATUSES,
    STATUS_CODES, VALUE_TYPES,
};
use std::fmt::Write as _;

pub fn generate() -> Vec<GeneratedFile> {
    let mut s = String::with_capacity(16 * 1024);
    let _ = writeln!(s, "/* {GENERATED_BANNER} */");
    let _ = writeln!(s, "#ifndef PDLIB_H");
    let _ = writeln!(s, "#define PDLIB_H");
    let _ = writeln!(s);
    let _ = writeln!(s, "#include <stddef.h>");
    let _ = writeln!(s, "#include <stdint.h>");
    let _ = writeln!(s);
    let _ = writeln!(s, "#ifdef __cplusplus");
    let _ = writeln!(s, "extern \"C\" {{");
    let _ = writeln!(s, "#endif");
    let _ = writeln!(s);
    let _ = writeln!(s, "#define PDLIB_ABI_MAJOR {ABI_MAJOR}u");
    let _ = writeln!(s, "#define PDLIB_ABI_MINOR {ABI_MINOR}u");
    let _ = writeln!(s);

    let _ = writeln!(s, "/* Return status codes */");
    for &(name, val, doc) in STATUS_CODES {
        let _ = writeln!(s, "#define {name} ({val}) /* {doc} */");
    }
    let _ = writeln!(s);

    let _ = writeln!(s, "/* Signal freshness / health status */");
    for &(c_name, _, val) in SIGNAL_STATUSES {
        let _ = writeln!(s, "#define {c_name} ({val})");
    }
    let _ = writeln!(s);

    let _ = writeln!(s, "/* Dynamic pipeline port value types */");
    for &(c_name, _, val) in VALUE_TYPES {
        let _ = writeln!(s, "#define {c_name} ({val})");
    }
    let _ = writeln!(s);

    let _ = writeln!(s, "/* LED pattern modes */");
    for &(c_name, _, val) in LED_MODES {
        let _ = writeln!(s, "#define {c_name} ({val}u)");
    }
    let _ = writeln!(s);

    s.push_str(
        r#"/* Opaque handles */
typedef struct PdRaze PdRaze;
typedef struct PdPipeline PdPipeline;
typedef struct PdImu PdImu;
typedef struct PdLedRing PdLedRing;
typedef struct PdSensor PdSensor;
typedef struct PdSimCamera PdSimCamera;
typedef struct PdManagedSimCamera PdManagedSimCamera;
typedef struct PdSignal PdSignal;

/* Flat POD structs (SI units, right-handed FLU coordinates) */
typedef struct PdVec3 {
    double x;
    double y;
    double z;
} PdVec3;

typedef struct PdQuaternion {
    double w;
    double x;
    double y;
    double z;
} PdQuaternion;

typedef struct PdPose3d {
    PdVec3 translation;
    PdQuaternion rotation;
} PdPose3d;

typedef struct PdTransform3d {
    PdVec3 translation;
    PdQuaternion rotation;
} PdTransform3d;

typedef struct PdPoint2d {
    double x;
    double y;
} PdPoint2d;

typedef struct PdPoseEstimate {
    PdPose3d pose;
    uint64_t timestamp_ns;
    double age_s;
    uint64_t sequence;
    double latency_s;
    double avg_tag_dist_m;
    double avg_tag_area;
    double ambiguity;
    double std_devs[6];
    uint32_t tag_count;
    int32_t status;
} PdPoseEstimate;

typedef struct PdTagDetection {
    PdPose3d camera_to_tag;
    PdPose3d robot_to_tag;
    PdPoint2d center;
    PdPoint2d corners[4];
    double decision_margin;
    double ambiguity;
    int32_t id;
    uint8_t hamming;
    uint8_t has_pose;
    uint8_t reserved[2];
} PdTagDetection;

typedef struct PdImuSample {
    PdQuaternion orientation;
    PdVec3 accel;
    PdVec3 gyro;
    PdVec3 mag;
    double roll_rad;
    double pitch_rad;
    double yaw_rad;
    double temperature_c;
    double rate_hz;
    uint64_t timestamp_ns;
    double age_s;
    uint64_t sequence;
    int32_t status;
    int32_t reserved;
} PdImuSample;

typedef struct PdLedPattern {
    uint32_t mode;
    uint8_t r;
    uint8_t g;
    uint8_t b;
    uint8_t reserved;
    double param;
} PdLedPattern;

typedef struct PdScalarSample {
    double value;
    uint64_t timestamp_ns;
    double age_s;
    uint64_t sequence;
    int32_t status;
    int32_t reserved;
} PdScalarSample;

typedef struct PdPortMeta {
    int32_t value_type;
    int32_t status;
    uint64_t timestamp_ns;
    double age_s;
    uint64_t sequence;
    int64_t int_val;
    double float_val;
    uint8_t bool_val;
    uint8_t reserved[7];
} PdPortMeta;

#if defined(__STDC_VERSION__) && __STDC_VERSION__ >= 201112L
_Static_assert(sizeof(PdVec3) == 24, "PdVec3 layout mismatch");
_Static_assert(sizeof(PdQuaternion) == 32, "PdQuaternion layout mismatch");
_Static_assert(sizeof(PdPose3d) == 56, "PdPose3d layout mismatch");
_Static_assert(sizeof(PdPoseEstimate) == 168, "PdPoseEstimate layout mismatch");
_Static_assert(sizeof(PdTagDetection) == 216, "PdTagDetection layout mismatch");
_Static_assert(sizeof(PdImuSample) == 176, "PdImuSample layout mismatch");
_Static_assert(sizeof(PdLedPattern) == 16, "PdLedPattern layout mismatch");
_Static_assert(sizeof(PdScalarSample) == 40, "PdScalarSample layout mismatch");
_Static_assert(sizeof(PdPortMeta) == 56, "PdPortMeta layout mismatch");
#endif

/* ABI version & error inspection */
void pdlib_abi_version(uint32_t *major_out, uint32_t *minor_out);
int32_t pdlib_check_version(uint32_t major, uint32_t minor);
const char *pdlib_last_error(void);

/* Optional runtime configuration, simulation mode & discovery (never required) */
int32_t pdlib_configure(const char *default_address, const char *operator_key_path, uint32_t stale_timeout_ms);
int32_t pdlib_use_simulated(void);
int32_t pdlib_use_live(void);
int32_t pdlib_devices_json(char *buf, size_t cap, size_t *out_len);

/* Raze / VisionCamera */
PdRaze *pdlib_raze_new(const char *target);
void pdlib_raze_free(PdRaze *raze);
PdPipeline *pdlib_raze_pipeline(const PdRaze *raze, const char *name);
int32_t pdlib_raze_pose(const PdRaze *raze, PdPoseEstimate *out);
int32_t pdlib_raze_tags(
    const PdRaze *raze,
    PdTagDetection *out_buf,
    size_t capacity,
    size_t *out_len,
    uint64_t *out_timestamp_ns,
    int32_t *out_status
);
int32_t pdlib_raze_has_tag(const PdRaze *raze, int32_t tag_id);
int32_t pdlib_raze_switch_pipeline(const PdRaze *raze, const char *name);
int32_t pdlib_raze_set_mount(const PdRaze *raze, const PdTransform3d *mount);
int32_t pdlib_raze_get_mount(const PdRaze *raze, PdTransform3d *out);
int32_t pdlib_raze_is_connected(const PdRaze *raze);
int32_t pdlib_raze_wait_connected(const PdRaze *raze, uint32_t timeout_ms);
int32_t pdlib_raze_pipelines_json(const PdRaze *raze, char *buf, size_t cap, size_t *out_len);

/* Pipeline (arbitrary & multiple pipelines + generic port outputs) */
PdPipeline *pdlib_pipeline_new(const char *target, const char *pipeline_name);
void pdlib_pipeline_free(PdPipeline *pipeline);
int32_t pdlib_pipeline_pose(const PdPipeline *pipeline, PdPoseEstimate *out);
int32_t pdlib_pipeline_pose_on(const PdPipeline *pipeline, const char *port, PdPoseEstimate *out);
int32_t pdlib_pipeline_tags(
    const PdPipeline *pipeline,
    PdTagDetection *out_buf,
    size_t capacity,
    size_t *out_len,
    uint64_t *out_timestamp_ns,
    int32_t *out_status
);
int32_t pdlib_pipeline_tags_on(
    const PdPipeline *pipeline,
    const char *port,
    PdTagDetection *out_buf,
    size_t capacity,
    size_t *out_len,
    uint64_t *out_timestamp_ns,
    int32_t *out_status
);
int32_t pdlib_pipeline_has_tag(const PdPipeline *pipeline, int32_t tag_id);
int32_t pdlib_pipeline_output(
    const PdPipeline *pipeline,
    const char *port,
    PdPortMeta *out_meta,
    char *json_buf,
    size_t json_cap,
    size_t *out_json_len
);
int32_t pdlib_pipeline_output_f64_vec(
    const PdPipeline *pipeline,
    const char *port,
    double *out_buf,
    size_t capacity,
    size_t *out_len,
    int32_t *out_status
);
int32_t pdlib_pipeline_ports_json(const PdPipeline *pipeline, char *buf, size_t cap, size_t *out_len);
int32_t pdlib_pipeline_set_param_json(const PdPipeline *pipeline, const char *key, const char *value_json);
int32_t pdlib_pipeline_activate(const PdPipeline *pipeline);
int32_t pdlib_pipeline_trigger_json(const PdPipeline *pipeline, const char *topic, const char *value_json);
int32_t pdlib_pipeline_is_connected(const PdPipeline *pipeline);

/* IMU */
PdImu *pdlib_imu_new(const char *target);
void pdlib_imu_free(PdImu *imu);
int32_t pdlib_imu_sample(const PdImu *imu, PdImuSample *out);
int32_t pdlib_imu_zero_yaw(const PdImu *imu);
int32_t pdlib_imu_is_connected(const PdImu *imu);

/* LED Ring */
PdLedRing *pdlib_led_new(const char *target);
void pdlib_led_free(PdLedRing *led);
int32_t pdlib_led_set(const PdLedRing *led, const PdLedPattern *pattern);
int32_t pdlib_led_off(const PdLedRing *led);
int32_t pdlib_led_set_brightness(const PdLedRing *led, double brightness);
double pdlib_led_brightness(const PdLedRing *led);
int32_t pdlib_led_play_animation(
    const PdLedRing *led,
    const char *animation,
    const char *mode,
    uint8_t priority,
    uint32_t duration_ms
);
int32_t pdlib_led_release(const PdLedRing *led);
int32_t pdlib_led_animations_json(const PdLedRing *led, char *buf, size_t cap, size_t *out_len);

/* Generic Lemnos Sensor */
PdSensor *pdlib_sensor_new(const char *target);
void pdlib_sensor_free(PdSensor *sensor);
int32_t pdlib_sensor_scalar(const PdSensor *sensor, const char *field, PdScalarSample *out);
int32_t pdlib_sensor_fields_json(const PdSensor *sensor, char *buf, size_t cap, size_t *out_len);
int32_t pdlib_sensor_set_json(const PdSensor *sensor, const char *field, const char *value_json);

/* Per-signal refresh & optional batched refresh for 200+ Hz loops */
PdSignal *pdlib_signal_from_pipeline_pose(const PdPipeline *pipeline);
PdSignal *pdlib_signal_from_pipeline_output(const PdPipeline *pipeline, const char *port);
PdSignal *pdlib_signal_from_imu(const PdImu *imu);
PdSignal *pdlib_signal_from_sensor_scalar(const PdSensor *sensor, const char *field);
void pdlib_signal_free(PdSignal *sig);
int32_t pdlib_signal_refresh(const PdSignal *sig);
int32_t pdlib_signal_has_updated(const PdSignal *sig);
uint64_t pdlib_signal_sequence(const PdSignal *sig);
double pdlib_signal_age_s(const PdSignal *sig);
int32_t pdlib_refresh_all(PdSignal *const *signals, size_t count, int32_t *out_statuses);

/* Simulation injection helpers */
int32_t pdlib_sim_inject_pose(const char *target, const char *pipeline, const PdPoseEstimate *estimate);
int32_t pdlib_sim_inject_tags(
    const char *target,
    const char *pipeline,
    const PdTagDetection *tags,
    size_t count,
    uint64_t timestamp_ns
);
int32_t pdlib_sim_inject_port_json(
    const char *target,
    const char *pipeline,
    const char *port,
    const char *value_json,
    uint64_t timestamp_ns
);
int32_t pdlib_sim_inject_imu(const char *target, const PdImuSample *sample);
int32_t pdlib_sim_inject_scalar(const char *target, const char *field, double value, uint64_t timestamp_ns);
int32_t pdlib_sim_set_connected(const char *target, int32_t connected);

/* Live Simulated Camera Bridge (`SimCamera` -> real `helios-sim` Orion node) */
PdSimCamera *pdlib_sim_camera_new(const char *target);
void pdlib_sim_camera_free(PdSimCamera *cam);
int32_t pdlib_sim_camera_set_robot_pose(
    const PdSimCamera *cam,
    double x,
    double y,
    double z,
    double qw,
    double qx,
    double qy,
    double qz
);
int32_t pdlib_sim_camera_set_camera_pose(
    const PdSimCamera *cam,
    double x,
    double y,
    double z,
    double qw,
    double qx,
    double qy,
    double qz
);
int32_t pdlib_sim_camera_set_sensor_config(
    const PdSimCamera *cam,
    uint32_t width,
    uint32_t height,
    double fps,
    double hfov_deg,
    const char *lens_model,
    double exposure_us,
    double gain_db,
    const char *scene
);
int32_t pdlib_sim_camera_is_connected(const PdSimCamera *cam);
int32_t pdlib_sim_camera_wait_connected(const PdSimCamera *cam, uint32_t timeout_ms);

/* Managed `helios-sim` `.simbundle` discovery, verification, download & process lifecycle */
int32_t pdlib_sim_locate_bundle(const char *explicit_path, char *buf, size_t cap, size_t *out_len);
int32_t pdlib_sim_download_release_bundle(
    const char *version,
    const char *dest_dir,
    char *buf,
    size_t cap,
    size_t *out_len
);
PdManagedSimCamera *pdlib_sim_launch(
    const char *name,
    const char *bundle_path,
    const char *scene,
    uint32_t width,
    uint32_t height,
    double fps,
    double hfov_deg,
    const char *lens_model,
    uint32_t ready_timeout_ms
);
void pdlib_sim_managed_free(PdManagedSimCamera *sim);
int32_t pdlib_sim_managed_stop(PdManagedSimCamera *sim);
PdSimCamera *pdlib_sim_managed_camera(const PdManagedSimCamera *sim);
PdRaze *pdlib_sim_managed_raze(const PdManagedSimCamera *sim);
int32_t pdlib_sim_managed_orion_addr(const PdManagedSimCamera *sim, char *buf, size_t cap, size_t *out_len);
int32_t pdlib_sim_managed_http_url(const PdManagedSimCamera *sim, char *buf, size_t cap, size_t *out_len);
int32_t pdlib_sim_managed_sim_url(const PdManagedSimCamera *sim, char *buf, size_t cap, size_t *out_len);

#ifdef __cplusplus
}
#endif

#endif /* PDLIB_H */
"#,
    );

    vec![GeneratedFile {
        rel_path: "bindings/c/include/pdlib.h".to_owned(),
        content: s,
    }]
}
