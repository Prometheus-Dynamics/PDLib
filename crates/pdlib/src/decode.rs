//! Decoders for HeliOS Raze, HeliOS ESP32, Daedalus custom pipeline outputs, and Lemnos binary topics.

pub use crate::fast_decode::PacketIngestor;
use crate::types::{
    ImuSample, Point2d, Pose3d, PoseEstimate, Quaternion, TagDetection, Transform3d, ValueType,
    Vec3,
};
use crate::value::Value;
pub use orion::topics::FieldType;
use std::collections::HashMap;

/// One decoded output port update from `<resource>.outputs` or `<resource>.detections`.
#[derive(Clone, Debug, PartialEq)]
pub struct DecodedPortUpdate {
    /// Port name (e.g. `"algae_x"`, `"centroid_x"`).
    pub name: String,
    /// Decoded value payload.
    pub value: Value,
    /// Optional explicit type hint from `"type"` (e.g. `"f64"`, `"bool"`, `"string"`).
    pub type_hint: Option<ValueType>,
    /// Per-port hardware timestamp in nanoseconds.
    pub timestamp_ns: u64,
    /// True when this port is the triggering event (`"port"`), false when it came from the
    /// `"ports"` summary snapshot map (used to preserve per-port `has_updated()`/`sequence()`).
    pub is_trigger: bool,
}

/// Parsed contents of a `<resource>.detections` or `<resource>.outputs` payload.
#[derive(Clone, Debug, Default)]
pub struct DecodedPipelineFrame {
    /// Pipeline / Daedalus graph name (e.g. `"apriltag-live"`, `"algae-tracker"`).
    pub graph: Option<String>,
    /// Capture timestamp in nanoseconds (board `CLOCK_MONOTONIC` or `SampleTime`).
    pub timestamp_ns: u64,
    /// Optional robot pose estimate (if `robot_pose.valid == true`).
    pub robot_pose: Option<PoseEstimate>,
    /// Per-tag detections (merged with `poses` by tag ID when present).
    pub tags: Vec<TagDetection>,
    /// True if `detections` key was explicitly present (even if empty).
    pub has_detections: bool,
    /// Named generic output port updates discovered in this frame.
    pub ports: Vec<DecodedPortUpdate>,
}

/// Parse a type name string from `helios-api`'s `<resource>.outputs` JSON into [`ValueType`].
#[must_use]
pub fn parse_value_type_hint(type_str: &str) -> Option<ValueType> {
    let s = type_str.trim();
    if s.eq_ignore_ascii_case("f64")
        || s.eq_ignore_ascii_case("f32")
        || s.eq_ignore_ascii_case("float")
        || s.eq_ignore_ascii_case("double")
        || s.eq_ignore_ascii_case("number")
    {
        return Some(ValueType::Float);
    }
    if s.eq_ignore_ascii_case("bool") || s.eq_ignore_ascii_case("boolean") {
        return Some(ValueType::Bool);
    }
    if s.eq_ignore_ascii_case("i64")
        || s.eq_ignore_ascii_case("int")
        || s.eq_ignore_ascii_case("i32")
        || s.eq_ignore_ascii_case("u64")
        || s.eq_ignore_ascii_case("u32")
        || s.eq_ignore_ascii_case("i16")
        || s.eq_ignore_ascii_case("u16")
        || s.eq_ignore_ascii_case("i8")
        || s.eq_ignore_ascii_case("u8")
        || s.eq_ignore_ascii_case("isize")
        || s.eq_ignore_ascii_case("usize")
    {
        return Some(ValueType::Int);
    }
    if s.eq_ignore_ascii_case("string")
        || s.eq_ignore_ascii_case("str")
        || s.eq_ignore_ascii_case("text")
    {
        return Some(ValueType::String);
    }
    if s.eq_ignore_ascii_case("null")
        || s.eq_ignore_ascii_case("none")
        || s.eq_ignore_ascii_case("unit")
    {
        return Some(ValueType::Null);
    }
    if s.eq_ignore_ascii_case("f64[]")
        || s.eq_ignore_ascii_case("f32[]")
        || s.eq_ignore_ascii_case("float[]")
        || s.eq_ignore_ascii_case("float_array")
        || s.eq_ignore_ascii_case("vec<f64>")
        || s.eq_ignore_ascii_case("number[]")
    {
        return Some(ValueType::FloatArray);
    }
    if s.eq_ignore_ascii_case("bytes")
        || s.eq_ignore_ascii_case("u8[]")
        || s.eq_ignore_ascii_case("binary")
    {
        return Some(ValueType::Bytes);
    }
    if s.eq_ignore_ascii_case("json")
        || s.eq_ignore_ascii_case("object")
        || s.eq_ignore_ascii_case("array")
        || s.eq_ignore_ascii_case("struct")
    {
        return Some(ValueType::Json);
    }
    None
}

fn coerce_with_hint(raw: &serde_json::Value, hint: Option<ValueType>) -> Value {
    match hint {
        Some(ValueType::Float) => raw
            .as_f64()
            .map(Value::Float)
            .unwrap_or_else(|| Value::from_json(raw.clone())),
        Some(ValueType::Int) => raw
            .as_i64()
            .map(Value::Int)
            .unwrap_or_else(|| Value::from_json(raw.clone())),
        Some(ValueType::Bool) => raw
            .as_bool()
            .map(Value::Bool)
            .unwrap_or_else(|| Value::from_json(raw.clone())),
        Some(ValueType::String) => raw
            .as_str()
            .map(|s| Value::String(s.to_owned()))
            .unwrap_or_else(|| Value::from_json(raw.clone())),
        _ => Value::from_json(raw.clone()),
    }
}

/// Decode a HeliOS `<resource>.outputs` custom Daedalus pipeline JSON payload.
///
/// Expected schema from `helios-api`:
/// ```json
/// {
///   "graph": "algae-tracker",
///   "run_id": 7,
///   "port": "algae_x",
///   "type": "f64",
///   "value": 0.42,
///   "timestamp_ns": 123,
///   "at_ms": 1765080000000,
///   "ports": {
///     "algae_x": { "type": "f64", "value": 0.42, "timestamp_ns": 123, "at_ms": 1765080000000 }
///   }
/// }
/// ```
#[must_use]
pub fn decode_outputs_json(
    json: &serde_json::Value,
    sample_time_ns: u64,
    mount: Transform3d,
) -> DecodedPipelineFrame {
    let mut out = DecodedPipelineFrame {
        graph: json
            .get("graph")
            .or_else(|| json.get("pipeline"))
            .and_then(serde_json::Value::as_str)
            .map(str::to_owned),
        timestamp_ns: json
            .get("timestamp_ns")
            .and_then(serde_json::Value::as_u64)
            .filter(|&t| t > 0)
            .unwrap_or(sample_time_ns),
        ..DecodedPipelineFrame::default()
    };

    let trigger_port = json.get("port").and_then(serde_json::Value::as_str);

    // 1. Triggering single-port event: {"graph": "...", "port": "...", "type"?: "...", "value": ..., "timestamp_ns": ...}
    if let Some(port_name) = trigger_port
        && let Some(val) = json.get("value")
    {
        let hint = json
            .get("type")
            .and_then(serde_json::Value::as_str)
            .and_then(parse_value_type_hint);
        let decoded_val = coerce_with_hint(val, hint);
        out.ports.push(DecodedPortUpdate {
            name: port_name.to_owned(),
            value: decoded_val,
            type_hint: hint,
            timestamp_ns: out.timestamp_ns,
            is_trigger: true,
        });
        if let Some(pose) = parse_pose_estimate_value(val, out.timestamp_ns) {
            out.robot_pose = Some(pose);
        }
        if let Some(tags) = parse_tags_value(val, mount) {
            out.tags = tags;
            out.has_detections = true;
        }
    }

    // 2. Summary port map (`"ports"` or `"outputs"`):
    //    Each entry may be an envelope `{ "type": "f64", "value": 0.42, "timestamp_ns": 123, "at_ms": ... }`
    //    or a direct JSON value. Skip duplicating the triggering port if already emitted above.
    for map_key in ["ports", "outputs"] {
        if let Some(obj) = json.get(map_key).and_then(serde_json::Value::as_object) {
            for (k, v) in obj {
                if trigger_port == Some(k.as_str()) {
                    continue;
                }
                let (decoded_val, hint, entry_ts) = if let Some(entry) = v.as_object()
                    && entry.contains_key("value")
                    && (entry.contains_key("type")
                        || entry.contains_key("timestamp_ns")
                        || entry.contains_key("at_ms"))
                {
                    let h = entry
                        .get("type")
                        .and_then(serde_json::Value::as_str)
                        .and_then(parse_value_type_hint);
                    let ts = entry
                        .get("timestamp_ns")
                        .and_then(serde_json::Value::as_u64)
                        .filter(|&t| t > 0)
                        .unwrap_or(out.timestamp_ns);
                    let val = entry
                        .get("value")
                        .map_or(Value::Null, |raw| coerce_with_hint(raw, h));
                    (val, h, ts)
                } else {
                    (Value::from_json(v.clone()), None, out.timestamp_ns)
                };
                out.ports.push(DecodedPortUpdate {
                    name: k.clone(),
                    value: decoded_val,
                    type_hint: hint,
                    timestamp_ns: entry_ts,
                    is_trigger: trigger_port.is_none(),
                });
            }
        }
    }

    out
}

/// Parsed contents of a `<resource>.board_fast` payload (Linux & ESP32).
#[derive(Clone, Debug, Default)]
pub struct DecodedBoardFast {
    pub timestamp_ns: u64,
    pub imu: Option<ImuSample>,
    pub scalars: Vec<(String, f64)>,
    pub pipeline: Option<DecodedPipelineFrame>,
}

/// Decode a HeliOS `<resource>.detections` or custom Daedalus port JSON payload.
#[must_use]
pub fn decode_detections_json(
    json: &serde_json::Value,
    sample_time_ns: u64,
    mount: Transform3d,
) -> DecodedPipelineFrame {
    let mut out = decode_outputs_json(json, sample_time_ns, mount);

    // Standard per-tag poses map keyed by tag ID
    let mut tag_poses: HashMap<i32, (Pose3d, f64)> = HashMap::new();
    if let Some(poses_arr) = json.get("poses").and_then(serde_json::Value::as_array) {
        for item in poses_arr {
            if let Some(id) = item.get("id").and_then(serde_json::Value::as_i64)
                && let Some(pose) = parse_pose3d_object(item)
            {
                let amb = item
                    .get("ambiguity")
                    .and_then(serde_json::Value::as_f64)
                    .unwrap_or(0.0);
                tag_poses.insert(id as i32, (pose, amb));
            }
        }
    }

    // Standard `detections` array
    if let Some(det_arr) = json.get("detections").and_then(serde_json::Value::as_array) {
        out.has_detections = true;
        for item in det_arr {
            if let Some(mut det) = parse_single_tag(item, mount) {
                if !det.has_pose
                    && let Some((cam_to_tag, amb)) = tag_poses.get(&det.id)
                {
                    det.camera_to_tag = *cam_to_tag;
                    det.robot_to_tag = mount.to_pose3d().transform_by(Transform3d::new(
                        cam_to_tag.translation,
                        cam_to_tag.rotation,
                    ));
                    det.ambiguity = *amb;
                    det.has_pose = true;
                }
                out.tags.push(det);
            }
        }
        out.ports.push(DecodedPortUpdate {
            name: "detections".to_owned(),
            value: Value::from_json(serde_json::Value::Array(det_arr.clone())),
            type_hint: Some(ValueType::Json),
            timestamp_ns: out.timestamp_ns,
            is_trigger: true,
        });
    }

    // Top-level frame latency fallback (`latency_ms` or `ready_ns - capture_ns/timestamp_ns` from HeliOS merged results)
    let frame_latency_s = json
        .get("latency_ms")
        .and_then(serde_json::Value::as_f64)
        .filter(|v| v.is_finite() && *v >= 0.0)
        .map(|ms| ms * 1e-3)
        .or_else(|| {
            let ready = json.get("ready_ns").and_then(serde_json::Value::as_u64)?;
            let cap = json
                .get("capture_ns")
                .and_then(serde_json::Value::as_u64)
                .unwrap_or(out.timestamp_ns);
            (ready > cap && cap > 0).then(|| (ready - cap) as f64 * 1e-9)
        })
        .unwrap_or(0.0);

    // Standard `robot_pose` object
    if let Some(rp) = json.get("robot_pose") {
        if let Some(mut est) = parse_pose_estimate_value(rp, out.timestamp_ns) {
            if est.latency_s == 0.0 && frame_latency_s > 0.0 {
                est.latency_s = frame_latency_s;
            }
            if est.avg_tag_dist_m == 0.0 && !out.tags.is_empty() {
                let mut sum = 0.0;
                let mut count = 0_u32;
                for t in &out.tags {
                    if t.has_pose {
                        sum += t.camera_to_tag.translation.norm();
                        count += 1;
                    }
                }
                if count > 0 {
                    est.avg_tag_dist_m = sum / f64::from(count);
                }
            }
            if est.tag_count == 0 && !out.tags.is_empty() {
                est.tag_count = out.tags.len() as u32;
            }
            out.robot_pose = Some(est);
        }
        out.ports.push(DecodedPortUpdate {
            name: "robot_pose".to_owned(),
            value: Value::from_json(rp.clone()),
            type_hint: Some(ValueType::Json),
            timestamp_ns: out.timestamp_ns,
            is_trigger: true,
        });
    }

    // Optional `map`, `depth`, `ml`, `features`, and numeric metadata ports
    for key in [
        "map",
        "depth",
        "ml",
        "features",
        "rate_hz",
        "latency_ms",
        "sequence",
        "tracked",
        "family",
    ] {
        if let Some(v) = json.get(key)
            && !v.is_null()
        {
            out.ports.push(DecodedPortUpdate {
                name: key.to_owned(),
                value: Value::from_json(v.clone()),
                type_hint: None,
                timestamp_ns: out.timestamp_ns,
                is_trigger: true,
            });
        }
    }

    // Also inspect `map.pose` as fallback robot pose for mapping-3d-live
    if out.robot_pose.is_none()
        && let Some(map_pose) = json.get("map").and_then(|m| m.get("pose"))
        && let Some(mut est) = parse_pose_estimate_value(map_pose, out.timestamp_ns)
    {
        if est.latency_s == 0.0 && frame_latency_s > 0.0 {
            est.latency_s = frame_latency_s;
        }
        out.robot_pose = Some(est);
    }

    out
}

/// Decode a `<resource>.board_fast` JSON payload (Linux Raze/SystemCore and ESP32 MCU).
#[must_use]
pub fn decode_board_fast_json(
    json: &serde_json::Value,
    sample_time_ns: u64,
    mount: Transform3d,
) -> DecodedBoardFast {
    let ts_ns = if sample_time_ns > 0 {
        sample_time_ns
    } else {
        json.get("ts_ms")
            .and_then(serde_json::Value::as_u64)
            .map_or(0, |ms| ms.saturating_mul(1_000_000))
    };

    let mut out = DecodedBoardFast {
        timestamp_ns: ts_ns,
        ..DecodedBoardFast::default()
    };

    if let Some(imu_obj) = json.get("imu").and_then(serde_json::Value::as_object) {
        let mut sample = ImuSample::default();
        let mut any = false;

        if let Some(q) = imu_obj.get("quat").and_then(parse_quat_array) {
            sample.orientation = q.normalized();
            let (r, p, y) = sample.orientation.to_rpy();
            sample.roll_rad = r;
            sample.pitch_rad = p;
            sample.yaw_rad = y;
            any = true;
        }
        if let Some(euler) = imu_obj.get("euler").and_then(parse_vec3_array) {
            // board_fast publishes euler in DEGREES on Linux & MCU.
            sample.roll_rad = euler.x.to_radians();
            sample.pitch_rad = euler.y.to_radians();
            sample.yaw_rad = euler.z.to_radians();
            if imu_obj.get("quat").and_then(parse_quat_array).is_none() {
                sample.orientation =
                    Quaternion::from_rpy(sample.roll_rad, sample.pitch_rad, sample.yaw_rad);
            }
            any = true;
        }
        if let Some(a) = imu_obj.get("accel").and_then(parse_vec3_array) {
            sample.accel_mps2 = a;
            any = true;
        }
        if let Some(g) = imu_obj.get("gyro").and_then(parse_vec3_array) {
            sample.gyro_radps = g;
            any = true;
        }
        if let Some(m) = imu_obj.get("mag").and_then(parse_vec3_array) {
            // board_fast reports mag in Tesla; convert to microtesla (uT) if tiny (< 0.01 T).
            sample.mag_ut = if m.norm() < 0.01 {
                Vec3::new(m.x * 1e6, m.y * 1e6, m.z * 1e6)
            } else {
                m
            };
            any = true;
        }
        if let Some(rate) = imu_obj.get("rate_hz").and_then(serde_json::Value::as_f64) {
            sample.rate_hz = rate;
        }
        if any {
            out.imu = Some(sample);
        }
    }

    if let Some(scalars) = json.get("scalars").and_then(serde_json::Value::as_object) {
        for (k, v) in scalars {
            if let Some(f) = v.as_f64() {
                out.scalars.push((k.clone(), f));
            }
        }
    }

    if let Some(pipe) = json.get("pipeline")
        && pipe.is_object()
    {
        out.pipeline = Some(decode_detections_json(pipe, ts_ns, mount));
    }

    out
}

/// Decode a single binary Orion field sample according to its `FieldType`.
#[must_use]
pub fn decode_orion_field(ty: FieldType, payload: &[u8]) -> Option<Value> {
    match ty {
        FieldType::Bool => payload.first().map(|&b| Value::Bool(b != 0)),
        FieldType::Int => {
            let bytes: [u8; 8] = payload.get(..8)?.try_into().ok()?;
            Some(Value::Int(i64::from_le_bytes(bytes)))
        }
        FieldType::Float => {
            let bytes: [u8; 8] = payload.get(..8)?.try_into().ok()?;
            Some(Value::Float(f64::from_le_bytes(bytes)))
        }
        FieldType::Text => {
            let text = std::str::from_utf8(payload).ok()?;
            if let Ok(json) = serde_json::from_slice::<serde_json::Value>(payload) {
                Some(Value::from_json(json))
            } else {
                Some(Value::String(text.to_owned()))
            }
        }
        FieldType::FloatArray => {
            let (chunks, _) = payload.as_chunks::<8>();
            let out = chunks.iter().map(|&b| f64::from_le_bytes(b)).collect();
            Some(Value::FloatArray(out))
        }
        FieldType::IntArray => {
            let (chunks, _) = payload.as_chunks::<8>();
            let out = chunks
                .iter()
                .map(|&b| serde_json::json!(i64::from_le_bytes(b)))
                .collect();
            Some(Value::Json(serde_json::Value::Array(out)))
        }
        FieldType::Bytes | FieldType::Structured | FieldType::Buffers | FieldType::Unknown(_) => {
            Some(Value::Bytes(payload.to_vec()))
        }
    }
}

/// Parse a [`PoseEstimate`] from a generic JSON value (used for both `robot_pose` and `pose_on(port)`).
#[must_use]
pub fn parse_pose_estimate_value(
    val: &serde_json::Value,
    default_ts_ns: u64,
) -> Option<PoseEstimate> {
    let obj = val.as_object()?;
    if let Some(valid) = obj.get("valid").and_then(serde_json::Value::as_bool)
        && !valid
    {
        return None;
    }
    let pose = if let Some(inner) = obj.get("pose") {
        parse_pose3d_object(inner)?
    } else {
        parse_pose3d_object(val)?
    };

    let timestamp_ns = obj
        .get("timestamp_ns")
        .and_then(serde_json::Value::as_u64)
        .filter(|&t| t > 0)
        .unwrap_or(default_ts_ns);

    let inlier_ids: Vec<i32> = obj
        .get("inlier_ids")
        .or_else(|| obj.get("tag_ids"))
        .and_then(serde_json::Value::as_array)
        .map(|arr| {
            arr.iter()
                .filter_map(serde_json::Value::as_i64)
                .map(|id| id as i32)
                .collect()
        })
        .unwrap_or_default();

    let tag_count = obj
        .get("inlier_tags")
        .or_else(|| obj.get("tag_count"))
        .and_then(serde_json::Value::as_u64)
        .map(|v| v as u32)
        .unwrap_or(inlier_ids.len() as u32);

    let ambiguity = obj
        .get("ambiguity")
        .and_then(serde_json::Value::as_f64)
        .unwrap_or(0.0);

    let latency_s = obj
        .get("latency_s")
        .and_then(serde_json::Value::as_f64)
        .or_else(|| {
            obj.get("latency_ms")
                .and_then(serde_json::Value::as_f64)
                .map(|ms| ms * 1e-3)
        })
        .unwrap_or(0.0);

    let avg_tag_dist_m = obj
        .get("avg_tag_dist_m")
        .and_then(serde_json::Value::as_f64)
        .unwrap_or(0.0);

    let avg_tag_area = obj
        .get("avg_tag_area")
        .and_then(serde_json::Value::as_f64)
        .unwrap_or(0.0);

    let mut std_devs = [0.0_f64; 6];
    let mut has_std_devs = false;
    if let Some(arr) = obj.get("std_devs").and_then(serde_json::Value::as_array) {
        for (dst, src) in std_devs.iter_mut().zip(arr.iter()) {
            if let Some(f) = src.as_f64() {
                *dst = f;
                has_std_devs = true;
            }
        }
    }
    if !has_std_devs
        && let Some(arr) = obj.get("covariance").and_then(serde_json::Value::as_array)
        && arr.len() == 36
    {
        let mut cov = [0.0_f64; 36];
        let mut ok = true;
        for (dst, src) in cov.iter_mut().zip(arr.iter()) {
            match src.as_f64().filter(|f| f.is_finite()) {
                Some(f) => *dst = f,
                None => {
                    ok = false;
                    break;
                }
            }
        }
        if ok {
            std_devs = std_devs_from_left_covariance(&cov, pose.translation);
        }
    }

    Some(PoseEstimate {
        pose,
        timestamp_ns,
        latency_s,
        tag_count,
        avg_tag_dist_m,
        avg_tag_area,
        ambiguity,
        std_devs,
        tag_ids: inlier_ids,
    })
}

/// Convert Eidos's 6×6 row-major left-perturbation pose covariance `(omega, v)` in the target
/// (reference/field) frame into additive `[x, y, z, roll, pitch, yaw]` SI standard deviations.
///
/// Eidos emits `A_from_B' = exp([omega, v]^) A_from_B` (rotation first, then translation;
/// `v = u + t × omega` where `u` is the additive translation error at `t = pose.translation`).
/// Applying `M^{-1}` (`u = v - t × omega`) recovers the additive translation covariance
/// `Sigma_u = M^{-1} Sigma M^{-T}` while rotation variances stay on the top-left diagonal.
#[must_use]
pub(crate) fn std_devs_from_left_covariance(cov: &[f64; 36], t: Vec3) -> [f64; 6] {
    let quad = |row: [f64; 6]| -> f64 {
        let mut sum = 0.0;
        for i in 0..6 {
            let ri = row[i];
            if ri == 0.0 {
                continue;
            }
            for j in 0..6 {
                let rj = row[j];
                if rj != 0.0 {
                    sum += ri * cov[i * 6 + j] * rj;
                }
            }
        }
        if sum.is_finite() {
            sum.max(0.0).sqrt()
        } else {
            0.0
        }
    };
    let sx = quad([0.0, t.z, -t.y, 1.0, 0.0, 0.0]);
    let sy = quad([-t.z, 0.0, t.x, 0.0, 1.0, 0.0]);
    let sz = quad([t.y, -t.x, 0.0, 0.0, 0.0, 1.0]);
    let sroll = cov[0].max(0.0).sqrt();
    let spitch = cov[7].max(0.0).sqrt();
    let syaw = cov[14].max(0.0).sqrt();
    [sx, sy, sz, sroll, spitch, syaw]
}

/// Parse a `Vec<TagDetection>` from a generic JSON value (array of tag objects).
#[must_use]
pub fn parse_tags_value(val: &serde_json::Value, mount: Transform3d) -> Option<Vec<TagDetection>> {
    let arr = val.as_array()?;
    let mut tags = Vec::with_capacity(arr.len());
    for item in arr {
        if let Some(det) = parse_single_tag(item, mount) {
            tags.push(det);
        }
    }
    Some(tags)
}

fn parse_single_tag(item: &serde_json::Value, mount: Transform3d) -> Option<TagDetection> {
    let obj = item.as_object()?;
    let id = obj.get("id").and_then(serde_json::Value::as_i64)? as i32;
    let decision_margin = obj
        .get("decision_margin")
        .and_then(serde_json::Value::as_f64)
        .unwrap_or(0.0);
    let hamming = obj
        .get("hamming")
        .and_then(serde_json::Value::as_u64)
        .unwrap_or(0) as u8;
    let ambiguity = obj
        .get("ambiguity")
        .and_then(serde_json::Value::as_f64)
        .unwrap_or(0.0);

    let mut corners = [Point2d::default(); 4];
    let mut has_corners = false;
    if let Some(arr) = obj.get("corners").and_then(serde_json::Value::as_array)
        && arr.len() == 4
    {
        has_corners = true;
        for (dst, pt) in corners.iter_mut().zip(arr.iter()) {
            if let Some(pair) = pt.as_array() {
                if pair.len() >= 2 {
                    dst.x = pair[0].as_f64().unwrap_or(0.0);
                    dst.y = pair[1].as_f64().unwrap_or(0.0);
                }
            } else if let Some(pobj) = pt.as_object() {
                dst.x = pobj
                    .get("x")
                    .and_then(serde_json::Value::as_f64)
                    .unwrap_or(0.0);
                dst.y = pobj
                    .get("y")
                    .and_then(serde_json::Value::as_f64)
                    .unwrap_or(0.0);
            }
        }
    }

    let center = if let Some(c) = obj.get("center") {
        if let Some(pair) = c.as_array() {
            Point2d::new(
                pair.first()
                    .and_then(serde_json::Value::as_f64)
                    .unwrap_or(0.0),
                pair.get(1)
                    .and_then(serde_json::Value::as_f64)
                    .unwrap_or(0.0),
            )
        } else if let Some(co) = c.as_object() {
            Point2d::new(
                co.get("x")
                    .and_then(serde_json::Value::as_f64)
                    .unwrap_or(0.0),
                co.get("y")
                    .and_then(serde_json::Value::as_f64)
                    .unwrap_or(0.0),
            )
        } else {
            Point2d::default()
        }
    } else if has_corners {
        Point2d::new(
            (corners[0].x + corners[1].x + corners[2].x + corners[3].x) * 0.25,
            (corners[0].y + corners[1].y + corners[2].y + corners[3].y) * 0.25,
        )
    } else {
        Point2d::default()
    };

    let (camera_to_tag, robot_to_tag, has_pose) =
        if let Some(c2t) = obj.get("camera_to_tag").and_then(parse_pose3d_object) {
            let r2t = obj
                .get("robot_to_tag")
                .and_then(parse_pose3d_object)
                .unwrap_or_else(|| {
                    mount
                        .to_pose3d()
                        .transform_by(Transform3d::new(c2t.translation, c2t.rotation))
                });
            (c2t, r2t, true)
        } else if let Some(pose) = parse_pose3d_object(item) {
            let r2t = mount
                .to_pose3d()
                .transform_by(Transform3d::new(pose.translation, pose.rotation));
            (pose, r2t, true)
        } else {
            (Pose3d::identity(), Pose3d::identity(), false)
        };

    Some(TagDetection {
        id,
        decision_margin,
        hamming,
        ambiguity,
        center,
        corners,
        camera_to_tag,
        robot_to_tag,
        has_pose,
    })
}

/// Parse a [`Pose3d`] from JSON in either HeliOS (`translation: [x,y,z]`, `quat: [w,x,y,z]`)
/// or struct (`translation: {x,y,z}`, `rotation: {w,x,y,z}`) or flat (`x,y,z,qw,qx,qy,qz`/`yaw_rad`) form.
#[must_use]
pub fn parse_pose3d_object(val: &serde_json::Value) -> Option<Pose3d> {
    let obj = val.as_object()?;
    let translation = if let Some(t) = obj.get("translation") {
        parse_vec3_any(t)?
    } else if obj.contains_key("x") && obj.contains_key("y") {
        Vec3::new(
            obj.get("x")?.as_f64()?,
            obj.get("y")?.as_f64()?,
            obj.get("z")
                .and_then(serde_json::Value::as_f64)
                .unwrap_or(0.0),
        )
    } else {
        return None;
    };

    let rotation = if let Some(q) = obj.get("quat").or_else(|| obj.get("rotation")) {
        parse_quat_any(q).unwrap_or_else(Quaternion::identity)
    } else if obj.contains_key("qw") {
        Quaternion::new(
            obj.get("qw")
                .and_then(serde_json::Value::as_f64)
                .unwrap_or(1.0),
            obj.get("qx")
                .and_then(serde_json::Value::as_f64)
                .unwrap_or(0.0),
            obj.get("qy")
                .and_then(serde_json::Value::as_f64)
                .unwrap_or(0.0),
            obj.get("qz")
                .and_then(serde_json::Value::as_f64)
                .unwrap_or(0.0),
        )
        .normalized()
    } else if let Some(yaw) = obj
        .get("yaw_rad")
        .or_else(|| obj.get("yaw"))
        .and_then(serde_json::Value::as_f64)
        .or_else(|| {
            obj.get("yaw_deg")
                .and_then(serde_json::Value::as_f64)
                .map(f64::to_radians)
        })
    {
        let roll = obj
            .get("roll_rad")
            .or_else(|| obj.get("roll"))
            .and_then(serde_json::Value::as_f64)
            .or_else(|| {
                obj.get("roll_deg")
                    .and_then(serde_json::Value::as_f64)
                    .map(f64::to_radians)
            })
            .unwrap_or(0.0);
        let pitch = obj
            .get("pitch_rad")
            .or_else(|| obj.get("pitch"))
            .and_then(serde_json::Value::as_f64)
            .or_else(|| {
                obj.get("pitch_deg")
                    .and_then(serde_json::Value::as_f64)
                    .map(f64::to_radians)
            })
            .unwrap_or(0.0);
        Quaternion::from_rpy(roll, pitch, yaw)
    } else {
        Quaternion::identity()
    };

    Some(Pose3d::new(translation, rotation.normalized()))
}

fn parse_vec3_any(v: &serde_json::Value) -> Option<Vec3> {
    if let Some(arr) = parse_vec3_array(v) {
        return Some(arr);
    }
    let obj = v.as_object()?;
    Some(Vec3::new(
        obj.get("x")?.as_f64()?,
        obj.get("y")?.as_f64()?,
        obj.get("z")?.as_f64()?,
    ))
}

fn parse_vec3_array(v: &serde_json::Value) -> Option<Vec3> {
    let arr = v.as_array()?;
    if arr.len() < 3 {
        return None;
    }
    Some(Vec3::new(
        arr[0].as_f64()?,
        arr[1].as_f64()?,
        arr[2].as_f64()?,
    ))
}

fn parse_quat_any(v: &serde_json::Value) -> Option<Quaternion> {
    if let Some(q) = parse_quat_array(v) {
        return Some(q);
    }
    let obj = v.as_object()?;
    Some(Quaternion::new(
        obj.get("w")?.as_f64()?,
        obj.get("x")?.as_f64()?,
        obj.get("y")?.as_f64()?,
        obj.get("z")?.as_f64()?,
    ))
}

fn parse_quat_array(v: &serde_json::Value) -> Option<Quaternion> {
    let arr = v.as_array()?;
    if arr.len() < 4 {
        return None;
    }
    // HeliOS & Eidos serialize quaternions in [w, x, y, z] order.
    Some(Quaternion::new(
        arr[0].as_f64()?,
        arr[1].as_f64()?,
        arr[2].as_f64()?,
        arr[3].as_f64()?,
    ))
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn decodes_raze_detections_and_robot_pose() {
        let raw = serde_json::json!({
            "active": true,
            "graph": "apriltag-live",
            "timestamp_ns": 9876543210_u64,
            "rate_hz": 59.8,
            "detections": [
                {
                    "id": 7,
                    "corners": [[10.0, 20.0], [30.0, 20.0], [30.0, 40.0], [10.0, 40.0]],
                    "decision_margin": 48.2,
                    "hamming": 0
                }
            ],
            "poses": [
                {
                    "id": 7,
                    "translation": [1.5, -0.2, 0.4],
                    "quat": [1.0, 0.0, 0.0, 0.0],
                    "ambiguity": 0.03
                }
            ],
            "robot_pose": {
                "valid": true,
                "frame": "rig",
                "translation": [2.25, 4.10, 0.0],
                "quat": [1.0, 0.0, 0.0, 0.0],
                "ambiguity": 0.04,
                "inlier_tags": 2,
                "inlier_ids": [7, 8]
            }
        });
        let mount = Transform3d::from_xyz_rpy(0.25, 0.0, 0.5, 0.0, 0.0, 0.0);
        let decoded = decode_detections_json(&raw, 111, mount);
        assert_eq!(decoded.graph.as_deref(), Some("apriltag-live"));
        assert_eq!(decoded.timestamp_ns, 9876543210);
        assert_eq!(decoded.tags.len(), 1);
        assert_eq!(decoded.tags[0].id, 7);
        assert!(decoded.tags[0].has_pose);
        assert!((decoded.tags[0].robot_to_tag.x() - 1.75).abs() < 1e-9);
        assert!((decoded.tags[0].center.x - 20.0).abs() < 1e-9);
        let pose = decoded.robot_pose.expect("robot pose");
        assert!((pose.pose.x() - 2.25).abs() < 1e-9);
        assert_eq!(pose.tag_count, 2);
        assert_eq!(pose.tag_ids, vec![7, 8]);
    }

    #[test]
    fn decodes_custom_daedalus_port_event() {
        let raw = serde_json::json!({
            "graph": "algae-detector",
            "port": "centroid_x",
            "value": 312.5,
            "timestamp_ns": 555_000_000_u64
        });
        let decoded = decode_detections_json(&raw, 0, Transform3d::identity());
        assert_eq!(decoded.graph.as_deref(), Some("algae-detector"));
        assert_eq!(decoded.ports.len(), 1);
        assert_eq!(decoded.ports[0].name, "centroid_x");
        assert_eq!(decoded.ports[0].value.as_f64(), Some(312.5));
        assert!(decoded.ports[0].is_trigger);
    }

    #[test]
    fn decodes_helios_outputs_topic_trigger_and_ports_summary() {
        let raw = serde_json::json!({
            "graph": "algae-tracker",
            "run_id": 7,
            "port": "algae_x",
            "type": "f64",
            "value": 0.42,
            "timestamp_ns": 123,
            "at_ms": 1765080000000_u64,
            "ports": {
                "algae_x": { "type": "f64", "value": 0.42, "timestamp_ns": 123, "at_ms": 1765080000000_u64 },
                "algae_seen": { "type": "bool", "value": true, "timestamp_ns": 120, "at_ms": 1765080000000_u64 }
            }
        });
        let decoded = decode_outputs_json(&raw, 0, Transform3d::identity());
        assert_eq!(decoded.graph.as_deref(), Some("algae-tracker"));
        assert_eq!(decoded.ports.len(), 2);

        let trig = decoded.ports.iter().find(|p| p.name == "algae_x").unwrap();
        assert!(trig.is_trigger);
        assert_eq!(trig.type_hint, Some(ValueType::Float));
        assert_eq!(trig.value.as_f64(), Some(0.42));
        assert_eq!(trig.timestamp_ns, 123);

        let other = decoded
            .ports
            .iter()
            .find(|p| p.name == "algae_seen")
            .unwrap();
        assert!(!other.is_trigger);
        assert_eq!(other.type_hint, Some(ValueType::Bool));
        assert_eq!(other.value.as_bool(), Some(true));
        assert_eq!(other.timestamp_ns, 120);
    }

    #[test]
    fn decodes_board_fast_imu_and_scalars() {
        let raw = serde_json::json!({
            "ts_ms": 1234,
            "live": true,
            "imu": {
                "euler": [0.0, 0.0, 90.0],
                "accel": [0.0, 0.0, 9.81],
                "gyro": [0.1, -0.2, 0.3],
                "mag": [0.00003, 0.0, 0.0],
                "rate_hz": 100.0
            },
            "scalars": {
                "fps": 42.5,
                "lemnos.power:bus_voltage": 12.4
            }
        });
        let fast = decode_board_fast_json(&raw, 0, Transform3d::identity());
        let imu = fast.imu.expect("imu");
        assert!((imu.yaw_rad - std::f64::consts::FRAC_PI_2).abs() < 1e-9);
        assert!((imu.mag_ut.x - 30.0).abs() < 1e-6);
        assert_eq!(fast.scalars.len(), 2);
    }

    #[test]
    fn decodes_eidos_left_perturbation_covariance_to_additive_std_devs() {
        // Known additive sigmas: rot = [0.01, 0.02, 0.03] rad, pos = [0.05, 0.08, 0.12] m
        // at field position t = (8.2, 4.1, 0.5) m (FRC 2026 REBUILT field scale).
        let t = Vec3::new(8.2, 4.1, 0.5);
        let add_diag = [
            0.01_f64.powi(2),
            0.02_f64.powi(2),
            0.03_f64.powi(2),
            0.05_f64.powi(2),
            0.08_f64.powi(2),
            0.12_f64.powi(2),
        ];
        // Apply Eidos `left_perturbation_covariance`: M * Sigma_add * M^T
        // where v = u + t x omega.
        let mut m = [[0.0_f64; 6]; 6];
        for (i, row) in m.iter_mut().enumerate() {
            row[i] = 1.0;
        }
        m[3][1] = -t.z;
        m[3][2] = t.y;
        m[4][0] = t.z;
        m[4][2] = -t.x;
        m[5][0] = -t.y;
        m[5][1] = t.x;

        let mut cov_flat = Vec::with_capacity(36);
        for a in 0..6 {
            for b in 0..6 {
                let mut val = 0.0;
                for k in 0..6 {
                    val += m[a][k] * add_diag[k] * m[b][k];
                }
                cov_flat.push(val);
            }
        }

        let raw = serde_json::json!({
            "graph": "apriltag-live",
            "timestamp_ns": 5_000_000_u64,
            "robot_pose": {
                "valid": true,
                "frame": "rig",
                "translation": [t.x, t.y, t.z],
                "quat": [1.0, 0.0, 0.0, 0.0],
                "rms_px": 0.19,
                "ambiguity": 0.03,
                "inlier_tags": 2,
                "inlier_ids": [19, 20],
                "mirror": "disambiguated",
                "covariance": cov_flat,
                "source": "vision+imu",
                "imu_fused": true
            }
        });
        let decoded = decode_detections_json(&raw, 0, Transform3d::identity());
        let est = decoded.robot_pose.expect("valid robot pose");
        assert!(est.has_std_devs());
        assert!((est.std_devs[0] - 0.05).abs() < 1e-12);
        assert!((est.std_devs[1] - 0.08).abs() < 1e-12);
        assert!((est.std_devs[2] - 0.12).abs() < 1e-12);
        assert!((est.std_devs[3] - 0.01).abs() < 1e-12);
        assert!((est.std_devs[4] - 0.02).abs() < 1e-12);
        assert!((est.std_devs[5] - 0.03).abs() < 1e-12);
    }

    #[test]
    fn rejects_ambiguous_or_refused_robot_pose_while_preserving_raw_port() {
        let eidos_ambiguous = serde_json::json!({
            "graph": "apriltag-live",
            "timestamp_ns": 6_000_000_u64,
            "robot_pose": {
                "valid": false,
                "status": "ambiguous",
                "frame": "rig",
                "translation": [1.25, 2.0, 0.0],
                "quat": [1.0, 0.0, 0.0, 0.0],
                "ambiguity": 0.6,
                "inlier_tags": 2,
                "inlier_ids": [19, 20],
                "mirror_ratio": 0.875,
                "alternative": {
                    "translation": [3.75, -1.0, 0.0],
                    "quat": [0.0, 0.0, 0.0, 1.0],
                    "rms_px": 0.24
                }
            }
        });
        let dec = decode_detections_json(&eidos_ambiguous, 0, Transform3d::identity());
        assert!(dec.robot_pose.is_none());
        let rp_port = dec
            .ports
            .iter()
            .find(|p| p.name == "robot_pose")
            .expect("raw robot_pose port preserved");
        assert_eq!(rp_port.value.as_json()["status"], "ambiguous");
        assert_eq!(rp_port.value.as_json()["mirror_ratio"], 0.875);

        let helios_refused = serde_json::json!({
            "graph": "apriltag-live",
            "timestamp_ns": 7_000_000_u64,
            "robot_pose": {
                "valid": false,
                "refused": "ambiguity",
                "why": "ambiguity 0.45 is 0.4 or more: its tags may be solved as their mirror",
                "translation": [2.0, 3.0, 0.0],
                "quat": [1.0, 0.0, 0.0, 0.0],
                "ambiguity": 0.45,
                "inlier_tags": 1
            }
        });
        let dec2 = decode_detections_json(&helios_refused, 0, Transform3d::identity());
        assert!(dec2.robot_pose.is_none());
        let rp_port2 = dec2
            .ports
            .iter()
            .find(|p| p.name == "robot_pose")
            .expect("refused robot_pose port preserved");
        assert_eq!(rp_port2.value.as_json()["refused"], "ambiguity");
    }

    #[test]
    fn decodes_depth_and_ml_modalities() {
        let raw = serde_json::json!({
            "graph": "ml-detect-live",
            "timestamp_ns": 8_000_000_u64,
            "depth": {
                "frame": 12,
                "width": 144,
                "height": 108,
                "kind": "relative_inverse",
                "scale": 0.0025,
                "shift": 0.1,
                "source": "ml",
                "run_id": 4,
                "grid_w": 2,
                "grid_h": 2,
                "grid_b64": "AAAAAAAA",
                "points": []
            },
            "ml": {
                "camera": "cam0.isp1",
                "sequence": 42,
                "timestamp_ns": 8_000_000_u64,
                "width": 640,
                "height": 400,
                "accelerator": "npu",
                "detections": [
                    {
                        "class_id": 0,
                        "label": "fuel",
                        "confidence": 0.9125,
                        "bbox": [120.0, 80.0, 210.0, 170.0]
                    }
                ],
                "classes": [
                    { "class_id": 0, "label": "fuel", "confidence": 0.9125 }
                ]
            }
        });
        let decoded = decode_detections_json(&raw, 0, Transform3d::identity());
        let depth_port = decoded
            .ports
            .iter()
            .find(|p| p.name == "depth")
            .expect("depth port");
        let depth_json = depth_port.value.as_json();
        assert_eq!(depth_json["source"], "ml");
        assert_eq!(depth_json["run_id"], 4);
        assert_eq!(depth_json["kind"], "relative_inverse");
        assert_eq!(depth_json["points"], serde_json::json!([]));

        let ml_port = decoded
            .ports
            .iter()
            .find(|p| p.name == "ml")
            .expect("ml port");
        let ml_json = ml_port.value.as_json();
        assert_eq!(ml_json["accelerator"], "npu");
        assert_eq!(ml_json["detections"][0]["label"], "fuel");
        assert_eq!(ml_json["classes"][0]["class_id"], 0);
    }
}
