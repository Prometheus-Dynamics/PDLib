//! Zero-DOM streaming `serde::de::DeserializeSeed` decoders with reusable scratch buffers
//! for `orion_worker` packet ingestion (`.detections`, `.outputs`, `.board_fast`, and Lemnos binary).
//!
//! Steady-state frame ingestion performs zero heap allocations for pose estimates, AprilTag arrays,
//! scalar/bool/int output ports, IMU samples, and Lemnos telemetry scalars.

use crate::decode::{
    decode_detections_json, decode_orion_field, parse_pose_estimate_value, parse_tags_value,
    parse_value_type_hint,
};
use crate::runtime::Runtime;
use crate::types::{
    ImuSample, Point2d, Pose3d, PoseEstimate, Quaternion, TagDetection, Transform3d, ValueType,
    Vec3,
};
use crate::value::Value;
use orion::topics::FieldType;
use serde::de::{self, DeserializeSeed, Deserializer, IgnoredAny, MapAccess, SeqAccess, Visitor};
use std::borrow::Cow;
use std::fmt;

struct ScratchPort {
    name: String,
    value: Value,
    type_hint: Option<ValueType>,
    timestamp_ns: u64,
    is_trigger: bool,
}

impl ScratchPort {
    fn new() -> Self {
        Self {
            name: String::new(),
            value: Value::Null,
            type_hint: None,
            timestamp_ns: 0,
            is_trigger: false,
        }
    }
}

struct ScratchScalar {
    name: String,
    value: f64,
}

impl ScratchScalar {
    fn new() -> Self {
        Self {
            name: String::new(),
            value: 0.0,
        }
    }
}

/// Reusable scratch state owned by [`PacketIngestor`] on each Orion worker thread.
pub struct IngestScratch {
    graph: String,
    has_graph: bool,
    timestamp_ns: u64,
    trigger_port: String,
    has_trigger_port: bool,
    trigger_hint: Option<ValueType>,
    has_trigger_value: bool,
    trigger_value: Value,
    has_detections: bool,
    tags: Vec<TagDetection>,
    tag_poses: Vec<(i32, Pose3d, f64)>,
    has_robot_pose: bool,
    robot_pose: PoseEstimate,
    ports: Vec<ScratchPort>,
    ports_len: usize,
    // Board fast state
    ts_ms: u64,
    has_imu: bool,
    imu: ImuSample,
    scalars: Vec<ScratchScalar>,
    scalars_len: usize,
    has_nested_pipeline: bool,
    nested_pipeline_json: Option<serde_json::Value>,
    // Optional raw fallback for legacy `map`/`depth` keys
    raw_map: Option<serde_json::Value>,
    raw_depth: Option<serde_json::Value>,
}

impl Default for IngestScratch {
    fn default() -> Self {
        Self::new()
    }
}

impl IngestScratch {
    #[must_use]
    pub fn new() -> Self {
        Self {
            graph: String::with_capacity(32),
            has_graph: false,
            timestamp_ns: 0,
            trigger_port: String::with_capacity(32),
            has_trigger_port: false,
            trigger_hint: None,
            has_trigger_value: false,
            trigger_value: Value::Null,
            has_detections: false,
            tags: Vec::with_capacity(16),
            tag_poses: Vec::with_capacity(16),
            has_robot_pose: false,
            robot_pose: PoseEstimate {
                tag_ids: Vec::with_capacity(16),
                ..PoseEstimate::default()
            },
            ports: Vec::with_capacity(16),
            ports_len: 0,
            ts_ms: 0,
            has_imu: false,
            imu: ImuSample::default(),
            scalars: Vec::with_capacity(16),
            scalars_len: 0,
            has_nested_pipeline: false,
            nested_pipeline_json: None,
            raw_map: None,
            raw_depth: None,
        }
    }

    fn reset_pipeline(&mut self, sample_time_ns: u64) {
        self.graph.clear();
        self.has_graph = false;
        self.timestamp_ns = sample_time_ns;
        self.trigger_port.clear();
        self.has_trigger_port = false;
        self.trigger_hint = None;
        self.has_trigger_value = false;
        self.trigger_value = Value::Null;
        self.has_detections = false;
        self.tags.clear();
        self.tag_poses.clear();
        self.has_robot_pose = false;
        self.robot_pose.pose = Pose3d::identity();
        self.robot_pose.timestamp_ns = 0;
        self.robot_pose.latency_s = 0.0;
        self.robot_pose.tag_count = 0;
        self.robot_pose.avg_tag_dist_m = 0.0;
        self.robot_pose.avg_tag_area = 0.0;
        self.robot_pose.ambiguity = 0.0;
        self.robot_pose.std_devs = [0.0; 6];
        self.robot_pose.tag_ids.clear();
        self.ports_len = 0;
        self.raw_map = None;
        self.raw_depth = None;
    }

    fn reset_board_fast(&mut self) {
        self.ts_ms = 0;
        self.has_imu = false;
        self.imu = ImuSample::default();
        self.scalars_len = 0;
        self.has_nested_pipeline = false;
        self.nested_pipeline_json = None;
    }

    fn push_port(
        &mut self,
        name: &str,
        value: Value,
        type_hint: Option<ValueType>,
        timestamp_ns: u64,
        is_trigger: bool,
    ) {
        if self.ports_len == self.ports.len() {
            self.ports.push(ScratchPort::new());
        }
        let slot = &mut self.ports[self.ports_len];
        slot.name.clear();
        slot.name.push_str(name);
        slot.value = value;
        slot.type_hint = type_hint;
        slot.timestamp_ns = timestamp_ns;
        slot.is_trigger = is_trigger;
        self.ports_len += 1;
    }

    fn push_scalar(&mut self, name: &str, value: f64) {
        if self.scalars_len == self.scalars.len() {
            self.scalars.push(ScratchScalar::new());
        }
        let slot = &mut self.scalars[self.scalars_len];
        slot.name.clear();
        slot.name.push_str(name);
        slot.value = value;
        self.scalars_len += 1;
    }
}

/// Stateful packet ingestor used by the Orion background worker thread to decode
/// incoming Orion topic payloads and route them into [`Runtime`] with zero
/// steady-state heap allocations.
#[derive(Default)]
pub struct PacketIngestor {
    scratch: IngestScratch,
}

impl PacketIngestor {
    /// Construct a new packet ingestor with pre-sized reusable scratch buffers.
    #[must_use]
    pub fn new() -> Self {
        Self {
            scratch: IngestScratch::new(),
        }
    }

    /// Decode and route a `<resource>.detections` JSON payload (zero-DOM streaming path).
    #[inline(never)]
    pub fn ingest_detections(
        &mut self,
        endpoint: &str,
        resource: &str,
        payload: &[u8],
        ts_ns: u64,
        runtime: &Runtime,
    ) {
        let mount = runtime.mount_for(resource);
        self.scratch.reset_pipeline(ts_ns);

        let mut de = serde_json::Deserializer::from_slice(payload);
        if (PipelinePacketSeed {
            scratch: &mut self.scratch,
            mount,
            parse_detections: true,
        })
        .deserialize(&mut de)
        .is_err()
        {
            return;
        }

        self.finalize_and_route_pipeline(endpoint, resource, payload, mount, runtime);
    }

    /// Decode and route a `<resource>.outputs` JSON payload (zero-DOM streaming path).
    #[inline(never)]
    pub fn ingest_outputs(
        &mut self,
        endpoint: &str,
        resource: &str,
        payload: &[u8],
        ts_ns: u64,
        runtime: &Runtime,
    ) {
        let mount = runtime.mount_for(resource);
        self.scratch.reset_pipeline(ts_ns);

        let mut de = serde_json::Deserializer::from_slice(payload);
        if (PipelinePacketSeed {
            scratch: &mut self.scratch,
            mount,
            parse_detections: false,
        })
        .deserialize(&mut de)
        .is_err()
        {
            return;
        }

        self.finalize_and_route_pipeline(endpoint, resource, payload, mount, runtime);
    }

    /// Decode and route a `<resource>.board_fast` JSON payload (zero-DOM streaming path).
    #[inline(never)]
    pub fn ingest_board_fast(
        &mut self,
        endpoint: &str,
        resource: &str,
        payload: &[u8],
        ts_ns: u64,
        runtime: &Runtime,
    ) {
        self.scratch.reset_board_fast();
        let mut de = serde_json::Deserializer::from_slice(payload);
        if (BoardFastSeed {
            scratch: &mut self.scratch,
        })
        .deserialize(&mut de)
        .is_err()
        {
            return;
        }

        let effective_ts = if ts_ns > 0 {
            ts_ns
        } else {
            self.scratch.ts_ms.saturating_mul(1_000_000)
        };
        let imu_opt = self.scratch.has_imu.then_some(self.scratch.imu);
        let scalars_len = self.scratch.scalars_len;
        runtime.route_board_fast_borrowed(
            endpoint,
            resource,
            effective_ts,
            imu_opt,
            self.scratch.scalars[..scalars_len]
                .iter()
                .map(|s| (s.name.as_str(), s.value)),
            scalars_len > 0,
        );
        if self.scratch.has_nested_pipeline
            && let Some(ref pipe_json) = self.scratch.nested_pipeline_json
        {
            let mount = runtime.mount_for(resource);
            let frame = decode_detections_json(pipe_json, effective_ts, mount);
            runtime.route_pipeline_frame(endpoint, resource, &frame);
        }
    }

    /// Decode and route a binary `lemnos.<dev>.values` field sample.
    #[allow(clippy::too_many_arguments)]
    pub fn ingest_lemnos_field(
        &mut self,
        endpoint: &str,
        resource: &str,
        field_name: &str,
        field_ty: FieldType,
        payload: &[u8],
        ts_ns: u64,
        runtime: &Runtime,
    ) {
        if field_ty == FieldType::Float {
            if let Some(bytes) = payload.get(..8).and_then(|s| <[u8; 8]>::try_from(s).ok()) {
                let f = f64::from_le_bytes(bytes);
                runtime.route_lemnos_f64(endpoint, resource, field_name, f, ts_ns);
            }
            return;
        }
        if let Some(val) = decode_orion_field(field_ty, payload) {
            runtime.route_lemnos_field(endpoint, resource, field_name, val, ts_ns);
        }
    }

    fn finalize_and_route_pipeline(
        &mut self,
        endpoint: &str,
        resource: &str,
        raw_payload: &[u8],
        mount: Transform3d,
        runtime: &Runtime,
    ) {
        let s = &mut self.scratch;

        // 1. Merge per-tag poses from `"poses"` into `"detections"` (linear scan, zero alloc).
        if !s.tag_poses.is_empty() && !s.tags.is_empty() {
            let mount_pose = mount.to_pose3d();
            for det in &mut s.tags {
                if !det.has_pose
                    && let Some(&(_, cam_to_tag, amb)) =
                        s.tag_poses.iter().find(|&&(id, _, _)| id == det.id)
                {
                    det.camera_to_tag = cam_to_tag;
                    det.robot_to_tag = mount_pose.transform_by(Transform3d::new(
                        cam_to_tag.translation,
                        cam_to_tag.rotation,
                    ));
                    det.ambiguity = amb;
                    det.has_pose = true;
                }
            }
        }

        // 2. Finalize robot_pose defaults (timestamp_ns, avg_tag_dist_m, tag_count).
        if s.has_robot_pose {
            if s.robot_pose.timestamp_ns == 0 {
                s.robot_pose.timestamp_ns = s.timestamp_ns;
            }
            if s.robot_pose.avg_tag_dist_m == 0.0 && !s.tags.is_empty() {
                let mut sum = 0.0;
                let mut count = 0_u32;
                for t in &s.tags {
                    if t.has_pose {
                        sum += t.camera_to_tag.translation.norm();
                        count += 1;
                    }
                }
                if count > 0 {
                    s.robot_pose.avg_tag_dist_m = sum / f64::from(count);
                }
            }
            if s.robot_pose.tag_count == 0 {
                if !s.robot_pose.tag_ids.is_empty() {
                    s.robot_pose.tag_count = s.robot_pose.tag_ids.len() as u32;
                } else if !s.tags.is_empty() {
                    s.robot_pose.tag_count = s.tags.len() as u32;
                }
            }
        } else if let Some(ref map_val) = s.raw_map
            && let Some(map_pose) = map_val.get("pose")
            && let Some(est) = parse_pose_estimate_value(map_pose, s.timestamp_ns)
        {
            s.robot_pose = est;
            s.has_robot_pose = true;
        }

        // 3. Apply trigger port if present (`"port"` + `"value"`).
        let has_trigger = s.has_trigger_port && s.has_trigger_value;
        if has_trigger {
            let coerced =
                coerce_value_in_place(std::mem::take(&mut s.trigger_value), s.trigger_hint);
            if !s.has_robot_pose
                && let Value::Json(ref j) = coerced
                && let Some(est) = parse_pose_estimate_value(j, s.timestamp_ns)
            {
                s.robot_pose = est;
                s.has_robot_pose = true;
            }
            if !s.has_detections
                && let Value::Json(ref j) = coerced
                && let Some(tags) = parse_tags_value(j, mount)
            {
                s.tags.clear();
                s.tags.extend_from_slice(&tags);
                s.has_detections = true;
            }
            // Mark any summary port with the same name as duplicate so we don't emit twice.
            let trig_name_bytes = s.trigger_port.as_bytes();
            for p in &mut s.ports[..s.ports_len] {
                if p.name.as_bytes() == trig_name_bytes {
                    p.name.clear();
                } else {
                    p.is_trigger = false;
                }
            }
            let ts = s.timestamp_ns;
            let hint = s.trigger_hint;
            let name_len = s.trigger_port.len();
            if s.ports_len == s.ports.len() {
                s.ports.push(ScratchPort::new());
            }
            let slot = &mut s.ports[s.ports_len];
            slot.name.clear();
            slot.name.push_str(&s.trigger_port[..name_len]);
            slot.value = coerced;
            slot.type_hint = hint;
            slot.timestamp_ns = ts;
            slot.is_trigger = true;
            s.ports_len += 1;
        }

        // Fix up summary port timestamps & trigger flags when JSON order put `"ports"` before `"timestamp_ns"`.
        for p in &mut s.ports[..s.ports_len] {
            if p.timestamp_ns == 0 {
                p.timestamp_ns = s.timestamp_ns;
            }
        }

        // Emit optional `map`/`depth` ports if present.
        if let Some(v) = s.raw_map.take() {
            let ts = s.timestamp_ns;
            s.push_port("map", Value::from_json(v), None, ts, true);
        }
        if let Some(v) = s.raw_depth.take() {
            let ts = s.timestamp_ns;
            s.push_port("depth", Value::from_json(v), None, ts, true);
        }

        let graph = s.has_graph.then_some(s.graph.as_str());
        let ts = s.timestamp_ns;
        let robot_pose = s.has_robot_pose.then_some(&s.robot_pose);
        let has_detections = s.has_detections;
        let tags = s.tags.as_slice();
        let ports = &s.ports[..s.ports_len];

        // Lazily parse raw JSON ONLY if a caller explicitly opened `output("detections")`
        // or `output("robot_pose")` (zero cost on the normal pose()/april_tags() hot path!).
        let mut lazy_raw: Option<serde_json::Value> = None;

        runtime.route_pipeline_borrowed(
            endpoint,
            resource,
            graph,
            ts,
            robot_pose,
            has_detections,
            tags,
            |state, state_mount, stale| {
                for p in ports {
                    if p.name.is_empty() {
                        continue;
                    }
                    state.publish_port_borrowed(
                        &p.name,
                        &p.value,
                        p.type_hint,
                        p.timestamp_ns,
                        p.is_trigger,
                        state_mount,
                        stale,
                    );
                }
                if has_detections {
                    state.record_port_type("detections", ValueType::Json);
                    if state.has_output_slot("detections") {
                        let raw = lazy_raw.get_or_insert_with(|| {
                            serde_json::from_slice(raw_payload).unwrap_or(serde_json::Value::Null)
                        });
                        if let Some(det_v) = raw.get("detections") {
                            let val = Value::from_json(det_v.clone());
                            state.publish_port_borrowed(
                                "detections",
                                &val,
                                Some(ValueType::Json),
                                ts,
                                true,
                                state_mount,
                                stale,
                            );
                        }
                    }
                }
                if robot_pose.is_some() {
                    state.record_port_type("robot_pose", ValueType::Json);
                    if state.has_output_slot("robot_pose") {
                        let raw = lazy_raw.get_or_insert_with(|| {
                            serde_json::from_slice(raw_payload).unwrap_or(serde_json::Value::Null)
                        });
                        if let Some(rp_v) = raw.get("robot_pose") {
                            let val = Value::from_json(rp_v.clone());
                            state.publish_port_borrowed(
                                "robot_pose",
                                &val,
                                Some(ValueType::Json),
                                ts,
                                true,
                                state_mount,
                                stale,
                            );
                        }
                    }
                }
            },
        );
    }
}

fn coerce_value_in_place(val: Value, hint: Option<ValueType>) -> Value {
    match (hint, val) {
        (Some(ValueType::Float), Value::Int(i)) => Value::Float(i as f64),
        (Some(ValueType::Int), Value::Float(f)) if f.is_finite() => Value::Int(f as i64),
        (_, v) => v,
    }
}

// ============================================================================
// Zero-DOM serde DeserializeSeed implementations
// ============================================================================

/// Zero-alloc key reader borrowing `&'de str` directly from unescaped JSON input bytes,
/// falling back to `Cow::Owned` only for JSON keys containing escape sequences.
struct BorrowedStr<'de>(Cow<'de, str>);

impl<'de> BorrowedStr<'de> {
    #[inline]
    fn as_str(&self) -> &str {
        &self.0
    }
}

impl<'de> de::Deserialize<'de> for BorrowedStr<'de> {
    fn deserialize<D: Deserializer<'de>>(deserializer: D) -> Result<Self, D::Error> {
        struct StrVis;
        impl<'de> Visitor<'de> for StrVis {
            type Value = BorrowedStr<'de>;
            fn expecting(&self, f: &mut fmt::Formatter<'_>) -> fmt::Result {
                f.write_str("a JSON string key")
            }
            fn visit_borrowed_str<E: de::Error>(self, v: &'de str) -> Result<Self::Value, E> {
                Ok(BorrowedStr(Cow::Borrowed(v)))
            }
            fn visit_str<E: de::Error>(self, v: &str) -> Result<Self::Value, E> {
                Ok(BorrowedStr(Cow::Owned(v.to_owned())))
            }
        }
        deserializer.deserialize_str(StrVis)
    }
}

/// Deserialize a JSON string into an existing `String` without allocating when capacity suffices.
struct ReuseStringSeed<'a>(&'a mut String);

impl<'de> DeserializeSeed<'de> for ReuseStringSeed<'_> {
    type Value = bool;
    fn deserialize<D: Deserializer<'de>>(self, deserializer: D) -> Result<bool, D::Error> {
        struct Vis<'a>(&'a mut String);
        impl<'de> Visitor<'de> for Vis<'_> {
            type Value = bool;
            fn expecting(&self, f: &mut fmt::Formatter<'_>) -> fmt::Result {
                f.write_str("optional string")
            }
            fn visit_str<E: de::Error>(self, v: &str) -> Result<bool, E> {
                self.0.clear();
                self.0.push_str(v);
                Ok(true)
            }
            fn visit_unit<E: de::Error>(self) -> Result<bool, E> {
                Ok(false)
            }
            fn visit_none<E: de::Error>(self) -> Result<bool, E> {
                Ok(false)
            }
        }
        deserializer.deserialize_any(Vis(self.0))
    }
}

/// Zero-alloc deserialize of a `Value` for primitive scalars (`Null`, `Bool`, `Int`, `Float`),
/// falling back to `String`/`FloatArray`/`Json` only for heap types.
struct FastValueSeed;

impl<'de> DeserializeSeed<'de> for FastValueSeed {
    type Value = Value;
    #[inline(never)]
    fn deserialize<D: Deserializer<'de>>(self, deserializer: D) -> Result<Value, D::Error> {
        struct Vis;
        impl<'de> Visitor<'de> for Vis {
            type Value = Value;
            fn expecting(&self, f: &mut fmt::Formatter<'_>) -> fmt::Result {
                f.write_str("any JSON value")
            }
            fn visit_unit<E: de::Error>(self) -> Result<Value, E> {
                Ok(Value::Null)
            }
            fn visit_bool<E: de::Error>(self, v: bool) -> Result<Value, E> {
                Ok(Value::Bool(v))
            }
            fn visit_i64<E: de::Error>(self, v: i64) -> Result<Value, E> {
                Ok(Value::Int(v))
            }
            fn visit_u64<E: de::Error>(self, v: u64) -> Result<Value, E> {
                if let Ok(i) = i64::try_from(v) {
                    Ok(Value::Int(i))
                } else {
                    Ok(Value::Float(v as f64))
                }
            }
            fn visit_f64<E: de::Error>(self, v: f64) -> Result<Value, E> {
                Ok(Value::Float(v))
            }
            fn visit_str<E: de::Error>(self, v: &str) -> Result<Value, E> {
                Ok(Value::String(v.to_owned()))
            }
            fn visit_string<E: de::Error>(self, v: String) -> Result<Value, E> {
                Ok(Value::String(v))
            }
            fn visit_seq<A: SeqAccess<'de>>(self, mut seq: A) -> Result<Value, A::Error> {
                let mut arr = Vec::with_capacity(seq.size_hint().unwrap_or(0));
                while let Some(v) = seq.next_element::<serde_json::Value>()? {
                    arr.push(v);
                }
                Ok(Value::from_json(serde_json::Value::Array(arr)))
            }
            fn visit_map<A: MapAccess<'de>>(self, mut map: A) -> Result<Value, A::Error> {
                let mut obj = serde_json::Map::new();
                while let Some((k, v)) = map.next_entry::<String, serde_json::Value>()? {
                    obj.insert(k, v);
                }
                Ok(Value::Json(serde_json::Value::Object(obj)))
            }
        }
        deserializer.deserialize_any(Vis)
    }
}

struct PipelinePacketSeed<'a> {
    scratch: &'a mut IngestScratch,
    mount: Transform3d,
    parse_detections: bool,
}

impl<'de> DeserializeSeed<'de> for PipelinePacketSeed<'_> {
    type Value = ();
    fn deserialize<D: Deserializer<'de>>(self, deserializer: D) -> Result<(), D::Error> {
        struct Vis<'a> {
            scratch: &'a mut IngestScratch,
            mount: Transform3d,
            parse_detections: bool,
        }
        impl<'de> Visitor<'de> for Vis<'_> {
            type Value = ();
            fn expecting(&self, f: &mut fmt::Formatter<'_>) -> fmt::Result {
                f.write_str("a HeliOS pipeline JSON object")
            }
            fn visit_map<A: MapAccess<'de>>(self, mut map: A) -> Result<(), A::Error> {
                while let Some(key) = map.next_key::<BorrowedStr<'de>>()? {
                    match key.as_str() {
                        "graph" | "pipeline" => {
                            if !self.scratch.has_graph {
                                self.scratch.has_graph =
                                    map.next_value_seed(ReuseStringSeed(&mut self.scratch.graph))?;
                            } else {
                                let _ = map.next_value::<IgnoredAny>()?;
                            }
                        }
                        "timestamp_ns" => {
                            if let Ok(Some(t)) = map.next_value::<Option<u64>>()
                                && t > 0
                            {
                                self.scratch.timestamp_ns = t;
                            }
                        }
                        "port" => {
                            self.scratch.has_trigger_port = map
                                .next_value_seed(ReuseStringSeed(&mut self.scratch.trigger_port))?;
                        }
                        "type" => {
                            let hint = map.next_value_seed(TypeHintSeed)?;
                            self.scratch.trigger_hint = hint;
                        }
                        "value" => {
                            self.scratch.trigger_value = map.next_value_seed(FastValueSeed)?;
                            self.scratch.has_trigger_value = true;
                        }
                        "ports" | "outputs" => {
                            map.next_value_seed(PortsMapSeed {
                                scratch: self.scratch,
                            })?;
                        }
                        "detections" if self.parse_detections => {
                            self.scratch.has_detections = true;
                            map.next_value_seed(DetectionsSeqSeed {
                                tags: &mut self.scratch.tags,
                                mount: self.mount,
                            })?;
                        }
                        "poses" if self.parse_detections => {
                            map.next_value_seed(TagPosesSeqSeed {
                                poses: &mut self.scratch.tag_poses,
                            })?;
                        }
                        "robot_pose" if self.parse_detections => {
                            let ok = map.next_value_seed(PoseEstimateSeed {
                                dst: &mut self.scratch.robot_pose,
                            })?;
                            if ok {
                                self.scratch.has_robot_pose = true;
                            }
                        }
                        "rate_hz" | "sequence" | "tracked" | "family" if self.parse_detections => {
                            let val = map.next_value_seed(FastValueSeed)?;
                            if !val.is_null() {
                                let ts = self.scratch.timestamp_ns;
                                self.scratch.push_port(key.as_str(), val, None, ts, true);
                            }
                        }
                        "map" if self.parse_detections => {
                            let v = map.next_value::<serde_json::Value>()?;
                            if !v.is_null() {
                                self.scratch.raw_map = Some(v);
                            }
                        }
                        "depth" if self.parse_detections => {
                            let v = map.next_value::<serde_json::Value>()?;
                            if !v.is_null() {
                                self.scratch.raw_depth = Some(v);
                            }
                        }
                        _ => {
                            let _ = map.next_value::<IgnoredAny>()?;
                        }
                    }
                }
                Ok(())
            }
        }
        deserializer.deserialize_map(Vis {
            scratch: self.scratch,
            mount: self.mount,
            parse_detections: self.parse_detections,
        })
    }
}

struct TypeHintSeed;

impl<'de> DeserializeSeed<'de> for TypeHintSeed {
    type Value = Option<ValueType>;
    fn deserialize<D: Deserializer<'de>>(
        self,
        deserializer: D,
    ) -> Result<Option<ValueType>, D::Error> {
        struct Vis;
        impl<'de> Visitor<'de> for Vis {
            type Value = Option<ValueType>;
            fn expecting(&self, f: &mut fmt::Formatter<'_>) -> fmt::Result {
                f.write_str("optional type string")
            }
            fn visit_str<E: de::Error>(self, v: &str) -> Result<Option<ValueType>, E> {
                Ok(parse_value_type_hint(v))
            }
            fn visit_unit<E: de::Error>(self) -> Result<Option<ValueType>, E> {
                Ok(None)
            }
            fn visit_none<E: de::Error>(self) -> Result<Option<ValueType>, E> {
                Ok(None)
            }
        }
        deserializer.deserialize_any(Vis)
    }
}

struct PortsMapSeed<'a> {
    scratch: &'a mut IngestScratch,
}

impl<'de> DeserializeSeed<'de> for PortsMapSeed<'_> {
    type Value = ();
    #[inline(never)]
    fn deserialize<D: Deserializer<'de>>(self, deserializer: D) -> Result<(), D::Error> {
        struct Vis<'a>(&'a mut IngestScratch);
        impl<'de> Visitor<'de> for Vis<'_> {
            type Value = ();
            fn expecting(&self, f: &mut fmt::Formatter<'_>) -> fmt::Result {
                f.write_str("ports map")
            }
            fn visit_map<A: MapAccess<'de>>(self, mut map: A) -> Result<(), A::Error> {
                while let Some(k) = map.next_key::<BorrowedStr<'de>>()? {
                    let k = k.as_str();
                    if self.0.has_trigger_port && self.0.trigger_port.as_str() == k {
                        let _ = map.next_value::<IgnoredAny>()?;
                        continue;
                    }
                    let (val, hint, ts) = map.next_value_seed(PortEntrySeed)?;
                    let eff_ts = if ts > 0 { ts } else { self.0.timestamp_ns };
                    let is_trig = !self.0.has_trigger_port;
                    self.0.push_port(k, val, hint, eff_ts, is_trig);
                }
                Ok(())
            }
            fn visit_unit<E: de::Error>(self) -> Result<(), E> {
                Ok(())
            }
        }
        deserializer.deserialize_any(Vis(self.scratch))
    }
}

/// Parses either a port envelope `{"type":..., "value":..., "timestamp_ns":...}`
/// OR a direct primitive/object JSON value without intermediate DOM allocation.
struct PortEntrySeed;

impl<'de> DeserializeSeed<'de> for PortEntrySeed {
    type Value = (Value, Option<ValueType>, u64);
    #[inline(never)]
    fn deserialize<D: Deserializer<'de>>(
        self,
        deserializer: D,
    ) -> Result<(Value, Option<ValueType>, u64), D::Error> {
        struct Vis;
        impl<'de> Visitor<'de> for Vis {
            type Value = (Value, Option<ValueType>, u64);
            fn expecting(&self, f: &mut fmt::Formatter<'_>) -> fmt::Result {
                f.write_str("port entry or value")
            }
            fn visit_unit<E: de::Error>(self) -> Result<Self::Value, E> {
                Ok((Value::Null, None, 0))
            }
            fn visit_bool<E: de::Error>(self, v: bool) -> Result<Self::Value, E> {
                Ok((Value::Bool(v), None, 0))
            }
            fn visit_i64<E: de::Error>(self, v: i64) -> Result<Self::Value, E> {
                Ok((Value::Int(v), None, 0))
            }
            fn visit_u64<E: de::Error>(self, v: u64) -> Result<Self::Value, E> {
                let val = if let Ok(i) = i64::try_from(v) {
                    Value::Int(i)
                } else {
                    Value::Float(v as f64)
                };
                Ok((val, None, 0))
            }
            fn visit_f64<E: de::Error>(self, v: f64) -> Result<Self::Value, E> {
                Ok((Value::Float(v), None, 0))
            }
            fn visit_str<E: de::Error>(self, v: &str) -> Result<Self::Value, E> {
                Ok((Value::String(v.to_owned()), None, 0))
            }
            fn visit_seq<A: SeqAccess<'de>>(self, mut seq: A) -> Result<Self::Value, A::Error> {
                let mut arr = Vec::with_capacity(seq.size_hint().unwrap_or(0));
                while let Some(v) = seq.next_element::<serde_json::Value>()? {
                    arr.push(v);
                }
                Ok((Value::from_json(serde_json::Value::Array(arr)), None, 0))
            }
            fn visit_map<A: MapAccess<'de>>(self, mut map: A) -> Result<Self::Value, A::Error> {
                let mut has_value = false;
                let mut is_envelope_meta = false;
                let mut env_value = Value::Null;
                let mut hint: Option<ValueType> = None;
                let mut ts: u64 = 0;
                let mut extra: Option<serde_json::Map<String, serde_json::Value>> = None;

                while let Some(k) = map.next_key::<BorrowedStr<'de>>()? {
                    let k = k.as_str();
                    match k {
                        "value" if extra.is_none() => {
                            env_value = map.next_value_seed(FastValueSeed)?;
                            has_value = true;
                        }
                        "type" if extra.is_none() => {
                            hint = map.next_value_seed(TypeHintSeed)?;
                            is_envelope_meta = true;
                        }
                        "timestamp_ns" if extra.is_none() => {
                            ts = map.next_value::<Option<u64>>()?.unwrap_or(0);
                            is_envelope_meta = true;
                        }
                        "at_ms" if extra.is_none() => {
                            let _ = map.next_value::<IgnoredAny>()?;
                            is_envelope_meta = true;
                        }
                        other => {
                            let obj = extra.get_or_insert_with(serde_json::Map::new);
                            if has_value {
                                obj.insert("value".to_owned(), env_value.as_json());
                                has_value = false;
                            }
                            let v = map.next_value::<serde_json::Value>()?;
                            obj.insert(other.to_owned(), v);
                        }
                    }
                }
                if let Some(obj) = extra {
                    return Ok((Value::Json(serde_json::Value::Object(obj)), None, 0));
                }
                if has_value && is_envelope_meta {
                    let coerced = coerce_value_in_place(env_value, hint);
                    Ok((coerced, hint, ts))
                } else {
                    let mut obj = serde_json::Map::new();
                    if has_value {
                        obj.insert("value".to_owned(), env_value.as_json());
                    }
                    Ok((Value::Json(serde_json::Value::Object(obj)), None, 0))
                }
            }
        }
        deserializer.deserialize_any(Vis)
    }
}

// ---- Geometry / Pose / Tag streaming seeds ----

fn read_f64_opt<'de, A: MapAccess<'de>>(map: &mut A) -> Result<Option<f64>, A::Error> {
    struct Vis;
    impl<'de> Visitor<'de> for Vis {
        type Value = Option<f64>;
        fn expecting(&self, f: &mut fmt::Formatter<'_>) -> fmt::Result {
            f.write_str("number or null")
        }
        fn visit_f64<E: de::Error>(self, v: f64) -> Result<Option<f64>, E> {
            Ok(Some(v))
        }
        fn visit_i64<E: de::Error>(self, v: i64) -> Result<Option<f64>, E> {
            Ok(Some(v as f64))
        }
        fn visit_u64<E: de::Error>(self, v: u64) -> Result<Option<f64>, E> {
            Ok(Some(v as f64))
        }
        fn visit_unit<E: de::Error>(self) -> Result<Option<f64>, E> {
            Ok(None)
        }
        fn visit_none<E: de::Error>(self) -> Result<Option<f64>, E> {
            Ok(None)
        }
    }
    struct Seed;
    impl<'de> DeserializeSeed<'de> for Seed {
        type Value = Option<f64>;
        fn deserialize<D: Deserializer<'de>>(
            self,
            deserializer: D,
        ) -> Result<Option<f64>, D::Error> {
            deserializer.deserialize_any(Vis)
        }
    }
    map.next_value_seed(Seed)
}

struct Vec3Seed;

impl<'de> DeserializeSeed<'de> for Vec3Seed {
    type Value = Option<Vec3>;
    #[inline(never)]
    fn deserialize<D: Deserializer<'de>>(self, deserializer: D) -> Result<Option<Vec3>, D::Error> {
        struct Vis;
        impl<'de> Visitor<'de> for Vis {
            type Value = Option<Vec3>;
            fn expecting(&self, f: &mut fmt::Formatter<'_>) -> fmt::Result {
                f.write_str("[x,y,z] or {x,y,z}")
            }
            fn visit_seq<A: SeqAccess<'de>>(self, mut seq: A) -> Result<Option<Vec3>, A::Error> {
                let x = seq.next_element::<f64>()?;
                let y = seq.next_element::<f64>()?;
                let z = seq.next_element::<f64>()?;
                while seq.next_element::<IgnoredAny>()?.is_some() {}
                Ok(match (x, y, z) {
                    (Some(x), Some(y), Some(z)) => Some(Vec3::new(x, y, z)),
                    _ => None,
                })
            }
            fn visit_map<A: MapAccess<'de>>(self, mut map: A) -> Result<Option<Vec3>, A::Error> {
                let (mut x, mut y, mut z) = (None, None, None);
                while let Some(k) = map.next_key::<BorrowedStr<'de>>()? {
                    let k = k.as_str();
                    match k {
                        "x" => x = read_f64_opt(&mut map)?,
                        "y" => y = read_f64_opt(&mut map)?,
                        "z" => z = read_f64_opt(&mut map)?,
                        _ => {
                            let _ = map.next_value::<IgnoredAny>()?;
                        }
                    }
                }
                Ok(match (x, y, z) {
                    (Some(x), Some(y), Some(z)) => Some(Vec3::new(x, y, z)),
                    _ => None,
                })
            }
            fn visit_unit<E: de::Error>(self) -> Result<Option<Vec3>, E> {
                Ok(None)
            }
        }
        deserializer.deserialize_any(Vis)
    }
}

struct QuatSeed;

impl<'de> DeserializeSeed<'de> for QuatSeed {
    type Value = Option<Quaternion>;
    #[inline(never)]
    fn deserialize<D: Deserializer<'de>>(
        self,
        deserializer: D,
    ) -> Result<Option<Quaternion>, D::Error> {
        struct Vis;
        impl<'de> Visitor<'de> for Vis {
            type Value = Option<Quaternion>;
            fn expecting(&self, f: &mut fmt::Formatter<'_>) -> fmt::Result {
                f.write_str("[w,x,y,z] or {w,x,y,z}")
            }
            fn visit_seq<A: SeqAccess<'de>>(
                self,
                mut seq: A,
            ) -> Result<Option<Quaternion>, A::Error> {
                let w = seq.next_element::<f64>()?;
                let x = seq.next_element::<f64>()?;
                let y = seq.next_element::<f64>()?;
                let z = seq.next_element::<f64>()?;
                while seq.next_element::<IgnoredAny>()?.is_some() {}
                Ok(match (w, x, y, z) {
                    (Some(w), Some(x), Some(y), Some(z)) => Some(Quaternion::new(w, x, y, z)),
                    _ => None,
                })
            }
            fn visit_map<A: MapAccess<'de>>(
                self,
                mut map: A,
            ) -> Result<Option<Quaternion>, A::Error> {
                let (mut w, mut x, mut y, mut z) = (None, None, None, None);
                while let Some(k) = map.next_key::<BorrowedStr<'de>>()? {
                    let k = k.as_str();
                    match k {
                        "w" => w = read_f64_opt(&mut map)?,
                        "x" => x = read_f64_opt(&mut map)?,
                        "y" => y = read_f64_opt(&mut map)?,
                        "z" => z = read_f64_opt(&mut map)?,
                        _ => {
                            let _ = map.next_value::<IgnoredAny>()?;
                        }
                    }
                }
                Ok(match (w, x, y, z) {
                    (Some(w), Some(x), Some(y), Some(z)) => Some(Quaternion::new(w, x, y, z)),
                    _ => None,
                })
            }
            fn visit_unit<E: de::Error>(self) -> Result<Option<Quaternion>, E> {
                Ok(None)
            }
        }
        deserializer.deserialize_any(Vis)
    }
}

struct Point2dSeed;

impl<'de> DeserializeSeed<'de> for Point2dSeed {
    type Value = Point2d;
    fn deserialize<D: Deserializer<'de>>(self, deserializer: D) -> Result<Point2d, D::Error> {
        struct Vis;
        impl<'de> Visitor<'de> for Vis {
            type Value = Point2d;
            fn expecting(&self, f: &mut fmt::Formatter<'_>) -> fmt::Result {
                f.write_str("[x,y] or {x,y}")
            }
            fn visit_seq<A: SeqAccess<'de>>(self, mut seq: A) -> Result<Point2d, A::Error> {
                let x = seq.next_element::<f64>()?.unwrap_or(0.0);
                let y = seq.next_element::<f64>()?.unwrap_or(0.0);
                while seq.next_element::<IgnoredAny>()?.is_some() {}
                Ok(Point2d::new(x, y))
            }
            fn visit_map<A: MapAccess<'de>>(self, mut map: A) -> Result<Point2d, A::Error> {
                let (mut x, mut y) = (0.0, 0.0);
                while let Some(k) = map.next_key::<BorrowedStr<'de>>()? {
                    let k = k.as_str();
                    match k {
                        "x" => x = read_f64_opt(&mut map)?.unwrap_or(0.0),
                        "y" => y = read_f64_opt(&mut map)?.unwrap_or(0.0),
                        _ => {
                            let _ = map.next_value::<IgnoredAny>()?;
                        }
                    }
                }
                Ok(Point2d::new(x, y))
            }
            fn visit_unit<E: de::Error>(self) -> Result<Point2d, E> {
                Ok(Point2d::default())
            }
        }
        deserializer.deserialize_any(Vis)
    }
}

struct CornersSeed;

impl<'de> DeserializeSeed<'de> for CornersSeed {
    type Value = ([Point2d; 4], bool);
    fn deserialize<D: Deserializer<'de>>(
        self,
        deserializer: D,
    ) -> Result<([Point2d; 4], bool), D::Error> {
        struct Vis;
        impl<'de> Visitor<'de> for Vis {
            type Value = ([Point2d; 4], bool);
            fn expecting(&self, f: &mut fmt::Formatter<'_>) -> fmt::Result {
                f.write_str("4 corner points")
            }
            fn visit_seq<A: SeqAccess<'de>>(
                self,
                mut seq: A,
            ) -> Result<([Point2d; 4], bool), A::Error> {
                let mut corners = [Point2d::default(); 4];
                let mut count = 0_usize;
                while let Some(pt) = seq.next_element_seed(Point2dSeed)? {
                    if count < 4 {
                        corners[count] = pt;
                    }
                    count += 1;
                }
                Ok((corners, count == 4))
            }
            fn visit_unit<E: de::Error>(self) -> Result<([Point2d; 4], bool), E> {
                Ok(([Point2d::default(); 4], false))
            }
        }
        deserializer.deserialize_any(Vis)
    }
}

struct Pose3dFields {
    translation: Option<Vec3>,
    flat_x: Option<f64>,
    flat_y: Option<f64>,
    flat_z: f64,
    quat: Option<Quaternion>,
    has_qw: bool,
    qw: f64,
    qx: f64,
    qy: f64,
    qz: f64,
    yaw: Option<f64>,
    roll: f64,
    pitch: f64,
}

impl Default for Pose3dFields {
    fn default() -> Self {
        Self {
            translation: None,
            flat_x: None,
            flat_y: None,
            flat_z: 0.0,
            quat: None,
            has_qw: false,
            qw: 1.0,
            qx: 0.0,
            qy: 0.0,
            qz: 0.0,
            yaw: None,
            roll: 0.0,
            pitch: 0.0,
        }
    }
}

impl Pose3dFields {
    fn feed<'de, A: MapAccess<'de>>(&mut self, k: &str, map: &mut A) -> Result<bool, A::Error> {
        match k {
            "translation" => self.translation = map.next_value_seed(Vec3Seed)?,
            "x" => self.flat_x = read_f64_opt(map)?,
            "y" => self.flat_y = read_f64_opt(map)?,
            "z" => self.flat_z = read_f64_opt(map)?.unwrap_or(0.0),
            "quat" | "rotation" => {
                if self.quat.is_none() {
                    self.quat = map.next_value_seed(QuatSeed)?;
                } else {
                    let _ = map.next_value::<IgnoredAny>()?;
                }
            }
            "qw" => {
                self.has_qw = true;
                self.qw = read_f64_opt(map)?.unwrap_or(1.0);
            }
            "qx" => self.qx = read_f64_opt(map)?.unwrap_or(0.0),
            "qy" => self.qy = read_f64_opt(map)?.unwrap_or(0.0),
            "qz" => self.qz = read_f64_opt(map)?.unwrap_or(0.0),
            "yaw_rad" | "yaw" => self.yaw = read_f64_opt(map)?,
            "roll_rad" | "roll" => self.roll = read_f64_opt(map)?.unwrap_or(0.0),
            "pitch_rad" | "pitch" => self.pitch = read_f64_opt(map)?.unwrap_or(0.0),
            _ => return Ok(false),
        }
        Ok(true)
    }

    fn build(self) -> Option<Pose3d> {
        let translation = if let Some(t) = self.translation {
            t
        } else if let (Some(x), Some(y)) = (self.flat_x, self.flat_y) {
            Vec3::new(x, y, self.flat_z)
        } else {
            return None;
        };
        let rotation = if let Some(q) = self.quat {
            q
        } else if self.has_qw {
            Quaternion::new(self.qw, self.qx, self.qy, self.qz)
        } else if let Some(yaw) = self.yaw {
            Quaternion::from_rpy(self.roll, self.pitch, yaw)
        } else {
            Quaternion::identity()
        };
        Some(Pose3d::new(translation, rotation.normalized()))
    }
}

struct Pose3dSeed;

impl<'de> DeserializeSeed<'de> for Pose3dSeed {
    type Value = Option<Pose3d>;
    fn deserialize<D: Deserializer<'de>>(
        self,
        deserializer: D,
    ) -> Result<Option<Pose3d>, D::Error> {
        struct Vis;
        impl<'de> Visitor<'de> for Vis {
            type Value = Option<Pose3d>;
            fn expecting(&self, f: &mut fmt::Formatter<'_>) -> fmt::Result {
                f.write_str("Pose3d object")
            }
            fn visit_map<A: MapAccess<'de>>(self, mut map: A) -> Result<Option<Pose3d>, A::Error> {
                let mut f = Pose3dFields::default();
                while let Some(k) = map.next_key::<BorrowedStr<'de>>()? {
                    let k = k.as_str();
                    if !f.feed(k, &mut map)? {
                        let _ = map.next_value::<IgnoredAny>()?;
                    }
                }
                Ok(f.build())
            }
            fn visit_unit<E: de::Error>(self) -> Result<Option<Pose3d>, E> {
                Ok(None)
            }
        }
        deserializer.deserialize_any(Vis)
    }
}

struct TagPosesSeqSeed<'a> {
    poses: &'a mut Vec<(i32, Pose3d, f64)>,
}

impl<'de> DeserializeSeed<'de> for TagPosesSeqSeed<'_> {
    type Value = ();
    #[inline(never)]
    fn deserialize<D: Deserializer<'de>>(self, deserializer: D) -> Result<(), D::Error> {
        struct ItemSeed;
        impl<'de> DeserializeSeed<'de> for ItemSeed {
            type Value = Option<(i32, Pose3d, f64)>;
            fn deserialize<D: Deserializer<'de>>(
                self,
                deserializer: D,
            ) -> Result<Self::Value, D::Error> {
                struct Vis;
                impl<'de> Visitor<'de> for Vis {
                    type Value = Option<(i32, Pose3d, f64)>;
                    fn expecting(&self, f: &mut fmt::Formatter<'_>) -> fmt::Result {
                        f.write_str("tag pose object")
                    }
                    fn visit_map<A: MapAccess<'de>>(
                        self,
                        mut map: A,
                    ) -> Result<Self::Value, A::Error> {
                        let mut id: Option<i64> = None;
                        let mut amb = 0.0;
                        let mut pf = Pose3dFields::default();
                        while let Some(k) = map.next_key::<BorrowedStr<'de>>()? {
                            let k = k.as_str();
                            match k {
                                "id" => id = map.next_value::<Option<i64>>()?,
                                "ambiguity" => amb = read_f64_opt(&mut map)?.unwrap_or(0.0),
                                other => {
                                    if !pf.feed(other, &mut map)? {
                                        let _ = map.next_value::<IgnoredAny>()?;
                                    }
                                }
                            }
                        }
                        Ok(id.and_then(|i| pf.build().map(|p| (i as i32, p, amb))))
                    }
                }
                deserializer.deserialize_map(Vis)
            }
        }

        struct Vis<'a>(&'a mut Vec<(i32, Pose3d, f64)>);
        impl<'de> Visitor<'de> for Vis<'_> {
            type Value = ();
            fn expecting(&self, f: &mut fmt::Formatter<'_>) -> fmt::Result {
                f.write_str("poses array")
            }
            fn visit_seq<A: SeqAccess<'de>>(self, mut seq: A) -> Result<(), A::Error> {
                while let Some(item) = seq.next_element_seed(ItemSeed)? {
                    if let Some(entry) = item {
                        self.0.push(entry);
                    }
                }
                Ok(())
            }
            fn visit_unit<E: de::Error>(self) -> Result<(), E> {
                Ok(())
            }
        }
        deserializer.deserialize_any(Vis(self.poses))
    }
}

struct DetectionsSeqSeed<'a> {
    tags: &'a mut Vec<TagDetection>,
    mount: Transform3d,
}

impl<'de> DeserializeSeed<'de> for DetectionsSeqSeed<'_> {
    type Value = ();
    #[inline(never)]
    fn deserialize<D: Deserializer<'de>>(self, deserializer: D) -> Result<(), D::Error> {
        struct TagSeed {
            mount: Transform3d,
        }
        impl<'de> DeserializeSeed<'de> for TagSeed {
            type Value = Option<TagDetection>;
            fn deserialize<D: Deserializer<'de>>(
                self,
                deserializer: D,
            ) -> Result<Option<TagDetection>, D::Error> {
                struct Vis(Transform3d);
                impl<'de> Visitor<'de> for Vis {
                    type Value = Option<TagDetection>;
                    fn expecting(&self, f: &mut fmt::Formatter<'_>) -> fmt::Result {
                        f.write_str("tag detection object")
                    }
                    fn visit_map<A: MapAccess<'de>>(
                        self,
                        mut map: A,
                    ) -> Result<Option<TagDetection>, A::Error> {
                        let mut id: Option<i64> = None;
                        let mut decision_margin = 0.0;
                        let mut hamming = 0_u8;
                        let mut ambiguity = 0.0;
                        let mut corners = [Point2d::default(); 4];
                        let mut has_corners = false;
                        let mut center: Option<Point2d> = None;
                        let mut c2t: Option<Pose3d> = None;
                        let mut r2t: Option<Pose3d> = None;
                        let mut pf = Pose3dFields::default();

                        while let Some(k) = map.next_key::<BorrowedStr<'de>>()? {
                            let k = k.as_str();
                            match k {
                                "id" => id = map.next_value::<Option<i64>>()?,
                                "decision_margin" => {
                                    decision_margin = read_f64_opt(&mut map)?.unwrap_or(0.0);
                                }
                                "hamming" => {
                                    hamming = map.next_value::<Option<u64>>()?.unwrap_or(0) as u8;
                                }
                                "ambiguity" => ambiguity = read_f64_opt(&mut map)?.unwrap_or(0.0),
                                "corners" => {
                                    let (c, ok) = map.next_value_seed(CornersSeed)?;
                                    corners = c;
                                    has_corners = ok;
                                }
                                "center" => center = Some(map.next_value_seed(Point2dSeed)?),
                                "camera_to_tag" => c2t = map.next_value_seed(Pose3dSeed)?,
                                "robot_to_tag" => r2t = map.next_value_seed(Pose3dSeed)?,
                                other => {
                                    if !pf.feed(other, &mut map)? {
                                        let _ = map.next_value::<IgnoredAny>()?;
                                    }
                                }
                            }
                        }

                        let Some(id) = id else {
                            return Ok(None);
                        };
                        let id = id as i32;
                        let center = if let Some(c) = center {
                            c
                        } else if has_corners {
                            Point2d::new(
                                (corners[0].x + corners[1].x + corners[2].x + corners[3].x) * 0.25,
                                (corners[0].y + corners[1].y + corners[2].y + corners[3].y) * 0.25,
                            )
                        } else {
                            Point2d::default()
                        };

                        let (camera_to_tag, robot_to_tag, has_pose) = if let Some(c) = c2t {
                            let r = r2t.unwrap_or_else(|| {
                                self.0
                                    .to_pose3d()
                                    .transform_by(Transform3d::new(c.translation, c.rotation))
                            });
                            (c, r, true)
                        } else if let Some(p) = pf.build() {
                            let r = self
                                .0
                                .to_pose3d()
                                .transform_by(Transform3d::new(p.translation, p.rotation));
                            (p, r, true)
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
                        .pipe(Ok)
                    }
                }
                deserializer.deserialize_map(Vis(self.mount))
            }
        }

        struct Vis<'a> {
            tags: &'a mut Vec<TagDetection>,
            mount: Transform3d,
        }
        impl<'de> Visitor<'de> for Vis<'_> {
            type Value = ();
            fn expecting(&self, f: &mut fmt::Formatter<'_>) -> fmt::Result {
                f.write_str("detections array")
            }
            fn visit_seq<A: SeqAccess<'de>>(self, mut seq: A) -> Result<(), A::Error> {
                while let Some(item) = seq.next_element_seed(TagSeed { mount: self.mount })? {
                    if let Some(det) = item {
                        self.tags.push(det);
                    }
                }
                Ok(())
            }
            fn visit_unit<E: de::Error>(self) -> Result<(), E> {
                Ok(())
            }
        }
        deserializer.deserialize_any(Vis {
            tags: self.tags,
            mount: self.mount,
        })
    }
}

trait PipeExt: Sized {
    #[inline]
    fn pipe<R>(self, f: impl FnOnce(Self) -> R) -> R {
        f(self)
    }
}
impl<T> PipeExt for T {}

struct IntVecSeed<'a>(&'a mut Vec<i32>);

impl<'de> DeserializeSeed<'de> for IntVecSeed<'_> {
    type Value = ();
    fn deserialize<D: Deserializer<'de>>(self, deserializer: D) -> Result<(), D::Error> {
        struct Vis<'a>(&'a mut Vec<i32>);
        impl<'de> Visitor<'de> for Vis<'_> {
            type Value = ();
            fn expecting(&self, f: &mut fmt::Formatter<'_>) -> fmt::Result {
                f.write_str("array of tag IDs")
            }
            fn visit_seq<A: SeqAccess<'de>>(self, mut seq: A) -> Result<(), A::Error> {
                self.0.clear();
                while let Some(v) = seq.next_element::<Option<i64>>()? {
                    if let Some(id) = v {
                        self.0.push(id as i32);
                    }
                }
                Ok(())
            }
            fn visit_unit<E: de::Error>(self) -> Result<(), E> {
                Ok(())
            }
        }
        deserializer.deserialize_any(Vis(self.0))
    }
}

struct StdDevsSeed;

impl<'de> DeserializeSeed<'de> for StdDevsSeed {
    type Value = [f64; 6];
    fn deserialize<D: Deserializer<'de>>(self, deserializer: D) -> Result<[f64; 6], D::Error> {
        struct Vis;
        impl<'de> Visitor<'de> for Vis {
            type Value = [f64; 6];
            fn expecting(&self, f: &mut fmt::Formatter<'_>) -> fmt::Result {
                f.write_str("std_devs array")
            }
            fn visit_seq<A: SeqAccess<'de>>(self, mut seq: A) -> Result<[f64; 6], A::Error> {
                let mut out = [0.0; 6];
                let mut i = 0;
                while let Some(v) = seq.next_element::<Option<f64>>()? {
                    if i < 6
                        && let Some(f) = v
                    {
                        out[i] = f;
                    }
                    i += 1;
                }
                Ok(out)
            }
            fn visit_unit<E: de::Error>(self) -> Result<[f64; 6], E> {
                Ok([0.0; 6])
            }
        }
        deserializer.deserialize_any(Vis)
    }
}

struct PoseEstimateSeed<'a> {
    dst: &'a mut PoseEstimate,
}

impl<'de> DeserializeSeed<'de> for PoseEstimateSeed<'_> {
    type Value = bool;
    #[inline(never)]
    fn deserialize<D: Deserializer<'de>>(self, deserializer: D) -> Result<bool, D::Error> {
        struct Vis<'a>(&'a mut PoseEstimate);
        impl<'de> Visitor<'de> for Vis<'_> {
            type Value = bool;
            fn expecting(&self, f: &mut fmt::Formatter<'_>) -> fmt::Result {
                f.write_str("robot_pose object")
            }
            fn visit_map<A: MapAccess<'de>>(self, mut map: A) -> Result<bool, A::Error> {
                let mut valid = true;
                let mut inner_pose: Option<Pose3d> = None;
                let mut pf = Pose3dFields::default();
                let mut has_latency_s = false;

                while let Some(k) = map.next_key::<BorrowedStr<'de>>()? {
                    let k = k.as_str();
                    match k {
                        "valid" => valid = map.next_value::<Option<bool>>()?.unwrap_or(true),
                        "pose" => inner_pose = map.next_value_seed(Pose3dSeed)?,
                        "timestamp_ns" => {
                            if let Some(t) = map.next_value::<Option<u64>>()?
                                && t > 0
                            {
                                self.0.timestamp_ns = t;
                            }
                        }
                        "inlier_ids" | "tag_ids" => {
                            map.next_value_seed(IntVecSeed(&mut self.0.tag_ids))?;
                        }
                        "inlier_tags" | "tag_count" => {
                            if let Some(c) = map.next_value::<Option<u64>>()? {
                                self.0.tag_count = c as u32;
                            }
                        }
                        "ambiguity" => {
                            self.0.ambiguity = read_f64_opt(&mut map)?.unwrap_or(0.0);
                        }
                        "latency_s" => {
                            if let Some(v) = read_f64_opt(&mut map)? {
                                self.0.latency_s = v;
                                has_latency_s = true;
                            }
                        }
                        "latency_ms" => {
                            if let Some(ms) = read_f64_opt(&mut map)?
                                && !has_latency_s
                            {
                                self.0.latency_s = ms * 1e-3;
                            }
                        }
                        "avg_tag_dist_m" => {
                            self.0.avg_tag_dist_m = read_f64_opt(&mut map)?.unwrap_or(0.0);
                        }
                        "avg_tag_area" => {
                            self.0.avg_tag_area = read_f64_opt(&mut map)?.unwrap_or(0.0);
                        }
                        "std_devs" => {
                            self.0.std_devs = map.next_value_seed(StdDevsSeed)?;
                        }
                        other => {
                            if !pf.feed(other, &mut map)? {
                                let _ = map.next_value::<IgnoredAny>()?;
                            }
                        }
                    }
                }
                if !valid {
                    return Ok(false);
                }
                let Some(pose) = inner_pose.or_else(|| pf.build()) else {
                    return Ok(false);
                };
                self.0.pose = pose;
                Ok(true)
            }
            fn visit_unit<E: de::Error>(self) -> Result<bool, E> {
                Ok(false)
            }
        }
        deserializer.deserialize_any(Vis(self.dst))
    }
}

// ---- board_fast streaming seed ----

struct BoardFastSeed<'a> {
    scratch: &'a mut IngestScratch,
}

impl<'de> DeserializeSeed<'de> for BoardFastSeed<'_> {
    type Value = ();
    fn deserialize<D: Deserializer<'de>>(self, deserializer: D) -> Result<(), D::Error> {
        struct Vis<'a>(&'a mut IngestScratch);
        impl<'de> Visitor<'de> for Vis<'_> {
            type Value = ();
            fn expecting(&self, f: &mut fmt::Formatter<'_>) -> fmt::Result {
                f.write_str("board_fast object")
            }
            fn visit_map<A: MapAccess<'de>>(self, mut map: A) -> Result<(), A::Error> {
                while let Some(k) = map.next_key::<BorrowedStr<'de>>()? {
                    let k = k.as_str();
                    match k {
                        "ts_ms" => {
                            self.0.ts_ms = map.next_value::<Option<u64>>()?.unwrap_or(0);
                        }
                        "imu" => {
                            let ok = map.next_value_seed(ImuSampleSeed(&mut self.0.imu))?;
                            self.0.has_imu = ok;
                        }
                        "scalars" => {
                            map.next_value_seed(ScalarsMapSeed(self.0))?;
                        }
                        "pipeline" => {
                            let v = map.next_value::<serde_json::Value>()?;
                            if v.is_object() {
                                self.0.has_nested_pipeline = true;
                                self.0.nested_pipeline_json = Some(v);
                            }
                        }
                        _ => {
                            let _ = map.next_value::<IgnoredAny>()?;
                        }
                    }
                }
                Ok(())
            }
        }
        deserializer.deserialize_map(Vis(self.scratch))
    }
}

struct ImuSampleSeed<'a>(&'a mut ImuSample);

impl<'de> DeserializeSeed<'de> for ImuSampleSeed<'_> {
    type Value = bool;
    #[inline(never)]
    fn deserialize<D: Deserializer<'de>>(self, deserializer: D) -> Result<bool, D::Error> {
        struct Vis<'a>(&'a mut ImuSample);
        impl<'de> Visitor<'de> for Vis<'_> {
            type Value = bool;
            fn expecting(&self, f: &mut fmt::Formatter<'_>) -> fmt::Result {
                f.write_str("imu object")
            }
            fn visit_map<A: MapAccess<'de>>(self, mut map: A) -> Result<bool, A::Error> {
                let mut any = false;
                let mut has_quat = false;
                let mut euler_deg: Option<Vec3> = None;
                while let Some(k) = map.next_key::<BorrowedStr<'de>>()? {
                    let k = k.as_str();
                    match k {
                        "quat" => {
                            if let Some(q) = map.next_value_seed(QuatSeed)? {
                                self.0.orientation = q.normalized();
                                let (r, p, y) = self.0.orientation.to_rpy();
                                self.0.roll_rad = r;
                                self.0.pitch_rad = p;
                                self.0.yaw_rad = y;
                                has_quat = true;
                                any = true;
                            }
                        }
                        "euler" => {
                            if let Some(e) = map.next_value_seed(Vec3Seed)? {
                                euler_deg = Some(e);
                                any = true;
                            }
                        }
                        "accel" => {
                            if let Some(a) = map.next_value_seed(Vec3Seed)? {
                                self.0.accel_mps2 = a;
                                any = true;
                            }
                        }
                        "gyro" => {
                            if let Some(g) = map.next_value_seed(Vec3Seed)? {
                                self.0.gyro_radps = g;
                                any = true;
                            }
                        }
                        "mag" => {
                            if let Some(m) = map.next_value_seed(Vec3Seed)? {
                                self.0.mag_ut = if m.norm() < 0.01 {
                                    Vec3::new(m.x * 1e6, m.y * 1e6, m.z * 1e6)
                                } else {
                                    m
                                };
                                any = true;
                            }
                        }
                        "rate_hz" => {
                            if let Some(r) = read_f64_opt(&mut map)? {
                                self.0.rate_hz = r;
                            }
                        }
                        _ => {
                            let _ = map.next_value::<IgnoredAny>()?;
                        }
                    }
                }
                if let Some(e) = euler_deg {
                    self.0.roll_rad = e.x.to_radians();
                    self.0.pitch_rad = e.y.to_radians();
                    self.0.yaw_rad = e.z.to_radians();
                    if !has_quat {
                        self.0.orientation =
                            Quaternion::from_rpy(self.0.roll_rad, self.0.pitch_rad, self.0.yaw_rad);
                    }
                }
                Ok(any)
            }
            fn visit_unit<E: de::Error>(self) -> Result<bool, E> {
                Ok(false)
            }
        }
        deserializer.deserialize_any(Vis(self.0))
    }
}

struct ScalarsMapSeed<'a>(&'a mut IngestScratch);

impl<'de> DeserializeSeed<'de> for ScalarsMapSeed<'_> {
    type Value = ();
    fn deserialize<D: Deserializer<'de>>(self, deserializer: D) -> Result<(), D::Error> {
        struct Vis<'a>(&'a mut IngestScratch);
        impl<'de> Visitor<'de> for Vis<'_> {
            type Value = ();
            fn expecting(&self, f: &mut fmt::Formatter<'_>) -> fmt::Result {
                f.write_str("scalars map")
            }
            fn visit_map<A: MapAccess<'de>>(self, mut map: A) -> Result<(), A::Error> {
                while let Some(k) = map.next_key::<BorrowedStr<'de>>()? {
                    let k = k.as_str();
                    if let Some(f) = read_f64_opt(&mut map)? {
                        self.0.push_scalar(k, f);
                    }
                }
                Ok(())
            }
            fn visit_unit<E: de::Error>(self) -> Result<(), E> {
                Ok(())
            }
        }
        deserializer.deserialize_any(Vis(self.0))
    }
}
