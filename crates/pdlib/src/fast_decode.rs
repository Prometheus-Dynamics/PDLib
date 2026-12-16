//! Zero-copy, zero-DOM streaming byte-slice JSON decoders with reusable scratch buffers
//! for `orion_worker` packet ingestion (`.detections`, `.outputs`, `.board_fast`, and Lemnos binary).
//!
//! Steady-state frame ingestion performs zero heap allocations and zero key-string copies
//! for pose estimates, AprilTag arrays, scalar/bool/int output ports, IMU samples, and
//! Lemnos telemetry scalars.

use crate::decode::{
    decode_detections_json, decode_orion_field, parse_pose_estimate_value, parse_tags_value,
    parse_value_type_hint, std_devs_from_left_covariance,
};
use crate::runtime::Runtime;
use crate::types::{
    ImuSample, Point2d, Pose3d, PoseEstimate, Quaternion, TagDetection, Transform3d, ValueType,
    Vec3,
};
use crate::value::Value;
use orion::topics::FieldType;
use std::borrow::Cow;

// ============================================================================
// Compact zero-copy JSON byte-slice cursor (100% safe Rust, zero allocations)
// ============================================================================

const POW10: [f64; 23] = [
    1e0, 1e1, 1e2, 1e3, 1e4, 1e5, 1e6, 1e7, 1e8, 1e9, 1e10, 1e11, 1e12, 1e13, 1e14, 1e15, 1e16,
    1e17, 1e18, 1e19, 1e20, 1e21, 1e22,
];

/// Zero-copy string reference into either the raw payload byte slice or an owned fallback index.
#[derive(Clone, Copy)]
enum KeyRef {
    Empty,
    Slice(usize, usize),
    Owned(usize),
}

impl KeyRef {
    #[inline]
    fn as_str<'a>(self, payload: &'a [u8], owned: &'a [String]) -> &'a str {
        match self {
            Self::Empty => "",
            Self::Slice(s, e) => std::str::from_utf8(&payload[s..e]).unwrap_or(""),
            Self::Owned(idx) => owned[idx].as_str(),
        }
    }

    #[inline]
    fn is_empty(self) -> bool {
        matches!(self, Self::Empty)
    }
}

struct JsonSlice<'a> {
    bytes: &'a [u8],
    pos: usize,
}

impl<'a> JsonSlice<'a> {
    #[inline]
    fn new(bytes: &'a [u8]) -> Self {
        Self { bytes, pos: 0 }
    }

    #[inline(always)]
    fn skip_ws(&mut self) {
        let b = self.bytes;
        let mut p = self.pos;
        while p < b.len() && b[p] <= b' ' {
            p += 1;
        }
        self.pos = p;
    }

    #[inline(always)]
    fn peek(&mut self) -> Option<u8> {
        self.skip_ws();
        self.bytes.get(self.pos).copied()
    }

    #[inline(always)]
    fn expect_byte(&mut self, expected: u8) -> bool {
        self.skip_ws();
        if self.bytes.get(self.pos) == Some(&expected) {
            self.pos += 1;
            true
        } else {
            false
        }
    }

    /// Consume opening `{`.
    #[inline(always)]
    fn begin_object(&mut self) -> bool {
        self.expect_byte(b'{')
    }

    /// Consume next object key (and its trailing `:`). Returns `None` on `}` or malformed input.
    #[inline(always)]
    fn next_key_raw(&mut self, first: &mut bool) -> Result<Option<(usize, usize, bool)>, ()> {
        self.skip_ws();
        let b = *self.bytes.get(self.pos).ok_or(())?;
        if b == b'}' {
            self.pos += 1;
            return Ok(None);
        }
        if !*first {
            if b != b',' {
                return Err(());
            }
            self.pos += 1;
            self.skip_ws();
        }
        *first = false;
        let (s, e, escaped) = self.scan_string_span()?;
        if !self.expect_byte(b':') {
            return Err(());
        }
        Ok(Some((s, e, escaped)))
    }

    /// Scan a JSON string starting at `"`, returning `(content_start, content_end, has_escape)`.
    #[inline(always)]
    fn scan_string_span(&mut self) -> Result<(usize, usize, bool), ()> {
        self.skip_ws();
        let b = self.bytes;
        if b.get(self.pos) != Some(&b'"') {
            return Err(());
        }
        let start = self.pos + 1;
        let mut p = start;
        let mut escaped = false;
        while p < b.len() {
            let c = b[p];
            if c == b'"' {
                self.pos = p + 1;
                return Ok((start, p, escaped));
            }
            if c == b'\\' {
                escaped = true;
                p += 2;
                continue;
            }
            p += 1;
        }
        Err(())
    }

    /// Read a JSON string as `Cow<'a, str>` (zero-alloc borrow for unescaped strings).
    #[inline]
    fn read_str(&mut self) -> Result<Cow<'a, str>, ()> {
        let (s, e, escaped) = self.scan_string_span()?;
        if !escaped {
            let slice = std::str::from_utf8(&self.bytes[s..e]).map_err(|_| ())?;
            Ok(Cow::Borrowed(slice))
        } else {
            let raw = &self.bytes[s - 1..e + 1];
            let decoded: String = serde_json::from_slice(raw).map_err(|_| ())?;
            Ok(Cow::Owned(decoded))
        }
    }

    /// Read an object key as `Cow<'a, [u8]>` (fast path avoids UTF-8 validation on known ASCII keys).
    #[inline]
    fn resolve_key_bytes(&self, s: usize, e: usize, escaped: bool) -> Result<Cow<'a, [u8]>, ()> {
        if !escaped {
            Ok(Cow::Borrowed(&self.bytes[s..e]))
        } else {
            let raw = &self.bytes[s - 1..e + 1];
            let decoded: String = serde_json::from_slice(raw).map_err(|_| ())?;
            Ok(Cow::Owned(decoded.into_bytes()))
        }
    }

    /// Consume opening `[`.
    #[inline]
    fn begin_array(&mut self) -> bool {
        self.expect_byte(b'[')
    }

    /// Advance to next array element; returns `Ok(false)` when `]` is reached.
    #[inline(always)]
    fn next_elem(&mut self, first: &mut bool) -> Result<bool, ()> {
        self.skip_ws();
        let b = *self.bytes.get(self.pos).ok_or(())?;
        if b == b']' {
            self.pos += 1;
            return Ok(false);
        }
        if !*first {
            if b != b',' {
                return Err(());
            }
            self.pos += 1;
            self.skip_ws();
        }
        *first = false;
        Ok(true)
    }

    #[inline(always)]
    fn try_consume_null(&mut self) -> bool {
        self.skip_ws();
        if self.bytes.get(self.pos..self.pos + 4) == Some(b"null") {
            self.pos += 4;
            true
        } else {
            false
        }
    }

    /// Read optional `bool` (`null` -> `None`).
    #[inline]
    fn read_bool_opt(&mut self) -> Result<Option<bool>, ()> {
        self.skip_ws();
        if self.bytes.get(self.pos..self.pos + 4) == Some(b"true") {
            self.pos += 4;
            Ok(Some(true))
        } else if self.bytes.get(self.pos..self.pos + 5) == Some(b"false") {
            self.pos += 5;
            Ok(Some(false))
        } else if self.try_consume_null() {
            Ok(None)
        } else {
            self.skip_value()?;
            Ok(None)
        }
    }

    /// Read optional `u64` (`null` -> `None`).
    #[inline]
    fn read_u64_opt(&mut self) -> Result<Option<u64>, ()> {
        self.skip_ws();
        if self.try_consume_null() {
            return Ok(None);
        }
        let b = self.bytes;
        let mut p = self.pos;
        if p >= b.len() || !b[p].is_ascii_digit() {
            self.skip_value()?;
            return Ok(None);
        }
        let mut v: u64 = 0;
        let mut overflow = false;
        while p < b.len() && b[p].is_ascii_digit() {
            let d = u64::from(b[p] - b'0');
            if let Some(nv) = v.checked_mul(10).and_then(|x| x.checked_add(d)) {
                v = nv;
            } else {
                overflow = true;
            }
            p += 1;
        }
        // Handle trailing fractional or exponent (e.g. `123.0`) gracefully.
        if p < b.len() && matches!(b[p], b'.' | b'e' | b'E') {
            self.skip_value()?;
            return Ok(None);
        }
        self.pos = p;
        Ok((!overflow).then_some(v))
    }

    /// Read optional `i64` (`null` -> `None`).
    #[inline]
    fn read_i64_opt(&mut self) -> Result<Option<i64>, ()> {
        self.skip_ws();
        if self.try_consume_null() {
            return Ok(None);
        }
        let b = self.bytes;
        let mut p = self.pos;
        let neg = if b.get(p) == Some(&b'-') {
            p += 1;
            true
        } else {
            false
        };
        if p >= b.len() || !b[p].is_ascii_digit() {
            self.skip_value()?;
            return Ok(None);
        }
        let mut v: u64 = 0;
        let mut overflow = false;
        while p < b.len() && b[p].is_ascii_digit() {
            let d = u64::from(b[p] - b'0');
            if let Some(nv) = v.checked_mul(10).and_then(|x| x.checked_add(d)) {
                v = nv;
            } else {
                overflow = true;
            }
            p += 1;
        }
        if p < b.len() && matches!(b[p], b'.' | b'e' | b'E') {
            self.skip_value()?;
            return Ok(None);
        }
        self.pos = p;
        if overflow {
            return Ok(None);
        }
        if neg {
            if v == (i64::MAX as u64) + 1 {
                Ok(Some(i64::MIN))
            } else {
                Ok(i64::try_from(v).ok().map(|x| -x))
            }
        } else {
            Ok(i64::try_from(v).ok())
        }
    }

    /// Fast exact `f64` scanner (`null` -> `None`).
    /// Uses exact integer mantissa + `POW10` table for `<= 15` significant digits without
    /// scientific notation (bit-exact IEEE-754), falling back to `str::parse::<f64>()` otherwise.
    #[inline(always)]
    fn read_f64_opt(&mut self) -> Result<Option<f64>, ()> {
        self.skip_ws();
        let b = self.bytes;
        let start = self.pos;
        let mut p = start;
        let first = *b.get(p).ok_or(())?;
        if first == b'n' && b.get(p..p + 4) == Some(b"null") {
            self.pos = p + 4;
            return Ok(None);
        }
        let neg = if first == b'-' {
            p += 1;
            true
        } else {
            false
        };
        if p >= b.len() || !b[p].is_ascii_digit() {
            self.skip_value()?;
            return Ok(None);
        }

        let mut mantissa: u64 = 0;
        let mut sig_digits: u32 = 0;
        let mut frac_digits: usize = 0;
        while p < b.len() {
            let d = b[p].wrapping_sub(b'0');
            if d > 9 {
                break;
            }
            if mantissa != 0 || d != 0 {
                sig_digits += 1;
                if sig_digits <= 15 {
                    mantissa = mantissa * 10 + u64::from(d);
                }
            }
            p += 1;
        }
        if p < b.len() && b[p] == b'.' {
            p += 1;
            let frac_start = p;
            while p < b.len() {
                let d = b[p].wrapping_sub(b'0');
                if d > 9 {
                    break;
                }
                if mantissa != 0 || d != 0 {
                    sig_digits += 1;
                    if sig_digits <= 15 {
                        mantissa = mantissa * 10 + u64::from(d);
                    }
                }
                p += 1;
            }
            frac_digits = p - frac_start;
        }
        let has_exp = p < b.len() && matches!(b[p], b'e' | b'E');
        if !has_exp && sig_digits <= 15 && frac_digits < POW10.len() {
            self.pos = p;
            let mut val = mantissa as f64;
            if frac_digits > 0 {
                val /= POW10[frac_digits];
            }
            return Ok(Some(if neg { -val } else { val }));
        }

        // Exact fallback via std::str::parse::<f64> for exponents or >15 digits.
        if has_exp {
            p += 1;
            if p < b.len() && matches!(b[p], b'+' | b'-') {
                p += 1;
            }
            while p < b.len() && b[p].is_ascii_digit() {
                p += 1;
            }
        }
        self.pos = p;
        let text = std::str::from_utf8(&b[start..p]).map_err(|_| ())?;
        Ok(text.parse::<f64>().ok())
    }

    /// Read a dynamic `Value` with zero allocation for `Null`, `Bool`, `Int`, `Float`.
    fn read_fast_value(&mut self) -> Result<Value, ()> {
        let b = self.peek().ok_or(())?;
        match b {
            b'n' => {
                if self.try_consume_null() {
                    Ok(Value::Null)
                } else {
                    Err(())
                }
            }
            b't' | b'f' => Ok(Value::Bool(self.read_bool_opt()?.ok_or(())?)),
            b'"' => Ok(Value::String(self.read_str()?.into_owned())),
            b'{' | b'[' => {
                let raw = self.slice_value()?;
                let j: serde_json::Value = serde_json::from_slice(raw).map_err(|_| ())?;
                Ok(Value::from_json(j))
            }
            b'-' | b'0'..=b'9' => self.read_number_value(),
            _ => Err(()),
        }
    }

    /// Parse a JSON number into `Value::Int` (exact integer) or `Value::Float`.
    #[inline]
    fn read_number_value(&mut self) -> Result<Value, ()> {
        let start = self.pos;
        let b = self.bytes;
        let mut p = start;
        let neg = if b.get(p) == Some(&b'-') {
            p += 1;
            true
        } else {
            false
        };
        if p >= b.len() || !b[p].is_ascii_digit() {
            return Err(());
        }
        let mut v: u64 = 0;
        let mut overflow = false;
        while p < b.len() && b[p].is_ascii_digit() {
            let d = u64::from(b[p] - b'0');
            if let Some(nv) = v.checked_mul(10).and_then(|x| x.checked_add(d)) {
                v = nv;
            } else {
                overflow = true;
            }
            p += 1;
        }
        if p >= b.len() || !matches!(b[p], b'.' | b'e' | b'E') {
            self.pos = p;
            if !overflow {
                if neg {
                    if v == (i64::MAX as u64) + 1 {
                        return Ok(Value::Int(i64::MIN));
                    }
                    if let Ok(i) = i64::try_from(v) {
                        return Ok(Value::Int(-i));
                    }
                } else if let Ok(i) = i64::try_from(v) {
                    return Ok(Value::Int(i));
                } else {
                    return Ok(Value::Float(v as f64));
                }
            }
            let text = std::str::from_utf8(&b[start..p]).map_err(|_| ())?;
            return Ok(Value::Float(text.parse::<f64>().map_err(|_| ())?));
        }
        // Rewind to `start` and parse as exact f64.
        self.pos = start;
        Ok(Value::Float(self.read_f64_opt()?.ok_or(())?))
    }

    /// Skip any JSON value without allocating.
    fn skip_value(&mut self) -> Result<(), ()> {
        let _ = self.slice_value()?;
        Ok(())
    }

    /// Return the exact raw byte slice of the next JSON value and advance past it.
    fn slice_value(&mut self) -> Result<&'a [u8], ()> {
        self.skip_ws();
        let b = self.bytes;
        let start = self.pos;
        let first = *b.get(start).ok_or(())?;
        match first {
            b'"' => {
                let _ = self.scan_string_span()?;
                Ok(&b[start..self.pos])
            }
            b'{' | b'[' => {
                let mut p = start + 1;
                let mut depth: u32 = 1;
                let mut in_str = false;
                while p < b.len() && depth > 0 {
                    let c = b[p];
                    if in_str {
                        if c == b'\\' {
                            p += 2;
                            continue;
                        }
                        if c == b'"' {
                            in_str = false;
                        }
                    } else {
                        match c {
                            b'"' => in_str = true,
                            b'{' | b'[' => depth += 1,
                            b'}' | b']' => depth -= 1,
                            _ => {}
                        }
                    }
                    p += 1;
                }
                if depth != 0 {
                    return Err(());
                }
                self.pos = p;
                Ok(&b[start..p])
            }
            _ => {
                let mut p = start + 1;
                while p < b.len() {
                    match b[p] {
                        b',' | b'}' | b']' | b' ' | b'\n' | b'\r' | b'\t' => break,
                        _ => p += 1,
                    }
                }
                self.pos = p;
                Ok(&b[start..p])
            }
        }
    }
}

// ============================================================================
// Reusable scratch state (zero-alloc steady state, zero key string copies)
// ============================================================================

struct ScratchPort {
    name: KeyRef,
    value: Value,
    type_hint: Option<ValueType>,
    timestamp_ns: u64,
    is_trigger: bool,
}

impl ScratchPort {
    fn new() -> Self {
        Self {
            name: KeyRef::Empty,
            value: Value::Null,
            type_hint: None,
            timestamp_ns: 0,
            is_trigger: false,
        }
    }
}

struct ScratchScalar {
    name: KeyRef,
    value: f64,
}

impl ScratchScalar {
    fn new() -> Self {
        Self {
            name: KeyRef::Empty,
            value: 0.0,
        }
    }
}

/// Reusable scratch state owned by [`PacketIngestor`] on each Orion worker thread.
pub struct IngestScratch {
    owned_strings: Vec<String>,
    owned_len: usize,
    graph: KeyRef,
    timestamp_ns: u64,
    capture_ns: u64,
    ready_ns: u64,
    frame_latency_s: f64,
    trigger_port: KeyRef,
    trigger_hint: Option<ValueType>,
    has_trigger_value: bool,
    trigger_value: Value,
    has_detections: bool,
    tags: Vec<TagDetection>,
    tag_poses: Vec<(i32, Pose3d, f64)>,
    has_robot_pose: bool,
    has_robot_pose_json: bool,
    robot_pose: PoseEstimate,
    ports: Vec<ScratchPort>,
    ports_len: usize,
    // Board fast state
    ts_ms: u64,
    has_imu: bool,
    imu: ImuSample,
    scalars: Vec<ScratchScalar>,
    scalars_len: usize,
    nested_pipeline_span: Option<(usize, usize)>,
    // Optional raw slices for `map`/`depth`/`ml`/`features` modality keys (zero-cost when absent)
    raw_map_span: Option<(usize, usize)>,
    raw_depth_span: Option<(usize, usize)>,
    raw_ml_span: Option<(usize, usize)>,
    raw_features_span: Option<(usize, usize)>,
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
            owned_strings: Vec::with_capacity(8),
            owned_len: 0,
            graph: KeyRef::Empty,
            timestamp_ns: 0,
            capture_ns: 0,
            ready_ns: 0,
            frame_latency_s: 0.0,
            trigger_port: KeyRef::Empty,
            trigger_hint: None,
            has_trigger_value: false,
            trigger_value: Value::Null,
            has_detections: false,
            tags: Vec::with_capacity(16),
            tag_poses: Vec::with_capacity(16),
            has_robot_pose: false,
            has_robot_pose_json: false,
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
            nested_pipeline_span: None,
            raw_map_span: None,
            raw_depth_span: None,
            raw_ml_span: None,
            raw_features_span: None,
        }
    }

    #[inline]
    fn intern_owned(&mut self, s: &str) -> KeyRef {
        if self.owned_len == self.owned_strings.len() {
            self.owned_strings.push(String::new());
        }
        let idx = self.owned_len;
        let buf = &mut self.owned_strings[idx];
        buf.clear();
        buf.push_str(s);
        self.owned_len += 1;
        KeyRef::Owned(idx)
    }

    #[inline]
    fn key_from_span(
        &mut self,
        payload: &[u8],
        s: usize,
        e: usize,
        escaped: bool,
    ) -> Result<KeyRef, ()> {
        if !escaped {
            // Validate UTF-8 once for borrowed key slice.
            let _ = std::str::from_utf8(&payload[s..e]).map_err(|_| ())?;
            Ok(KeyRef::Slice(s, e))
        } else {
            let decoded: String = serde_json::from_slice(&payload[s - 1..e + 1]).map_err(|_| ())?;
            Ok(self.intern_owned(&decoded))
        }
    }

    fn reset_pipeline(&mut self, sample_time_ns: u64) {
        self.owned_len = 0;
        self.graph = KeyRef::Empty;
        self.timestamp_ns = sample_time_ns;
        self.capture_ns = 0;
        self.ready_ns = 0;
        self.frame_latency_s = 0.0;
        self.trigger_port = KeyRef::Empty;
        self.trigger_hint = None;
        self.has_trigger_value = false;
        self.trigger_value = Value::Null;
        self.has_detections = false;
        self.tags.clear();
        self.tag_poses.clear();
        self.has_robot_pose = false;
        self.has_robot_pose_json = false;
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
        self.raw_map_span = None;
        self.raw_depth_span = None;
        self.raw_ml_span = None;
        self.raw_features_span = None;
    }

    fn reset_board_fast(&mut self) {
        self.owned_len = 0;
        self.ts_ms = 0;
        self.has_imu = false;
        self.imu = ImuSample::default();
        self.scalars_len = 0;
        self.nested_pipeline_span = None;
    }

    #[inline]
    fn push_port(
        &mut self,
        name: KeyRef,
        value: Value,
        type_hint: Option<ValueType>,
        timestamp_ns: u64,
        is_trigger: bool,
    ) {
        if self.ports_len == self.ports.len() {
            self.ports.push(ScratchPort::new());
        }
        let slot = &mut self.ports[self.ports_len];
        slot.name = name;
        slot.value = value;
        slot.type_hint = type_hint;
        slot.timestamp_ns = timestamp_ns;
        slot.is_trigger = is_trigger;
        self.ports_len += 1;
    }

    #[inline]
    fn push_scalar(&mut self, name: KeyRef, value: f64) {
        if self.scalars_len == self.scalars.len() {
            self.scalars.push(ScratchScalar::new());
        }
        let slot = &mut self.scalars[self.scalars_len];
        slot.name = name;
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

    /// Decode and route a `<resource>.detections` JSON payload (zero-copy byte-slice path).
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

        let mut cur = JsonSlice::new(payload);
        if parse_pipeline_object(&mut cur, &mut self.scratch, mount, true).is_err() {
            return;
        }

        self.finalize_and_route_pipeline(endpoint, resource, payload, mount, runtime);
    }

    /// Decode and route a `<resource>.outputs` JSON payload (zero-copy byte-slice path).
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

        let mut cur = JsonSlice::new(payload);
        if parse_pipeline_object(&mut cur, &mut self.scratch, mount, false).is_err() {
            return;
        }

        self.finalize_and_route_pipeline(endpoint, resource, payload, mount, runtime);
    }

    /// Decode and route a `<resource>.board_fast` JSON payload (zero-copy byte-slice path).
    pub fn ingest_board_fast(
        &mut self,
        endpoint: &str,
        resource: &str,
        payload: &[u8],
        ts_ns: u64,
        runtime: &Runtime,
    ) {
        self.scratch.reset_board_fast();
        let mut cur = JsonSlice::new(payload);
        if parse_board_fast_object(&mut cur, &mut self.scratch).is_err() {
            return;
        }

        let effective_ts = if ts_ns > 0 {
            ts_ns
        } else {
            self.scratch.ts_ms.saturating_mul(1_000_000)
        };
        let imu_opt = self.scratch.has_imu.then_some(self.scratch.imu);
        let scalars_len = self.scratch.scalars_len;
        let owned = &self.scratch.owned_strings;
        runtime.route_board_fast_borrowed(
            endpoint,
            resource,
            effective_ts,
            imu_opt,
            self.scratch.scalars[..scalars_len]
                .iter()
                .map(|s| (s.name.as_str(payload, owned), s.value)),
            scalars_len > 0,
        );
        if let Some((start, end)) = self.scratch.nested_pipeline_span
            && let Ok(pipe_json) = serde_json::from_slice::<serde_json::Value>(&payload[start..end])
            && pipe_json.is_object()
        {
            let mount = runtime.mount_for(resource);
            let frame = decode_detections_json(&pipe_json, effective_ts, mount);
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

        // 2. Finalize robot_pose defaults (timestamp_ns, latency_s, avg_tag_dist_m, tag_count).
        let frame_latency_s = if s.frame_latency_s > 0.0 {
            s.frame_latency_s
        } else {
            let cap = if s.capture_ns > 0 {
                s.capture_ns
            } else {
                s.timestamp_ns
            };
            if s.ready_ns > cap && cap > 0 {
                (s.ready_ns - cap) as f64 * 1e-9
            } else {
                0.0
            }
        };

        let raw_map: Option<serde_json::Value> = s.raw_map_span.take().and_then(|(a, b)| {
            serde_json::from_slice::<serde_json::Value>(&raw_payload[a..b])
                .ok()
                .filter(|v| !v.is_null())
        });

        if s.has_robot_pose {
            if s.robot_pose.timestamp_ns == 0 {
                s.robot_pose.timestamp_ns = s.timestamp_ns;
            }
            if s.robot_pose.latency_s == 0.0 && frame_latency_s > 0.0 {
                s.robot_pose.latency_s = frame_latency_s;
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
        } else if let Some(ref map_val) = raw_map
            && let Some(map_pose) = map_val.get("pose")
            && let Some(mut est) = parse_pose_estimate_value(map_pose, s.timestamp_ns)
        {
            if est.latency_s == 0.0 && frame_latency_s > 0.0 {
                est.latency_s = frame_latency_s;
            }
            s.robot_pose = est;
            s.has_robot_pose = true;
        }

        // 3. Apply trigger port if present (`"port"` + `"value"`).
        if !s.trigger_port.is_empty() && s.has_trigger_value {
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
            let trig_key = s.trigger_port;
            let trig_str = trig_key.as_str(raw_payload, &s.owned_strings);
            let trig_bytes = trig_str.as_bytes();
            for p in &mut s.ports[..s.ports_len] {
                if p.name.as_str(raw_payload, &s.owned_strings).as_bytes() == trig_bytes {
                    p.name = KeyRef::Empty;
                } else {
                    p.is_trigger = false;
                }
            }
            let ts = s.timestamp_ns;
            let hint = s.trigger_hint;
            s.push_port(trig_key, coerced, hint, ts, true);
        }

        // Fix up summary port timestamps when JSON order put `"ports"` before `"timestamp_ns"`.
        for p in &mut s.ports[..s.ports_len] {
            if p.timestamp_ns == 0 {
                p.timestamp_ns = s.timestamp_ns;
            }
        }

        // Emit optional `map`/`depth`/`ml`/`features` ports if present.
        if let Some(v) = raw_map {
            let ts = s.timestamp_ns;
            let key = s.intern_owned("map");
            s.push_port(key, Value::from_json(v), None, ts, true);
        }
        if let Some((a, b)) = s.raw_depth_span.take()
            && let Ok(v) = serde_json::from_slice::<serde_json::Value>(&raw_payload[a..b])
            && !v.is_null()
        {
            let ts = s.timestamp_ns;
            let key = s.intern_owned("depth");
            s.push_port(key, Value::from_json(v), None, ts, true);
        }
        if let Some((a, b)) = s.raw_ml_span.take()
            && let Ok(v) = serde_json::from_slice::<serde_json::Value>(&raw_payload[a..b])
            && !v.is_null()
        {
            let ts = s.timestamp_ns;
            let key = s.intern_owned("ml");
            s.push_port(key, Value::from_json(v), None, ts, true);
        }
        if let Some((a, b)) = s.raw_features_span.take()
            && let Ok(v) = serde_json::from_slice::<serde_json::Value>(&raw_payload[a..b])
            && !v.is_null()
        {
            let ts = s.timestamp_ns;
            let key = s.intern_owned("features");
            s.push_port(key, Value::from_json(v), None, ts, true);
        }

        let owned = &s.owned_strings;
        let graph = (!s.graph.is_empty()).then(|| s.graph.as_str(raw_payload, owned));
        let ts = s.timestamp_ns;
        let robot_pose = s.has_robot_pose.then_some(&s.robot_pose);
        let has_robot_pose_json = s.has_robot_pose_json || s.has_robot_pose;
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
            |state, state_mount, stale, now| {
                for p in ports {
                    if p.name.is_empty() {
                        continue;
                    }
                    let pname = p.name.as_str(raw_payload, owned);
                    state.publish_port_borrowed_at(
                        pname,
                        &p.value,
                        p.type_hint,
                        p.timestamp_ns,
                        now,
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
                            state.publish_port_borrowed_at(
                                "detections",
                                &val,
                                Some(ValueType::Json),
                                ts,
                                now,
                                true,
                                state_mount,
                                stale,
                            );
                        }
                    }
                }
                if has_robot_pose_json {
                    state.record_port_type("robot_pose", ValueType::Json);
                    if state.has_output_slot("robot_pose") {
                        let raw = lazy_raw.get_or_insert_with(|| {
                            serde_json::from_slice(raw_payload).unwrap_or(serde_json::Value::Null)
                        });
                        if let Some(rp_v) = raw.get("robot_pose")
                            && !rp_v.is_null()
                        {
                            let val = Value::from_json(rp_v.clone());
                            state.publish_port_borrowed_at(
                                "robot_pose",
                                &val,
                                Some(ValueType::Json),
                                ts,
                                now,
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

#[inline]
fn coerce_value_in_place(val: Value, hint: Option<ValueType>) -> Value {
    match (hint, val) {
        (Some(ValueType::Float), Value::Int(i)) => Value::Float(i as f64),
        (Some(ValueType::Int), Value::Float(f)) if f.is_finite() => Value::Int(f as i64),
        (_, v) => v,
    }
}

// ============================================================================
// Direct zero-copy decoders for HeliOS JSON payloads
// ============================================================================

fn parse_pipeline_object(
    cur: &mut JsonSlice<'_>,
    scratch: &mut IngestScratch,
    mount: Transform3d,
    parse_detections: bool,
) -> Result<(), ()> {
    if !cur.begin_object() {
        return Err(());
    }
    let payload = cur.bytes;
    let mut first = true;
    while let Some((ks, ke, kesc)) = cur.next_key_raw(&mut first)? {
        let key_bytes = cur.resolve_key_bytes(ks, ke, kesc)?;
        match key_bytes.as_ref() {
            b"graph" | b"pipeline" => {
                if scratch.graph.is_empty() {
                    if cur.try_consume_null() {
                        // ignore null
                    } else {
                        let (vs, ve, vesc) = cur.scan_string_span()?;
                        scratch.graph = scratch.key_from_span(payload, vs, ve, vesc)?;
                    }
                } else {
                    cur.skip_value()?;
                }
            }
            b"timestamp_ns" => {
                if let Some(t) = cur.read_u64_opt()?
                    && t > 0
                {
                    scratch.timestamp_ns = t;
                }
            }
            b"capture_ns" if parse_detections => {
                if let Some(t) = cur.read_u64_opt()? {
                    scratch.capture_ns = t;
                }
            }
            b"ready_ns" if parse_detections => {
                if let Some(t) = cur.read_u64_opt()? {
                    scratch.ready_ns = t;
                }
            }
            b"latency_ms" if parse_detections => {
                if let Some(ms) = cur.read_f64_opt()?
                    && ms.is_finite()
                    && ms >= 0.0
                {
                    scratch.frame_latency_s = ms * 1e-3;
                    let ts = scratch.timestamp_ns;
                    let key = scratch.key_from_span(payload, ks, ke, kesc)?;
                    scratch.push_port(key, Value::Float(ms), None, ts, true);
                }
            }
            b"port" => {
                if !cur.try_consume_null() {
                    let (vs, ve, vesc) = cur.scan_string_span()?;
                    scratch.trigger_port = scratch.key_from_span(payload, vs, ve, vesc)?;
                }
            }
            b"type" => {
                if !cur.try_consume_null() {
                    if cur.peek() == Some(b'"') {
                        let s = cur.read_str()?;
                        scratch.trigger_hint = parse_value_type_hint(&s);
                    } else {
                        cur.skip_value()?;
                    }
                }
            }
            b"value" => {
                scratch.trigger_value = cur.read_fast_value()?;
                scratch.has_trigger_value = true;
            }
            b"ports" | b"outputs" => {
                parse_ports_map(cur, scratch)?;
            }
            b"detections" if parse_detections => {
                scratch.has_detections = true;
                parse_detections_seq(cur, &mut scratch.tags, mount)?;
            }
            b"poses" if parse_detections => {
                parse_tag_poses_seq(cur, &mut scratch.tag_poses)?;
            }
            b"robot_pose" if parse_detections => {
                let (valid, non_null) = parse_pose_estimate(cur, &mut scratch.robot_pose)?;
                if non_null {
                    scratch.has_robot_pose_json = true;
                }
                if valid {
                    scratch.has_robot_pose = true;
                }
            }
            b"rate_hz" | b"sequence" | b"tracked" | b"family" if parse_detections => {
                let val = cur.read_fast_value()?;
                if !val.is_null() {
                    let ts = scratch.timestamp_ns;
                    let key = scratch.key_from_span(payload, ks, ke, kesc)?;
                    scratch.push_port(key, val, None, ts, true);
                }
            }
            b"map" if parse_detections => {
                let raw = cur.slice_value()?;
                if raw != b"null" {
                    let off = raw.as_ptr() as usize - payload.as_ptr() as usize;
                    scratch.raw_map_span = Some((off, off + raw.len()));
                }
            }
            b"depth" if parse_detections => {
                let raw = cur.slice_value()?;
                if raw != b"null" {
                    let off = raw.as_ptr() as usize - payload.as_ptr() as usize;
                    scratch.raw_depth_span = Some((off, off + raw.len()));
                }
            }
            b"ml" if parse_detections => {
                let raw = cur.slice_value()?;
                if raw != b"null" {
                    let off = raw.as_ptr() as usize - payload.as_ptr() as usize;
                    scratch.raw_ml_span = Some((off, off + raw.len()));
                }
            }
            b"features" if parse_detections => {
                let raw = cur.slice_value()?;
                if raw != b"null" {
                    let off = raw.as_ptr() as usize - payload.as_ptr() as usize;
                    scratch.raw_features_span = Some((off, off + raw.len()));
                }
            }
            _ => {
                cur.skip_value()?;
            }
        }
    }
    Ok(())
}

fn parse_ports_map(cur: &mut JsonSlice<'_>, scratch: &mut IngestScratch) -> Result<(), ()> {
    if cur.try_consume_null() {
        return Ok(());
    }
    if !cur.begin_object() {
        cur.skip_value()?;
        return Ok(());
    }
    let payload = cur.bytes;
    let mut first = true;
    while let Some((ks, ke, kesc)) = cur.next_key_raw(&mut first)? {
        let key = scratch.key_from_span(payload, ks, ke, kesc)?;
        if !scratch.trigger_port.is_empty()
            && scratch
                .trigger_port
                .as_str(payload, &scratch.owned_strings)
                .as_bytes()
                == key.as_str(payload, &scratch.owned_strings).as_bytes()
        {
            cur.skip_value()?;
            continue;
        }
        let (val, hint, ts) = parse_port_entry(cur)?;
        let eff_ts = if ts > 0 { ts } else { scratch.timestamp_ns };
        let is_trig = scratch.trigger_port.is_empty();
        scratch.push_port(key, val, hint, eff_ts, is_trig);
    }
    Ok(())
}

fn parse_port_entry(cur: &mut JsonSlice<'_>) -> Result<(Value, Option<ValueType>, u64), ()> {
    let b = cur.peek().ok_or(())?;
    if b != b'{' {
        let val = cur.read_fast_value()?;
        return Ok((val, None, 0));
    }
    let obj_start = cur.pos;
    cur.pos += 1;
    let mut has_value = false;
    let mut is_envelope_meta = false;
    let mut env_value = Value::Null;
    let mut hint: Option<ValueType> = None;
    let mut ts: u64 = 0;
    let mut first = true;
    while let Some((ks, ke, kesc)) = cur.next_key_raw(&mut first)? {
        let key_bytes = cur.resolve_key_bytes(ks, ke, kesc)?;
        match key_bytes.as_ref() {
            b"value" => {
                env_value = cur.read_fast_value()?;
                has_value = true;
            }
            b"type" => {
                if !cur.try_consume_null() {
                    if cur.peek() == Some(b'"') {
                        let s = cur.read_str()?;
                        hint = parse_value_type_hint(&s);
                    } else {
                        cur.skip_value()?;
                    }
                }
                is_envelope_meta = true;
            }
            b"timestamp_ns" => {
                ts = cur.read_u64_opt()?.unwrap_or(0);
                is_envelope_meta = true;
            }
            b"at_ms" => {
                cur.skip_value()?;
                is_envelope_meta = true;
            }
            _ => {
                // Non-envelope arbitrary JSON object: rewind and parse raw object once.
                cur.pos = obj_start;
                let raw = cur.slice_value()?;
                let j: serde_json::Value = serde_json::from_slice(raw).map_err(|_| ())?;
                return Ok((Value::Json(j), None, 0));
            }
        }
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

#[inline]
fn parse_vec3(cur: &mut JsonSlice<'_>) -> Result<Option<Vec3>, ()> {
    let b = cur.peek().ok_or(())?;
    match b {
        b'[' => {
            cur.pos += 1;
            let mut first = true;
            let x = if cur.next_elem(&mut first)? {
                cur.read_f64_opt()?
            } else {
                return Ok(None);
            };
            let y = if cur.next_elem(&mut first)? {
                cur.read_f64_opt()?
            } else {
                return Ok(None);
            };
            let z = if cur.next_elem(&mut first)? {
                cur.read_f64_opt()?
            } else {
                return Ok(None);
            };
            while cur.next_elem(&mut first)? {
                cur.skip_value()?;
            }
            Ok(match (x, y, z) {
                (Some(x), Some(y), Some(z)) => Some(Vec3::new(x, y, z)),
                _ => None,
            })
        }
        b'{' => {
            cur.pos += 1;
            let (mut x, mut y, mut z) = (None, None, None);
            let mut first = true;
            while let Some((ks, ke, kesc)) = cur.next_key_raw(&mut first)? {
                match cur.resolve_key_bytes(ks, ke, kesc)?.as_ref() {
                    b"x" => x = cur.read_f64_opt()?,
                    b"y" => y = cur.read_f64_opt()?,
                    b"z" => z = cur.read_f64_opt()?,
                    _ => cur.skip_value()?,
                }
            }
            Ok(match (x, y, z) {
                (Some(x), Some(y), Some(z)) => Some(Vec3::new(x, y, z)),
                _ => None,
            })
        }
        _ => {
            cur.skip_value()?;
            Ok(None)
        }
    }
}

#[inline]
fn parse_quat(cur: &mut JsonSlice<'_>) -> Result<Option<Quaternion>, ()> {
    let b = cur.peek().ok_or(())?;
    match b {
        b'[' => {
            cur.pos += 1;
            let mut first = true;
            let w = if cur.next_elem(&mut first)? {
                cur.read_f64_opt()?
            } else {
                return Ok(None);
            };
            let x = if cur.next_elem(&mut first)? {
                cur.read_f64_opt()?
            } else {
                return Ok(None);
            };
            let y = if cur.next_elem(&mut first)? {
                cur.read_f64_opt()?
            } else {
                return Ok(None);
            };
            let z = if cur.next_elem(&mut first)? {
                cur.read_f64_opt()?
            } else {
                return Ok(None);
            };
            while cur.next_elem(&mut first)? {
                cur.skip_value()?;
            }
            Ok(match (w, x, y, z) {
                (Some(w), Some(x), Some(y), Some(z)) => Some(Quaternion::new(w, x, y, z)),
                _ => None,
            })
        }
        b'{' => {
            cur.pos += 1;
            let (mut w, mut x, mut y, mut z) = (None, None, None, None);
            let mut first = true;
            while let Some((ks, ke, kesc)) = cur.next_key_raw(&mut first)? {
                match cur.resolve_key_bytes(ks, ke, kesc)?.as_ref() {
                    b"w" => w = cur.read_f64_opt()?,
                    b"x" => x = cur.read_f64_opt()?,
                    b"y" => y = cur.read_f64_opt()?,
                    b"z" => z = cur.read_f64_opt()?,
                    _ => cur.skip_value()?,
                }
            }
            Ok(match (w, x, y, z) {
                (Some(w), Some(x), Some(y), Some(z)) => Some(Quaternion::new(w, x, y, z)),
                _ => None,
            })
        }
        _ => {
            cur.skip_value()?;
            Ok(None)
        }
    }
}

#[inline]
fn parse_point2d(cur: &mut JsonSlice<'_>) -> Result<Point2d, ()> {
    let b = cur.peek().ok_or(())?;
    match b {
        b'[' => {
            cur.pos += 1;
            let mut first = true;
            let x = if cur.next_elem(&mut first)? {
                cur.read_f64_opt()?.unwrap_or(0.0)
            } else {
                return Ok(Point2d::default());
            };
            let y = if cur.next_elem(&mut first)? {
                cur.read_f64_opt()?.unwrap_or(0.0)
            } else {
                return Ok(Point2d::new(x, 0.0));
            };
            while cur.next_elem(&mut first)? {
                cur.skip_value()?;
            }
            Ok(Point2d::new(x, y))
        }
        b'{' => {
            cur.pos += 1;
            let (mut x, mut y) = (0.0, 0.0);
            let mut first = true;
            while let Some((ks, ke, kesc)) = cur.next_key_raw(&mut first)? {
                match cur.resolve_key_bytes(ks, ke, kesc)?.as_ref() {
                    b"x" => x = cur.read_f64_opt()?.unwrap_or(0.0),
                    b"y" => y = cur.read_f64_opt()?.unwrap_or(0.0),
                    _ => cur.skip_value()?,
                }
            }
            Ok(Point2d::new(x, y))
        }
        _ => {
            cur.skip_value()?;
            Ok(Point2d::default())
        }
    }
}

#[inline]
fn parse_corners(cur: &mut JsonSlice<'_>) -> Result<([Point2d; 4], bool), ()> {
    if !cur.begin_array() {
        cur.skip_value()?;
        return Ok(([Point2d::default(); 4], false));
    }
    let mut corners = [Point2d::default(); 4];
    let mut count = 0_usize;
    let mut first = true;
    while cur.next_elem(&mut first)? {
        let pt = parse_point2d(cur)?;
        if count < 4 {
            corners[count] = pt;
        }
        count += 1;
    }
    Ok((corners, count == 4))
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
    #[inline]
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
    #[inline]
    fn feed(&mut self, key: &[u8], cur: &mut JsonSlice<'_>) -> Result<bool, ()> {
        match key {
            b"translation" => self.translation = parse_vec3(cur)?,
            b"x" => self.flat_x = cur.read_f64_opt()?,
            b"y" => self.flat_y = cur.read_f64_opt()?,
            b"z" => self.flat_z = cur.read_f64_opt()?.unwrap_or(0.0),
            b"quat" | b"rotation" => {
                if self.quat.is_none() {
                    self.quat = parse_quat(cur)?;
                } else {
                    cur.skip_value()?;
                }
            }
            b"qw" => {
                self.has_qw = true;
                self.qw = cur.read_f64_opt()?.unwrap_or(1.0);
            }
            b"qx" => self.qx = cur.read_f64_opt()?.unwrap_or(0.0),
            b"qy" => self.qy = cur.read_f64_opt()?.unwrap_or(0.0),
            b"qz" => self.qz = cur.read_f64_opt()?.unwrap_or(0.0),
            b"yaw_rad" | b"yaw" => self.yaw = cur.read_f64_opt()?,
            b"yaw_deg" => {
                if self.yaw.is_none() {
                    self.yaw = cur.read_f64_opt()?.map(f64::to_radians);
                } else {
                    cur.skip_value()?;
                }
            }
            b"roll_rad" | b"roll" => self.roll = cur.read_f64_opt()?.unwrap_or(0.0),
            b"roll_deg" => self.roll = cur.read_f64_opt()?.map_or(0.0, f64::to_radians),
            b"pitch_rad" | b"pitch" => self.pitch = cur.read_f64_opt()?.unwrap_or(0.0),
            b"pitch_deg" => self.pitch = cur.read_f64_opt()?.map_or(0.0, f64::to_radians),
            _ => return Ok(false),
        }
        Ok(true)
    }

    #[inline]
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

fn parse_pose3d(cur: &mut JsonSlice<'_>) -> Result<Option<Pose3d>, ()> {
    if !cur.begin_object() {
        cur.skip_value()?;
        return Ok(None);
    }
    let mut pf = Pose3dFields::default();
    let mut first = true;
    while let Some((ks, ke, kesc)) = cur.next_key_raw(&mut first)? {
        let kb = cur.resolve_key_bytes(ks, ke, kesc)?;
        if !pf.feed(kb.as_ref(), cur)? {
            cur.skip_value()?;
        }
    }
    Ok(pf.build())
}

fn parse_tag_poses_seq(
    cur: &mut JsonSlice<'_>,
    poses: &mut Vec<(i32, Pose3d, f64)>,
) -> Result<(), ()> {
    if !cur.begin_array() {
        cur.skip_value()?;
        return Ok(());
    }
    let mut first_elem = true;
    while cur.next_elem(&mut first_elem)? {
        if !cur.begin_object() {
            cur.skip_value()?;
            continue;
        }
        let mut id: Option<i64> = None;
        let mut amb = 0.0;
        let mut pf = Pose3dFields::default();
        let mut first_k = true;
        while let Some((ks, ke, kesc)) = cur.next_key_raw(&mut first_k)? {
            let kb = cur.resolve_key_bytes(ks, ke, kesc)?;
            match kb.as_ref() {
                b"id" => id = cur.read_i64_opt()?,
                b"ambiguity" => amb = cur.read_f64_opt()?.unwrap_or(0.0),
                other => {
                    if !pf.feed(other, cur)? {
                        cur.skip_value()?;
                    }
                }
            }
        }
        if let Some(i) = id
            && let Some(p) = pf.build()
        {
            poses.push((i as i32, p, amb));
        }
    }
    Ok(())
}

fn parse_detections_seq(
    cur: &mut JsonSlice<'_>,
    tags: &mut Vec<TagDetection>,
    mount: Transform3d,
) -> Result<(), ()> {
    if !cur.begin_array() {
        cur.skip_value()?;
        return Ok(());
    }
    let mount_pose = mount.to_pose3d();
    let mut first_elem = true;
    while cur.next_elem(&mut first_elem)? {
        if !cur.begin_object() {
            cur.skip_value()?;
            continue;
        }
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

        let mut first_k = true;
        while let Some((ks, ke, kesc)) = cur.next_key_raw(&mut first_k)? {
            let kb = cur.resolve_key_bytes(ks, ke, kesc)?;
            match kb.as_ref() {
                b"id" => id = cur.read_i64_opt()?,
                b"decision_margin" => decision_margin = cur.read_f64_opt()?.unwrap_or(0.0),
                b"hamming" => hamming = cur.read_u64_opt()?.unwrap_or(0) as u8,
                b"ambiguity" => ambiguity = cur.read_f64_opt()?.unwrap_or(0.0),
                b"corners" => {
                    let (c, ok) = parse_corners(cur)?;
                    corners = c;
                    has_corners = ok;
                }
                b"center" => center = Some(parse_point2d(cur)?),
                b"camera_to_tag" => c2t = parse_pose3d(cur)?,
                b"robot_to_tag" => r2t = parse_pose3d(cur)?,
                other => {
                    if !pf.feed(other, cur)? {
                        cur.skip_value()?;
                    }
                }
            }
        }

        let Some(id) = id else {
            continue;
        };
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
                mount_pose.transform_by(Transform3d::new(c.translation, c.rotation))
            });
            (c, r, true)
        } else if let Some(p) = pf.build() {
            let r = mount_pose.transform_by(Transform3d::new(p.translation, p.rotation));
            (p, r, true)
        } else {
            (Pose3d::identity(), Pose3d::identity(), false)
        };

        tags.push(TagDetection {
            id: id as i32,
            decision_margin,
            hamming,
            ambiguity,
            center,
            corners,
            camera_to_tag,
            robot_to_tag,
            has_pose,
        });
    }
    Ok(())
}

fn parse_int_vec(cur: &mut JsonSlice<'_>, dst: &mut Vec<i32>) -> Result<(), ()> {
    if !cur.begin_array() {
        cur.skip_value()?;
        return Ok(());
    }
    dst.clear();
    let mut first = true;
    while cur.next_elem(&mut first)? {
        if let Some(v) = cur.read_i64_opt()? {
            dst.push(v as i32);
        }
    }
    Ok(())
}

fn parse_std_devs(cur: &mut JsonSlice<'_>) -> Result<([f64; 6], bool), ()> {
    if !cur.begin_array() {
        cur.skip_value()?;
        return Ok(([0.0; 6], false));
    }
    let mut out = [0.0; 6];
    let mut i = 0;
    let mut any = false;
    let mut first = true;
    while cur.next_elem(&mut first)? {
        if let Some(f) = cur.read_f64_opt()?
            && i < 6
        {
            out[i] = f;
            any = true;
        }
        i += 1;
    }
    Ok((out, any))
}

fn parse_covariance(cur: &mut JsonSlice<'_>) -> Result<Option<[f64; 36]>, ()> {
    if !cur.begin_array() {
        cur.skip_value()?;
        return Ok(None);
    }
    let mut cov = [0.0_f64; 36];
    let mut count = 0_usize;
    let mut ok = true;
    let mut first = true;
    while cur.next_elem(&mut first)? {
        let v = cur.read_f64_opt()?;
        if count < 36 {
            match v.filter(|f| f.is_finite()) {
                Some(f) => cov[count] = f,
                None => ok = false,
            }
        } else {
            ok = false;
        }
        count += 1;
    }
    Ok((ok && count == 36).then_some(cov))
}

fn parse_pose_estimate(
    cur: &mut JsonSlice<'_>,
    dst: &mut PoseEstimate,
) -> Result<(bool, bool), ()> {
    if cur.try_consume_null() {
        return Ok((false, false));
    }
    if !cur.begin_object() {
        cur.skip_value()?;
        return Ok((false, false));
    }
    let mut valid = true;
    let mut inner_pose: Option<Pose3d> = None;
    let mut pf = Pose3dFields::default();
    let mut has_latency_s = false;
    let mut has_std_devs = false;
    let mut covariance: Option<[f64; 36]> = None;

    let mut first = true;
    while let Some((ks, ke, kesc)) = cur.next_key_raw(&mut first)? {
        let kb = cur.resolve_key_bytes(ks, ke, kesc)?;
        match kb.as_ref() {
            b"valid" => valid = cur.read_bool_opt()?.unwrap_or(true),
            b"pose" => inner_pose = parse_pose3d(cur)?,
            b"timestamp_ns" => {
                if let Some(t) = cur.read_u64_opt()?
                    && t > 0
                {
                    dst.timestamp_ns = t;
                }
            }
            b"inlier_ids" | b"tag_ids" => parse_int_vec(cur, &mut dst.tag_ids)?,
            b"inlier_tags" | b"tag_count" => {
                if let Some(c) = cur.read_u64_opt()? {
                    dst.tag_count = c as u32;
                }
            }
            b"ambiguity" => dst.ambiguity = cur.read_f64_opt()?.unwrap_or(0.0),
            b"latency_s" => {
                if let Some(v) = cur.read_f64_opt()? {
                    dst.latency_s = v;
                    has_latency_s = true;
                }
            }
            b"latency_ms" => {
                if let Some(ms) = cur.read_f64_opt()?
                    && !has_latency_s
                {
                    dst.latency_s = ms * 1e-3;
                }
            }
            b"avg_tag_dist_m" => dst.avg_tag_dist_m = cur.read_f64_opt()?.unwrap_or(0.0),
            b"avg_tag_area" => dst.avg_tag_area = cur.read_f64_opt()?.unwrap_or(0.0),
            b"std_devs" => {
                let (sd, any) = parse_std_devs(cur)?;
                dst.std_devs = sd;
                has_std_devs = any;
            }
            b"covariance" => covariance = parse_covariance(cur)?,
            other => {
                if !pf.feed(other, cur)? {
                    cur.skip_value()?;
                }
            }
        }
    }
    if !valid {
        return Ok((false, true));
    }
    let Some(pose) = inner_pose.or_else(|| pf.build()) else {
        return Ok((false, true));
    };
    if !has_std_devs && let Some(ref cov) = covariance {
        dst.std_devs = std_devs_from_left_covariance(cov, pose.translation);
    }
    dst.pose = pose;
    Ok((true, true))
}

// ---- board_fast zero-copy decoder ----

fn parse_board_fast_object(cur: &mut JsonSlice<'_>, scratch: &mut IngestScratch) -> Result<(), ()> {
    if !cur.begin_object() {
        return Err(());
    }
    let payload = cur.bytes;
    let mut first = true;
    while let Some((ks, ke, kesc)) = cur.next_key_raw(&mut first)? {
        let kb = cur.resolve_key_bytes(ks, ke, kesc)?;
        match kb.as_ref() {
            b"ts_ms" => scratch.ts_ms = cur.read_u64_opt()?.unwrap_or(0),
            b"imu" => scratch.has_imu = parse_imu_sample(cur, &mut scratch.imu)?,
            b"scalars" => parse_scalars_map(cur, scratch)?,
            b"pipeline" => {
                let raw = cur.slice_value()?;
                if raw.first() == Some(&b'{') {
                    let off = raw.as_ptr() as usize - payload.as_ptr() as usize;
                    scratch.nested_pipeline_span = Some((off, off + raw.len()));
                }
            }
            _ => cur.skip_value()?,
        }
    }
    Ok(())
}

fn parse_imu_sample(cur: &mut JsonSlice<'_>, dst: &mut ImuSample) -> Result<bool, ()> {
    if cur.try_consume_null() {
        return Ok(false);
    }
    if !cur.begin_object() {
        cur.skip_value()?;
        return Ok(false);
    }
    let mut any = false;
    let mut has_quat = false;
    let mut euler_deg: Option<Vec3> = None;
    let mut first = true;
    while let Some((ks, ke, kesc)) = cur.next_key_raw(&mut first)? {
        let kb = cur.resolve_key_bytes(ks, ke, kesc)?;
        match kb.as_ref() {
            b"quat" => {
                if let Some(q) = parse_quat(cur)? {
                    dst.orientation = q.normalized();
                    let (r, p, y) = dst.orientation.to_rpy();
                    dst.roll_rad = r;
                    dst.pitch_rad = p;
                    dst.yaw_rad = y;
                    has_quat = true;
                    any = true;
                }
            }
            b"euler" => {
                if let Some(e) = parse_vec3(cur)? {
                    euler_deg = Some(e);
                    any = true;
                }
            }
            b"accel" => {
                if let Some(a) = parse_vec3(cur)? {
                    dst.accel_mps2 = a;
                    any = true;
                }
            }
            b"gyro" => {
                if let Some(g) = parse_vec3(cur)? {
                    dst.gyro_radps = g;
                    any = true;
                }
            }
            b"mag" => {
                if let Some(m) = parse_vec3(cur)? {
                    dst.mag_ut = if m.norm() < 0.01 {
                        Vec3::new(m.x * 1e6, m.y * 1e6, m.z * 1e6)
                    } else {
                        m
                    };
                    any = true;
                }
            }
            b"rate_hz" => {
                if let Some(r) = cur.read_f64_opt()? {
                    dst.rate_hz = r;
                }
            }
            _ => cur.skip_value()?,
        }
    }
    if let Some(e) = euler_deg {
        dst.roll_rad = e.x.to_radians();
        dst.pitch_rad = e.y.to_radians();
        dst.yaw_rad = e.z.to_radians();
        if !has_quat {
            dst.orientation = Quaternion::from_rpy(dst.roll_rad, dst.pitch_rad, dst.yaw_rad);
        }
    }
    Ok(any)
}

fn parse_scalars_map(cur: &mut JsonSlice<'_>, scratch: &mut IngestScratch) -> Result<(), ()> {
    if cur.try_consume_null() {
        return Ok(());
    }
    if !cur.begin_object() {
        cur.skip_value()?;
        return Ok(());
    }
    let payload = cur.bytes;
    let mut first = true;
    while let Some((ks, ke, kesc)) = cur.next_key_raw(&mut first)? {
        if let Some(f) = cur.read_f64_opt()? {
            let key = scratch.key_from_span(payload, ks, ke, kesc)?;
            scratch.push_scalar(key, f);
        }
    }
    Ok(())
}
