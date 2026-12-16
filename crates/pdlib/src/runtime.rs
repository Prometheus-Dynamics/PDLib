//! Lazy process-global PDLib runtime: automatic endpoint pooling, signal routing,
//! optional configuration, and seamless live/simulated backend switching.

use crate::decode::{
    DecodedBoardFast, DecodedPipelineFrame, DecodedPortUpdate, parse_pose_estimate_value,
    parse_tags_value,
};
use crate::error::{Error, Result};
use crate::orion_worker::{EndpointHandle, WorkerAction};
use crate::signal::{DEFAULT_HISTORY, DEFAULT_STALE_TIMEOUT, Signal, SignalSlot};
use crate::sim_live::{SimEndpointHandle, SimSensorConfig};
use crate::target::{DEFAULT_LOCAL_SOCKET, TargetSpec, selector_matches};
use crate::types::{
    DeviceInfo, ImuSample, LedPattern, PortInfo, Pose3d, PoseEstimate, Quaternion, TagDetection,
    Transform3d, ValueType, Vec3,
};
use crate::value::Value;
use std::collections::HashMap;
use std::hash::{BuildHasher, Hasher};
use std::path::PathBuf;
use std::sync::atomic::{AtomicBool, AtomicU8, AtomicU64, Ordering};
use std::sync::{Arc, OnceLock, RwLock};
use std::time::Duration;

/// Fast non-cryptographic 64-bit FxHash hasher for small internal string-keyed tables
/// (avoids SipHash-1-3 overhead on every hot port/scalar lookup).
#[derive(Clone, Copy, Default)]
pub struct FxBuildHasher;

pub struct FxHasher {
    hash: u64,
}

const FX_K: u64 = 0x517c_c1b7_2722_0a95;

impl FxHasher {
    #[inline]
    fn add_word(&mut self, word: u64) {
        self.hash = (self.hash.rotate_left(5) ^ word).wrapping_mul(FX_K);
    }
}

impl Hasher for FxHasher {
    #[inline]
    fn finish(&self) -> u64 {
        self.hash
    }

    #[inline]
    fn write(&mut self, bytes: &[u8]) {
        let (chunks, rem) = bytes.as_chunks::<8>();
        for &chunk in chunks {
            self.add_word(u64::from_ne_bytes(chunk));
        }
        if !rem.is_empty() {
            let mut tail = 0_u64;
            for (i, &b) in rem.iter().enumerate() {
                tail |= u64::from(b) << (i * 8);
            }
            self.add_word(tail);
        }
    }

    #[inline]
    fn write_usize(&mut self, i: usize) {
        self.add_word(i as u64);
    }

    #[inline]
    fn write_u64(&mut self, i: u64) {
        self.add_word(i);
    }
}

impl BuildHasher for FxBuildHasher {
    type Hasher = FxHasher;

    #[inline]
    fn build_hasher(&self) -> FxHasher {
        FxHasher { hash: 0 }
    }
}

pub type FastHashMap<K, V> = HashMap<K, V, FxBuildHasher>;

#[inline]
pub(crate) fn fast_map<K, V>() -> FastHashMap<K, V> {
    HashMap::with_hasher(FxBuildHasher)
}

/// Optional runtime configuration (never required in user code).
#[derive(Clone, Debug)]
pub struct Config {
    /// Default Orion address for named targets (e.g. `"orion+tcp://172.31.209.217:9200"`
    /// or `"/run/orion/orion.sock"`). When `None`, checks `PDLIB_ADDRESS` env var, then
    /// `/run/orion/orion.sock`.
    pub default_address: Option<String>,
    /// Optional path to the 32-byte / 64-hex Orion operator key. When `None`, auto-checks
    /// `PDLIB_KEY`, `~/.local/share/atlas/orion-operator.key`, and `~/.config/atlas/identity.key`.
    pub operator_key_path: Option<PathBuf>,
    /// Staleness threshold for signals before [`crate::SignalStatus::Stale`].
    pub stale_timeout: Duration,
    /// Client name reported in Orion hello.
    pub client_name: String,
    /// Timeout for synchronous Orion action calls.
    pub action_timeout: Duration,
}

impl Default for Config {
    fn default() -> Self {
        Self {
            default_address: None,
            operator_key_path: None,
            stale_timeout: DEFAULT_STALE_TIMEOUT,
            client_name: "pdlib".to_owned(),
            action_timeout: Duration::from_secs(5),
        }
    }
}

/// One output port slot paired with its atomic observed [`ValueType`] so hot-path
/// port ingestion updates both in a single hash lookup and lock acquisition.
pub struct OutputEntry {
    pub slot: Arc<SignalSlot<Value>>,
    value_type: AtomicU8,
}

impl OutputEntry {
    fn new(slot: Arc<SignalSlot<Value>>, vt: ValueType) -> Self {
        Self {
            slot,
            value_type: AtomicU8::new(vt.to_u8()),
        }
    }

    #[inline]
    fn record_type(&self, vt: ValueType) {
        let raw = vt.to_u8();
        if self.value_type.load(Ordering::Relaxed) != raw {
            self.value_type.store(raw, Ordering::Relaxed);
        }
    }

    #[inline]
    fn value_type(&self) -> ValueType {
        ValueType::from_u8(self.value_type.load(Ordering::Relaxed))
    }
}

/// Shared state for one `(target, pipeline_name)` binding.
pub struct PipelineState {
    pub target: TargetSpec,
    pub pipeline_name: String,
    pub pose: Arc<SignalSlot<PoseEstimate>>,
    pub tags: Arc<SignalSlot<Vec<TagDetection>>>,
    outputs: RwLock<FastHashMap<String, OutputEntry>>,
    port_types: RwLock<FastHashMap<String, ValueType>>,
    custom_poses: RwLock<FastHashMap<String, Arc<SignalSlot<PoseEstimate>>>>,
    custom_tags: RwLock<FastHashMap<String, Arc<SignalSlot<Vec<TagDetection>>>>>,
    pub params: RwLock<HashMap<String, Value>>,
    has_custom_poses: AtomicBool,
    has_custom_tags: AtomicBool,
    recorded_detections_meta: AtomicBool,
    recorded_robot_pose_meta: AtomicBool,
    has_raw_detections_slot: AtomicBool,
    has_raw_robot_pose_slot: AtomicBool,
}

impl PipelineState {
    fn new(target: TargetSpec, pipeline_name: String, stale_timeout: Duration) -> Self {
        Self {
            target,
            pipeline_name,
            pose: Arc::new(SignalSlot::new(DEFAULT_HISTORY, stale_timeout)),
            tags: Arc::new(SignalSlot::new(DEFAULT_HISTORY, stale_timeout)),
            outputs: RwLock::new(fast_map()),
            port_types: RwLock::new(fast_map()),
            custom_poses: RwLock::new(fast_map()),
            custom_tags: RwLock::new(fast_map()),
            params: RwLock::new(HashMap::new()),
            has_custom_poses: AtomicBool::new(false),
            has_custom_tags: AtomicBool::new(false),
            recorded_detections_meta: AtomicBool::new(false),
            recorded_robot_pose_meta: AtomicBool::new(false),
            has_raw_detections_slot: AtomicBool::new(false),
            has_raw_robot_pose_slot: AtomicBool::new(false),
        }
    }

    pub fn output_slot(&self, port: &str, stale_timeout: Duration) -> Arc<SignalSlot<Value>> {
        if port == "detections" {
            self.has_raw_detections_slot.store(true, Ordering::Release);
        } else if port == "robot_pose" {
            self.has_raw_robot_pose_slot.store(true, Ordering::Release);
        }
        if let Ok(guard) = self.outputs.read()
            && let Some(entry) = guard.get(port)
        {
            return Arc::clone(&entry.slot);
        }
        let mut guard = self.outputs.write().expect("outputs lock");
        let entry = guard.entry(port.to_owned()).or_insert_with(|| {
            OutputEntry::new(
                Arc::new(SignalSlot::new(DEFAULT_HISTORY, stale_timeout)),
                ValueType::Null,
            )
        });
        Arc::clone(&entry.slot)
    }

    /// Borrow an existing output slot without creating a new entry or allocating.
    #[inline]
    pub fn with_output_slot<R>(
        &self,
        port: &str,
        f: impl FnOnce(Option<&SignalSlot<Value>>) -> R,
    ) -> R {
        let Ok(guard) = self.outputs.read() else {
            return f(None);
        };
        f(guard.get(port).map(|e| e.slot.as_ref()))
    }

    /// True if a caller has explicitly created/subscribed an `output(port)` slot.
    #[inline]
    #[must_use]
    pub fn has_output_slot(&self, port: &str) -> bool {
        if port == "detections" {
            return self.has_raw_detections_slot.load(Ordering::Acquire);
        }
        if port == "robot_pose" {
            return self.has_raw_robot_pose_slot.load(Ordering::Acquire);
        }
        self.outputs
            .read()
            .map(|g| g.contains_key(port))
            .unwrap_or(false)
    }

    /// Record a discovered metadata-only port's type without taking a write lock or allocating if already recorded.
    #[inline]
    pub fn record_port_type(&self, port: &str, vt: ValueType) {
        if port == "detections" && vt == ValueType::Json {
            if self.recorded_detections_meta.load(Ordering::Acquire) {
                return;
            }
            self.recorded_detections_meta.store(true, Ordering::Release);
        } else if port == "robot_pose" && vt == ValueType::Json {
            if self.recorded_robot_pose_meta.load(Ordering::Acquire) {
                return;
            }
            self.recorded_robot_pose_meta.store(true, Ordering::Release);
        }
        if let Ok(pt) = self.port_types.read()
            && pt.get(port).copied() == Some(vt)
        {
            return;
        }
        if let Ok(mut pt) = self.port_types.write() {
            if let Some(existing) = pt.get_mut(port) {
                *existing = vt;
            } else {
                pt.insert(port.to_owned(), vt);
            }
        }
    }

    pub fn custom_pose_slot(
        &self,
        port: &str,
        stale_timeout: Duration,
    ) -> Arc<SignalSlot<PoseEstimate>> {
        if let Ok(guard) = self.custom_poses.read()
            && let Some(slot) = guard.get(port)
        {
            return Arc::clone(slot);
        }
        let mut guard = self.custom_poses.write().expect("custom_poses lock");
        self.has_custom_poses.store(true, Ordering::Release);
        Arc::clone(
            guard
                .entry(port.to_owned())
                .or_insert_with(|| Arc::new(SignalSlot::new(DEFAULT_HISTORY, stale_timeout))),
        )
    }

    /// Borrow an existing custom pose slot without creating one or allocating.
    pub fn with_custom_pose_slot<R>(
        &self,
        port: &str,
        f: impl FnOnce(Option<&SignalSlot<PoseEstimate>>) -> R,
    ) -> R {
        if !self.has_custom_poses.load(Ordering::Acquire) {
            return f(None);
        }
        let Ok(guard) = self.custom_poses.read() else {
            return f(None);
        };
        f(guard.get(port).map(Arc::as_ref))
    }

    pub fn custom_tags_slot(
        &self,
        port: &str,
        stale_timeout: Duration,
    ) -> Arc<SignalSlot<Vec<TagDetection>>> {
        if let Ok(guard) = self.custom_tags.read()
            && let Some(slot) = guard.get(port)
        {
            return Arc::clone(slot);
        }
        let mut guard = self.custom_tags.write().expect("custom_tags lock");
        self.has_custom_tags.store(true, Ordering::Release);
        Arc::clone(
            guard
                .entry(port.to_owned())
                .or_insert_with(|| Arc::new(SignalSlot::new(DEFAULT_HISTORY, stale_timeout))),
        )
    }

    /// Borrow an existing custom tags slot without creating one or allocating.
    pub fn with_custom_tags_slot<R>(
        &self,
        port: &str,
        f: impl FnOnce(Option<&SignalSlot<Vec<TagDetection>>>) -> R,
    ) -> R {
        if !self.has_custom_tags.load(Ordering::Acquire) {
            return f(None);
        }
        let Ok(guard) = self.custom_tags.read() else {
            return f(None);
        };
        f(guard.get(port).map(Arc::as_ref))
    }

    /// Publish a pose estimate by reusing evicted ring-buffer `tag_ids` capacity (zero-alloc steady state).
    pub fn publish_pose_ref(&self, pose: &PoseEstimate, timestamp_ns: u64) {
        self.publish_pose_ref_at(pose, timestamp_ns, crate::signal::monotonic_now_ns());
    }

    /// Publish a pose estimate with a pre-captured `received_ns`.
    pub fn publish_pose_ref_at(&self, pose: &PoseEstimate, timestamp_ns: u64, received_ns: u64) {
        self.pose
            .publish_reuse_at(timestamp_ns, received_ns, |dst| {
                dst.clone_from(pose);
            });
    }

    /// Publish tag detections by reusing evicted ring-buffer `Vec<TagDetection>` capacity (zero-alloc steady state).
    pub fn publish_tags_slice(&self, tags: &[TagDetection], timestamp_ns: u64) {
        self.publish_tags_slice_at(tags, timestamp_ns, crate::signal::monotonic_now_ns());
    }

    /// Publish tag detections with a pre-captured `received_ns`.
    pub fn publish_tags_slice_at(
        &self,
        tags: &[TagDetection],
        timestamp_ns: u64,
        received_ns: u64,
    ) {
        self.tags
            .publish_reuse_at(timestamp_ns, received_ns, |dst| {
                dst.clear();
                dst.extend_from_slice(tags);
            });
    }

    pub fn publish_port(
        &self,
        port: &str,
        value: Value,
        timestamp_ns: u64,
        mount: Transform3d,
        stale: Duration,
    ) {
        let vt = value.value_type();
        let now = crate::signal::monotonic_now_ns();
        self.publish_port_borrowed_at(
            port,
            &value,
            Some(vt),
            timestamp_ns,
            now,
            true,
            mount,
            stale,
        );
    }

    pub fn publish_port_update(
        &self,
        update: &DecodedPortUpdate,
        mount: Transform3d,
        stale: Duration,
    ) {
        let now = crate::signal::monotonic_now_ns();
        self.publish_port_borrowed_at(
            &update.name,
            &update.value,
            update.type_hint,
            update.timestamp_ns,
            now,
            update.is_trigger,
            mount,
            stale,
        );
    }

    /// Zero-alloc fast path for publishing a port update using a borrowed port name and value.
    #[allow(clippy::too_many_arguments)]
    pub fn publish_port_borrowed(
        &self,
        name: &str,
        value: &Value,
        type_hint: Option<ValueType>,
        timestamp_ns: u64,
        is_trigger: bool,
        mount: Transform3d,
        stale: Duration,
    ) {
        self.publish_port_borrowed_at(
            name,
            value,
            type_hint,
            timestamp_ns,
            crate::signal::monotonic_now_ns(),
            is_trigger,
            mount,
            stale,
        );
    }

    /// Zero-alloc fast path for publishing a port update using a pre-captured `received_ns`.
    #[allow(clippy::too_many_arguments)]
    pub fn publish_port_borrowed_at(
        &self,
        name: &str,
        value: &Value,
        type_hint: Option<ValueType>,
        timestamp_ns: u64,
        received_ns: u64,
        is_trigger: bool,
        mount: Transform3d,
        stale: Duration,
    ) {
        let vt = type_hint.unwrap_or_else(|| value.value_type());

        // Fast path: slot already exists in outputs map -> ONE lock + ONE fast hash lookup + atomic type update.
        let mut found_existing = false;
        if let Ok(g) = self.outputs.read()
            && let Some(entry) = g.get(name)
        {
            entry.record_type(vt);
            let changed = entry.slot.publish_reuse_if_at(
                timestamp_ns,
                received_ns,
                is_trigger,
                |prev| prev == value,
                |dst| dst.clone_from(value),
            );
            if !changed {
                return;
            }
            found_existing = true;
        }

        if !found_existing {
            let slot = {
                let mut guard = self.outputs.write().expect("outputs lock");
                let entry = guard.entry(name.to_owned()).or_insert_with(|| {
                    OutputEntry::new(Arc::new(SignalSlot::new(DEFAULT_HISTORY, stale)), vt)
                });
                entry.record_type(vt);
                Arc::clone(&entry.slot)
            };
            slot.publish_reuse_at(timestamp_ns, received_ns, |dst| dst.clone_from(value));
        }

        // Only serialize to serde_json::Value if a caller actually bound pose_on/april_tags_on.
        let need_poses = self.has_custom_poses.load(Ordering::Acquire);
        let need_tags = self.has_custom_tags.load(Ordering::Acquire);
        if !need_poses && !need_tags {
            return;
        }
        let json = value.as_json();
        if need_poses
            && let Ok(poses) = self.custom_poses.read()
            && let Some(pslot) = poses.get(name)
            && let Some(est) = parse_pose_estimate_value(&json, timestamp_ns)
        {
            pslot.publish_at(est, timestamp_ns, received_ns);
        }
        if need_tags
            && let Ok(tags) = self.custom_tags.read()
            && let Some(tslot) = tags.get(name)
            && let Some(det) = parse_tags_value(&json, mount)
        {
            tslot.publish_at(det, timestamp_ns, received_ns);
        }
    }

    pub fn ports(&self) -> Vec<PortInfo> {
        let mut merged: FastHashMap<String, ValueType> = fast_map();
        if let Ok(g) = self.port_types.read() {
            for (k, &v) in g.iter() {
                merged.insert(k.clone(), v);
            }
        }
        if let Ok(g) = self.outputs.read() {
            for (k, entry) in g.iter() {
                let vt = entry.value_type();
                if vt != ValueType::Null || !merged.contains_key(k) {
                    merged.insert(k.clone(), vt);
                }
            }
        }
        let mut out: Vec<PortInfo> = merged
            .into_iter()
            .map(|(name, value_type)| PortInfo { name, value_type })
            .collect();
        out.sort_by(|a, b| a.name.cmp(&b.name));
        out
    }

    pub fn set_connected(&self, connected: bool) {
        self.pose.set_connected(connected);
        self.tags.set_connected(connected);
        if let Ok(guard) = self.outputs.read() {
            for entry in guard.values() {
                entry.slot.set_connected(connected);
            }
        }
        if let Ok(guard) = self.custom_poses.read() {
            for slot in guard.values() {
                slot.set_connected(connected);
            }
        }
        if let Ok(guard) = self.custom_tags.read() {
            for slot in guard.values() {
                slot.set_connected(connected);
            }
        }
    }
}

/// Shared state for an [`crate::Imu`] target.
pub struct ImuState {
    pub target: TargetSpec,
    pub sample: Arc<SignalSlot<ImuSample>>,
    pub orientation: Arc<SignalSlot<Quaternion>>,
    pub accel: Arc<SignalSlot<Vec3>>,
    pub gyro: Arc<SignalSlot<Vec3>>,
    pub mag: Arc<SignalSlot<Vec3>>,
    yaw_offset_bits: AtomicU64,
    raw_yaw_bits: AtomicU64,
    has_sub_signals: AtomicBool,
    pub latest_partial: RwLock<ImuSample>,
}

impl ImuState {
    fn new(target: TargetSpec, stale_timeout: Duration) -> Self {
        Self {
            target,
            sample: Arc::new(SignalSlot::new(DEFAULT_HISTORY, stale_timeout)),
            orientation: Arc::new(SignalSlot::new(DEFAULT_HISTORY, stale_timeout)),
            accel: Arc::new(SignalSlot::new(DEFAULT_HISTORY, stale_timeout)),
            gyro: Arc::new(SignalSlot::new(DEFAULT_HISTORY, stale_timeout)),
            mag: Arc::new(SignalSlot::new(DEFAULT_HISTORY, stale_timeout)),
            yaw_offset_bits: AtomicU64::new(0.0_f64.to_bits()),
            raw_yaw_bits: AtomicU64::new(0.0_f64.to_bits()),
            has_sub_signals: AtomicBool::new(false),
            latest_partial: RwLock::new(ImuSample::default()),
        }
    }

    /// Enable derived orientation/accel/gyro/mag signal slots, seeding them from the latest
    /// full IMU sample if one has already arrived.
    pub fn enable_sub_signals(&self) {
        if self.has_sub_signals.swap(true, Ordering::AcqRel) {
            return;
        }
        self.sample.with_latest(|latest, _| {
            if let Some(s) = latest {
                self.orientation
                    .publish_at(s.value.orientation, s.timestamp_ns, s.received_ns);
                self.accel
                    .publish_at(s.value.accel_mps2, s.timestamp_ns, s.received_ns);
                self.gyro
                    .publish_at(s.value.gyro_radps, s.timestamp_ns, s.received_ns);
                self.mag
                    .publish_at(s.value.mag_ut, s.timestamp_ns, s.received_ns);
            }
        });
    }

    pub fn publish_sample(&self, s: ImuSample, timestamp_ns: u64) {
        self.publish_sample_at(s, timestamp_ns, crate::signal::monotonic_now_ns());
    }

    pub fn publish_sample_at(&self, mut s: ImuSample, timestamp_ns: u64, now: u64) {
        self.raw_yaw_bits
            .store(s.yaw_rad.to_bits(), Ordering::Relaxed);
        let offset = f64::from_bits(self.yaw_offset_bits.load(Ordering::Relaxed));
        if offset.abs() > 1e-12 {
            s.yaw_rad -= offset;
            let q_off = Quaternion::from_rpy(0.0, 0.0, -offset);
            s.orientation = (q_off * s.orientation).normalized();
        }
        self.sample.publish_at(s, timestamp_ns, now);
        if self.has_sub_signals.load(Ordering::Acquire) {
            self.orientation
                .publish_at(s.orientation, timestamp_ns, now);
            self.accel.publish_at(s.accel_mps2, timestamp_ns, now);
            self.gyro.publish_at(s.gyro_radps, timestamp_ns, now);
            self.mag.publish_at(s.mag_ut, timestamp_ns, now);
        }
    }

    pub fn zero_yaw(&self) {
        let raw = self.raw_yaw_bits.load(Ordering::Relaxed);
        self.yaw_offset_bits.store(raw, Ordering::Relaxed);
    }

    pub fn set_connected(&self, connected: bool) {
        self.sample.set_connected(connected);
        self.orientation.set_connected(connected);
        self.accel.set_connected(connected);
        self.gyro.set_connected(connected);
        self.mag.set_connected(connected);
    }
}

/// Shared state for an [`crate::LedRing`] target.
pub struct LedState {
    pub target: TargetSpec,
    pub pattern: RwLock<LedPattern>,
    pub brightness: RwLock<f64>,
    pub last_animation: RwLock<Option<String>>,
}

impl LedState {
    fn new(target: TargetSpec) -> Self {
        Self {
            target,
            pattern: RwLock::new(LedPattern::Off),
            brightness: RwLock::new(1.0),
            last_animation: RwLock::new(None),
        }
    }
}

/// Shared state for a generic [`crate::Sensor`] target.
pub struct SensorState {
    pub target: TargetSpec,
    scalars: RwLock<FastHashMap<String, Arc<SignalSlot<f64>>>>,
    values: RwLock<FastHashMap<String, Arc<SignalSlot<Value>>>>,
    has_values: AtomicBool,
    has_qualified_slots: AtomicBool,
    pub set_values: RwLock<HashMap<String, Value>>,
}

impl SensorState {
    fn new(target: TargetSpec) -> Self {
        Self {
            target,
            scalars: RwLock::new(fast_map()),
            values: RwLock::new(fast_map()),
            has_values: AtomicBool::new(false),
            has_qualified_slots: AtomicBool::new(false),
            set_values: RwLock::new(HashMap::new()),
        }
    }

    pub fn scalar_slot(&self, field: &str, stale: Duration) -> Arc<SignalSlot<f64>> {
        if field.contains(':') {
            self.has_qualified_slots.store(true, Ordering::Release);
        }
        if let Ok(g) = self.scalars.read()
            && let Some(s) = g.get(field)
        {
            return Arc::clone(s);
        }
        let mut g = self.scalars.write().expect("scalars lock");
        let existing_bare = field
            .split_once(':')
            .and_then(|(_, bare)| g.get(bare).and_then(|s| s.latest()));
        let slot = Arc::clone(
            g.entry(field.to_owned())
                .or_insert_with(|| Arc::new(SignalSlot::new(DEFAULT_HISTORY, stale))),
        );
        if let Some(sample) = existing_bare
            && slot.generation() == 0
        {
            slot.publish_at(sample.value, sample.timestamp_ns, sample.received_ns);
        }
        slot
    }

    /// Borrow an existing scalar slot without cloning `Arc` or allocating.
    #[inline]
    pub fn with_scalar_slot<R>(
        &self,
        field: &str,
        f: impl FnOnce(Option<&SignalSlot<f64>>) -> R,
    ) -> R {
        let Ok(g) = self.scalars.read() else {
            return f(None);
        };
        f(g.get(field).map(Arc::as_ref))
    }

    #[inline]
    pub fn has_scalar_or_value_slot(&self, field: &str) -> bool {
        if !self.has_qualified_slots.load(Ordering::Acquire) {
            return false;
        }
        if self.scalars.read().is_ok_and(|g| g.contains_key(field)) {
            return true;
        }
        self.has_values.load(Ordering::Acquire)
            && self.values.read().is_ok_and(|g| g.contains_key(field))
    }

    pub fn value_slot(&self, field: &str, stale: Duration) -> Arc<SignalSlot<Value>> {
        if field.contains(':') {
            self.has_qualified_slots.store(true, Ordering::Release);
        }
        self.has_values.store(true, Ordering::Release);
        if let Ok(g) = self.values.read()
            && let Some(s) = g.get(field)
        {
            return Arc::clone(s);
        }
        let seed = self
            .scalars
            .read()
            .ok()
            .and_then(|g| g.get(field).and_then(|s| s.latest()));
        let mut g = self.values.write().expect("values lock");
        let slot = Arc::clone(
            g.entry(field.to_owned())
                .or_insert_with(|| Arc::new(SignalSlot::new(DEFAULT_HISTORY, stale))),
        );
        if let Some(sample) = seed
            && slot.generation() == 0
        {
            slot.publish_at(
                Value::Float(sample.value),
                sample.timestamp_ns,
                sample.received_ns,
            );
        }
        slot
    }

    /// Zero-alloc fast path for publishing a numeric scalar sample.
    pub fn publish_f64(&self, field: &str, f: f64, timestamp_ns: u64, stale: Duration) {
        self.publish_f64_at(
            field,
            f,
            timestamp_ns,
            crate::signal::monotonic_now_ns(),
            stale,
        );
    }

    /// Zero-alloc fast path for publishing a numeric scalar sample with a pre-captured `received_ns`.
    pub fn publish_f64_at(
        &self,
        field: &str,
        f: f64,
        timestamp_ns: u64,
        now: u64,
        stale: Duration,
    ) {
        let mut hit_scalar = false;
        if let Ok(g) = self.scalars.read()
            && let Some(s) = g.get(field)
        {
            s.publish_at(f, timestamp_ns, now);
            hit_scalar = true;
        }
        if !hit_scalar {
            self.scalar_slot(field, stale)
                .publish_at(f, timestamp_ns, now);
        }
        if self.has_values.load(Ordering::Acquire) {
            let mut hit_val = false;
            if let Ok(g) = self.values.read()
                && let Some(s) = g.get(field)
            {
                s.publish_at(Value::Float(f), timestamp_ns, now);
                hit_val = true;
            }
            if !hit_val {
                self.value_slot(field, stale)
                    .publish_at(Value::Float(f), timestamp_ns, now);
            }
        }
    }

    pub fn publish_value(&self, field: &str, val: Value, timestamp_ns: u64, stale: Duration) {
        if let Value::Float(f) = val {
            self.publish_f64(field, f, timestamp_ns, stale);
            return;
        }
        let now = crate::signal::monotonic_now_ns();
        if let Some(f) = val.as_f64() {
            let mut hit = false;
            if let Ok(g) = self.scalars.read()
                && let Some(s) = g.get(field)
            {
                s.publish_at(f, timestamp_ns, now);
                hit = true;
            }
            if !hit {
                self.scalar_slot(field, stale)
                    .publish_at(f, timestamp_ns, now);
            }
        }
        self.has_values.store(true, Ordering::Release);
        let mut hit_val = false;
        if let Ok(g) = self.values.read()
            && let Some(s) = g.get(field)
        {
            s.publish_reuse_at(timestamp_ns, now, |dst| dst.clone_from(&val));
            hit_val = true;
        }
        if !hit_val {
            self.value_slot(field, stale)
                .publish_at(val, timestamp_ns, now);
        }
    }

    pub fn fields(&self) -> Vec<String> {
        let mut set = std::collections::BTreeSet::new();
        if let Ok(g) = self.scalars.read() {
            set.extend(g.keys().cloned());
        }
        if let Ok(g) = self.values.read() {
            set.extend(g.keys().cloned());
        }
        set.into_iter().collect()
    }

    pub fn set_connected(&self, connected: bool) {
        if let Ok(g) = self.scalars.read() {
            for s in g.values() {
                s.set_connected(connected);
            }
        }
        if let Ok(g) = self.values.read() {
            for s in g.values() {
                s.set_connected(connected);
            }
        }
    }
}

/// Process-global lazy runtime coordinating live Orion sessions and simulation state.
pub struct Runtime {
    pub config: RwLock<Config>,
    stale_timeout_ns: AtomicU64,
    default_endpoint: RwLock<String>,
    pub simulated: AtomicBool,
    pub endpoints: RwLock<HashMap<String, Arc<EndpointHandle>>>,
    pub sim_endpoints: RwLock<HashMap<String, Arc<SimEndpointHandle>>>,
    pub pipelines: RwLock<HashMap<(String, String), Arc<PipelineState>>>,
    pipelines_snap: RwLock<Arc<[Arc<PipelineState>]>>,
    pub imus: RwLock<HashMap<String, Arc<ImuState>>>,
    imus_snap: RwLock<Arc<[Arc<ImuState>]>>,
    pub leds: RwLock<HashMap<String, Arc<LedState>>>,
    pub sensors: RwLock<HashMap<String, Arc<SensorState>>>,
    sensors_snap: RwLock<Arc<[Arc<SensorState>]>>,
    pub mounts: RwLock<HashMap<String, Transform3d>>,
    has_mounts: AtomicBool,
    pub active_pipelines: RwLock<FastHashMap<String, String>>,
    pub last_triggers: RwLock<HashMap<(String, String), Value>>,
    pub sim_robot_poses: RwLock<HashMap<String, Pose3d>>,
    pub sim_camera_poses: RwLock<HashMap<String, Pose3d>>,
    pub sim_sensor_configs: RwLock<HashMap<String, SimSensorConfig>>,
    pub sim_connected: RwLock<HashMap<String, bool>>,
    pub discovered: RwLock<HashMap<String, Vec<DeviceInfo>>>,
}

static GLOBAL_RUNTIME: OnceLock<Arc<Runtime>> = OnceLock::new();

fn normalize_default_address(addr: &str) -> Option<String> {
    let trimmed = addr.trim();
    if trimmed.is_empty() {
        return None;
    }
    // Preserve explicit Orion controller passthrough addresses (`orion+tcp://host[:port]/<board>[#key]`).
    if let Ok(parsed_orion @ orion::Address::Through { .. }) = trimmed.parse::<orion::Address>() {
        return Some(parsed_orion.to_string());
    }
    TargetSpec::parse(trimmed).endpoint
}

fn compute_default_endpoint(cfg: &Config) -> String {
    if let Some(ref addr) = cfg.default_address
        && let Some(ep) = normalize_default_address(addr)
    {
        return ep;
    }
    if let Ok(env_addr) = std::env::var("PDLIB_ADDRESS")
        && let Some(ep) = normalize_default_address(&env_addr)
    {
        return ep;
    }
    format!("unix:{DEFAULT_LOCAL_SOCKET}")
}

/// Access the lazy process-global runtime (starts automatically, zero ceremony).
#[must_use]
pub fn global() -> &'static Arc<Runtime> {
    GLOBAL_RUNTIME.get_or_init(|| {
        let cfg = Config::default();
        let stale_ns = u64::try_from(cfg.stale_timeout.as_nanos()).unwrap_or(u64::MAX);
        let default_ep = compute_default_endpoint(&cfg);
        Arc::new(Runtime {
            config: RwLock::new(cfg),
            stale_timeout_ns: AtomicU64::new(stale_ns),
            default_endpoint: RwLock::new(default_ep),
            simulated: AtomicBool::new(false),
            endpoints: RwLock::new(HashMap::new()),
            sim_endpoints: RwLock::new(HashMap::new()),
            pipelines: RwLock::new(HashMap::new()),
            pipelines_snap: RwLock::new(Arc::from([])),
            imus: RwLock::new(HashMap::new()),
            imus_snap: RwLock::new(Arc::from([])),
            leds: RwLock::new(HashMap::new()),
            sensors: RwLock::new(HashMap::new()),
            sensors_snap: RwLock::new(Arc::from([])),
            mounts: RwLock::new(HashMap::new()),
            has_mounts: AtomicBool::new(false),
            active_pipelines: RwLock::new(fast_map()),
            last_triggers: RwLock::new(HashMap::new()),
            sim_robot_poses: RwLock::new(HashMap::new()),
            sim_camera_poses: RwLock::new(HashMap::new()),
            sim_sensor_configs: RwLock::new(HashMap::new()),
            sim_connected: RwLock::new(HashMap::new()),
            discovered: RwLock::new(HashMap::new()),
        })
    })
}

/// Apply optional runtime configuration.
pub fn configure(cfg: Config) {
    let rt = global();
    let stale_ns = u64::try_from(cfg.stale_timeout.as_nanos()).unwrap_or(u64::MAX);
    let default_ep = compute_default_endpoint(&cfg);
    rt.stale_timeout_ns.store(stale_ns, Ordering::Release);
    if let Ok(mut ep) = rt.default_endpoint.write() {
        *ep = default_ep;
    }
    if let Ok(mut guard) = rt.config.write() {
        *guard = cfg;
    }
}

/// Returns true if the global runtime is currently in deterministic simulation mode.
#[must_use]
pub fn is_simulated() -> bool {
    global().simulated.load(Ordering::Acquire)
}

/// Switch back to live Orion mode (opposite of [`crate::use_simulated`]).
pub fn use_live() {
    global().simulated.store(false, Ordering::Release);
}

/// Return all Orion devices discovered across active endpoints.
#[must_use]
pub fn discovered_devices() -> Vec<DeviceInfo> {
    let mut out = Vec::new();
    if let Ok(g) = global().discovered.read() {
        for list in g.values() {
            out.extend(list.iter().cloned());
        }
    }
    out.sort_by(|a, b| a.name.cmp(&b.name));
    out
}

impl Runtime {
    /// Reset all simulated tables and copy-on-write routing snapshots.
    pub fn clear_simulated_state(&self) {
        if let Ok(mut g) = self.pipelines.write() {
            g.clear();
        }
        if let Ok(mut s) = self.pipelines_snap.write() {
            *s = Arc::from([]);
        }
        if let Ok(mut g) = self.imus.write() {
            g.clear();
        }
        if let Ok(mut s) = self.imus_snap.write() {
            *s = Arc::from([]);
        }
        if let Ok(mut g) = self.leds.write() {
            g.clear();
        }
        if let Ok(mut g) = self.sensors.write() {
            g.clear();
        }
        if let Ok(mut s) = self.sensors_snap.write() {
            *s = Arc::from([]);
        }
        if let Ok(mut g) = self.mounts.write() {
            g.clear();
        }
        self.has_mounts.store(false, Ordering::Release);
        if let Ok(mut g) = self.active_pipelines.write() {
            g.clear();
        }
        if let Ok(mut g) = self.last_triggers.write() {
            g.clear();
        }
        if let Ok(mut g) = self.sim_robot_poses.write() {
            g.clear();
        }
        if let Ok(mut g) = self.sim_camera_poses.write() {
            g.clear();
        }
        if let Ok(mut g) = self.sim_sensor_configs.write() {
            g.clear();
        }
        if let Ok(mut g) = self.sim_connected.write() {
            g.clear();
        }
    }

    #[must_use]
    pub fn stale_timeout(&self) -> Duration {
        Duration::from_nanos(self.stale_timeout_ns.load(Ordering::Relaxed))
    }

    /// Resolve the Orion endpoint URI for a parsed target.
    #[must_use]
    pub fn resolve_endpoint(&self, spec: &TargetSpec) -> String {
        if let Some(ref ep) = spec.endpoint {
            return ep.clone();
        }
        self.default_endpoint
            .read()
            .map(|g| g.clone())
            .unwrap_or_else(|_| format!("unix:{DEFAULT_LOCAL_SOCKET}"))
    }

    /// Zero-alloc check whether `spec`'s endpoint matches `endpoint`.
    #[inline]
    fn endpoint_matches(&self, spec: &TargetSpec, endpoint: &str) -> bool {
        if let Some(ref ep) = spec.endpoint {
            return ep.as_str() == endpoint;
        }
        self.default_endpoint
            .read()
            .map(|g| g.as_str() == endpoint)
            .unwrap_or(false)
    }

    /// Ensure the pooled background Orion worker thread for `spec`'s endpoint is running
    /// (no-op in simulation mode).
    pub fn ensure_endpoint(self: &Arc<Self>, spec: &TargetSpec) -> Option<Arc<EndpointHandle>> {
        if self.simulated.load(Ordering::Acquire) {
            return None;
        }
        let ep = self.resolve_endpoint(spec);
        if let Ok(g) = self.endpoints.read()
            && let Some(handle) = g.get(&ep)
        {
            return Some(Arc::clone(handle));
        }
        let mut g = self.endpoints.write().expect("endpoints lock");
        let handle = g
            .entry(ep.clone())
            .or_insert_with(|| EndpointHandle::spawn(ep, Arc::clone(self)));
        Some(Arc::clone(handle))
    }

    /// Ensure the pooled background `SimCamera` publisher worker for `spec`'s endpoint is running
    /// (no-op in offline `use_simulated()` test mode).
    pub fn ensure_sim_endpoint(
        self: &Arc<Self>,
        spec: &TargetSpec,
    ) -> Option<Arc<SimEndpointHandle>> {
        if self.simulated.load(Ordering::Acquire) {
            return None;
        }
        let ep = self.resolve_endpoint(spec);
        if let Ok(g) = self.sim_endpoints.read()
            && let Some(handle) = g.get(&ep)
        {
            return Some(Arc::clone(handle));
        }
        let mut g = self.sim_endpoints.write().expect("sim_endpoints lock");
        let handle = g
            .entry(ep.clone())
            .or_insert_with(|| SimEndpointHandle::spawn(ep, Arc::clone(self)));
        Some(Arc::clone(handle))
    }

    #[must_use]
    pub fn is_sim_target_connected(self: &Arc<Self>, spec: &TargetSpec) -> bool {
        if self.simulated.load(Ordering::Acquire) {
            return self.is_target_connected(spec);
        }
        let ep = self.resolve_endpoint(spec);
        self.sim_endpoints
            .read()
            .ok()
            .and_then(|g| g.get(&ep).map(|h| h.is_connected()))
            .unwrap_or(false)
    }

    pub fn wait_sim_connected(self: &Arc<Self>, spec: &TargetSpec, timeout: Duration) -> bool {
        if self.simulated.load(Ordering::Acquire) {
            return self.is_target_connected(spec);
        }
        let Some(ep) = self.ensure_sim_endpoint(spec) else {
            return true;
        };
        ep.wait_connected(timeout)
    }

    pub fn get_or_create_pipeline(
        self: &Arc<Self>,
        spec: &TargetSpec,
        pipeline_name: &str,
    ) -> Arc<PipelineState> {
        let key = (spec.canonical_key(), pipeline_name.to_owned());
        let state = {
            let mut g = self.pipelines.write().expect("pipelines lock");
            let mut inserted = false;
            let st = Arc::clone(g.entry(key).or_insert_with(|| {
                inserted = true;
                Arc::new(PipelineState::new(
                    spec.clone(),
                    pipeline_name.to_owned(),
                    self.stale_timeout(),
                ))
            }));
            if inserted && let Ok(mut snap) = self.pipelines_snap.write() {
                *snap = g.values().cloned().collect::<Vec<_>>().into();
            }
            st
        };
        let _ = self.ensure_endpoint(spec);
        state
    }

    pub fn get_or_create_imu(self: &Arc<Self>, spec: &TargetSpec) -> Arc<ImuState> {
        let key = spec.canonical_key();
        let state = {
            let mut g = self.imus.write().expect("imus lock");
            let mut inserted = false;
            let st = Arc::clone(g.entry(key).or_insert_with(|| {
                inserted = true;
                Arc::new(ImuState::new(spec.clone(), self.stale_timeout()))
            }));
            if inserted && let Ok(mut snap) = self.imus_snap.write() {
                *snap = g.values().cloned().collect::<Vec<_>>().into();
            }
            st
        };
        if let Some(ep) = self.ensure_endpoint(spec) {
            ep.request_lemnos_device("lemnos.imu");
            ep.request_lemnos_device("lemnos.orientation");
            ep.request_lemnos_device("lemnos.magnetometer");
        }
        state
    }

    pub fn get_or_create_led(self: &Arc<Self>, spec: &TargetSpec) -> Arc<LedState> {
        let key = spec.canonical_key();
        let state = {
            let mut g = self.leds.write().expect("leds lock");
            Arc::clone(
                g.entry(key)
                    .or_insert_with(|| Arc::new(LedState::new(spec.clone()))),
            )
        };
        let _ = self.ensure_endpoint(spec);
        state
    }

    pub fn get_or_create_sensor(self: &Arc<Self>, spec: &TargetSpec) -> Arc<SensorState> {
        let key = spec.canonical_key();
        let state = {
            let mut g = self.sensors.write().expect("sensors lock");
            let mut inserted = false;
            let st = Arc::clone(g.entry(key).or_insert_with(|| {
                inserted = true;
                Arc::new(SensorState::new(spec.clone()))
            }));
            if inserted && let Ok(mut snap) = self.sensors_snap.write() {
                *snap = g.values().cloned().collect::<Vec<_>>().into();
            }
            st
        };
        if let Some(ep) = self.ensure_endpoint(spec)
            && let Some(ref sel) = spec.selector
        {
            ep.request_lemnos_device(sel);
        }
        state
    }

    #[must_use]
    pub fn mount_for(&self, key: &str) -> Transform3d {
        if !self.has_mounts.load(Ordering::Acquire) {
            return Transform3d::identity();
        }
        self.mounts
            .read()
            .ok()
            .and_then(|g| g.get(key).copied())
            .unwrap_or_else(Transform3d::identity)
    }

    pub fn set_local_mount(&self, key: &str, mount: Transform3d) {
        if let Ok(mut g) = self.mounts.write() {
            g.insert(key.to_owned(), mount);
            self.has_mounts.store(true, Ordering::Release);
        }
    }

    #[must_use]
    pub fn is_target_connected(self: &Arc<Self>, spec: &TargetSpec) -> bool {
        if self.simulated.load(Ordering::Acquire) {
            return self
                .sim_connected
                .read()
                .ok()
                .and_then(|g| g.get(&spec.canonical_key()).copied())
                .unwrap_or(true);
        }
        let ep = self.resolve_endpoint(spec);
        self.endpoints
            .read()
            .ok()
            .and_then(|g| g.get(&ep).map(|h| h.is_connected()))
            .unwrap_or(false)
    }

    /// Wait until `spec`'s endpoint connects (or immediately return `true` in sim mode).
    pub fn wait_connected(self: &Arc<Self>, spec: &TargetSpec, timeout: Duration) -> bool {
        if self.simulated.load(Ordering::Acquire) {
            return self.is_target_connected(spec);
        }
        let Some(ep) = self.ensure_endpoint(spec) else {
            return true;
        };
        ep.wait_connected(timeout)
    }

    /// Execute a command on `spec`'s pooled endpoint worker.
    pub fn send_action(
        self: &Arc<Self>,
        spec: &TargetSpec,
        action: WorkerAction,
    ) -> Result<serde_json::Value> {
        let timeout = self
            .config
            .read()
            .map(|c| c.action_timeout)
            .unwrap_or(Duration::from_secs(5));
        let Some(ep) = self.ensure_endpoint(spec) else {
            return Err(Error::Disconnected("no live endpoint".into()));
        };
        ep.execute(action, timeout)
    }

    fn record_active_pipeline(&self, endpoint: &str, resource_name: &str, graph: &str) {
        let already_matches = self.active_pipelines.read().is_ok_and(|ap| {
            ap.get(resource_name).map(String::as_str) == Some(graph)
                && ap.get(endpoint).map(String::as_str) == Some(graph)
        });
        if already_matches {
            return;
        }
        if let Ok(mut ap) = self.active_pipelines.write() {
            if ap.get(resource_name).map(String::as_str) != Some(graph) {
                ap.insert(resource_name.to_owned(), graph.to_owned());
            }
            if ap.get(endpoint).map(String::as_str) != Some(graph) {
                ap.insert(endpoint.to_owned(), graph.to_owned());
            }
        }
    }

    /// Zero-alloc pipeline routing helper taking borrowed slices and a callback for custom ports.
    #[allow(clippy::too_many_arguments)]
    pub fn route_pipeline_borrowed(
        &self,
        endpoint: &str,
        resource_name: &str,
        graph: Option<&str>,
        timestamp_ns: u64,
        robot_pose: Option<&PoseEstimate>,
        has_detections: bool,
        tags: &[TagDetection],
        mut emit_ports: impl FnMut(&PipelineState, Transform3d, Duration, u64),
    ) {
        let stale = self.stale_timeout();
        if let Some(g) = graph {
            self.record_active_pipeline(endpoint, resource_name, g);
        }

        let Ok(snap) = self.pipelines_snap.read() else {
            return;
        };
        if snap.is_empty() {
            return;
        }
        let now = crate::signal::monotonic_now_ns();

        for state in snap.iter() {
            if !self.target_matches(&state.target, endpoint, resource_name) {
                continue;
            }
            if !state.pipeline_name.is_empty() {
                match graph {
                    Some(g) if g.eq_ignore_ascii_case(&state.pipeline_name) => {}
                    _ => continue,
                }
            }
            let mount = self.mount_for(state.target.canonical_key_str());
            if let Some(pose) = robot_pose {
                state.publish_pose_ref_at(pose, timestamp_ns, now);
            }
            if has_detections {
                state.publish_tags_slice_at(tags, timestamp_ns, now);
            }
            emit_ports(state, mount, stale, now);
        }
    }

    /// Route a decoded pipeline frame from `(endpoint, resource_name)` to all matching pipelines.
    pub fn route_pipeline_frame(
        &self,
        endpoint: &str,
        resource_name: &str,
        frame: &DecodedPipelineFrame,
    ) {
        self.route_pipeline_borrowed(
            endpoint,
            resource_name,
            frame.graph.as_deref(),
            frame.timestamp_ns,
            frame.robot_pose.as_ref(),
            frame.has_detections,
            &frame.tags,
            |state, mount, stale, now| {
                for update in &frame.ports {
                    state.publish_port_borrowed_at(
                        &update.name,
                        &update.value,
                        update.type_hint,
                        update.timestamp_ns,
                        now,
                        update.is_trigger,
                        mount,
                        stale,
                    );
                }
            },
        );
    }

    /// Zero-alloc routing helper for `<resource>.board_fast` IMU and scalar updates.
    pub fn route_board_fast_borrowed<'a>(
        &self,
        endpoint: &str,
        resource_name: &str,
        timestamp_ns: u64,
        imu_sample: Option<ImuSample>,
        scalars: impl Iterator<Item = (&'a str, f64)> + Clone,
        has_scalars: bool,
    ) {
        let stale = self.stale_timeout();
        let now = crate::signal::monotonic_now_ns();
        if let Some(sample) = imu_sample
            && let Ok(snap) = self.imus_snap.read()
        {
            for imu in snap.iter() {
                if self.target_matches(&imu.target, endpoint, resource_name) {
                    imu.publish_sample_at(sample, timestamp_ns, now);
                }
            }
        }
        if has_scalars && let Ok(snap) = self.sensors_snap.read() {
            for sensor in snap.iter() {
                if self.target_matches(&sensor.target, endpoint, resource_name) {
                    for (k, v) in scalars.clone() {
                        sensor.publish_f64_at(k, v, timestamp_ns, now, stale);
                    }
                }
            }
        }
    }

    /// Route a decoded `<resource>.board_fast` message to matching IMUs, sensors, and pipelines.
    pub fn route_board_fast(&self, endpoint: &str, resource_name: &str, fast: &DecodedBoardFast) {
        self.route_board_fast_borrowed(
            endpoint,
            resource_name,
            fast.timestamp_ns,
            fast.imu,
            fast.scalars.iter().map(|(k, v)| (k.as_str(), *v)),
            !fast.scalars.is_empty(),
        );
        if let Some(ref pipe) = fast.pipeline {
            self.route_pipeline_frame(endpoint, resource_name, pipe);
        }
    }

    /// Zero-alloc fast path for routing a binary `FieldType::Float` Lemnos sample.
    pub fn route_lemnos_f64(
        &self,
        endpoint: &str,
        resource_name: &str,
        field_name: &str,
        f: f64,
        timestamp_ns: u64,
    ) {
        let stale = self.stale_timeout();
        let now = crate::signal::monotonic_now_ns();
        if let Ok(snap) = self.sensors_snap.read() {
            let mut stack_buf = [0_u8; 160];
            let mut qual_len = None;
            for sensor in snap.iter() {
                if self.target_matches(&sensor.target, endpoint, resource_name) {
                    sensor.publish_f64_at(field_name, f, timestamp_ns, now, stale);
                    let dedicated = sensor
                        .target
                        .selector
                        .as_deref()
                        .is_some_and(|sel| sel.eq_ignore_ascii_case(resource_name));
                    if let Some(q) = format_qualified_stack(
                        resource_name,
                        field_name,
                        &mut stack_buf,
                        &mut qual_len,
                    ) {
                        if !dedicated || sensor.has_scalar_or_value_slot(q) {
                            sensor.publish_f64_at(q, f, timestamp_ns, now, stale);
                        }
                    } else if !dedicated {
                        let qualified = format!("{resource_name}:{field_name}");
                        sensor.publish_f64_at(&qualified, f, timestamp_ns, now, stale);
                    }
                }
            }
        }
        self.route_lemnos_imu_f64(endpoint, resource_name, field_name, f, timestamp_ns, now);
    }

    /// Route a decoded Lemnos device field update (`lemnos.<dev>.values`).
    pub fn route_lemnos_field(
        &self,
        endpoint: &str,
        resource_name: &str,
        field_name: &str,
        val: Value,
        timestamp_ns: u64,
    ) {
        if let Value::Float(f) = val {
            self.route_lemnos_f64(endpoint, resource_name, field_name, f, timestamp_ns);
            return;
        }
        let stale = self.stale_timeout();
        let now = crate::signal::monotonic_now_ns();
        if let Ok(snap) = self.sensors_snap.read() {
            let mut stack_buf = [0_u8; 160];
            let mut qual_len = None;
            for sensor in snap.iter() {
                if self.target_matches(&sensor.target, endpoint, resource_name) {
                    sensor.publish_value(field_name, val.clone(), timestamp_ns, stale);
                    let dedicated = sensor
                        .target
                        .selector
                        .as_deref()
                        .is_some_and(|sel| sel.eq_ignore_ascii_case(resource_name));
                    if let Some(q) = format_qualified_stack(
                        resource_name,
                        field_name,
                        &mut stack_buf,
                        &mut qual_len,
                    ) {
                        if !dedicated || sensor.has_scalar_or_value_slot(q) {
                            sensor.publish_value(q, val.clone(), timestamp_ns, stale);
                        }
                    } else if !dedicated {
                        let qualified = format!("{resource_name}:{field_name}");
                        sensor.publish_value(&qualified, val.clone(), timestamp_ns, stale);
                    }
                }
            }
        }
        if let Some(f) = val.as_f64() {
            self.route_lemnos_imu_f64(endpoint, resource_name, field_name, f, timestamp_ns, now);
        }
    }

    fn route_lemnos_imu_f64(
        &self,
        endpoint: &str,
        resource_name: &str,
        field_name: &str,
        f: f64,
        timestamp_ns: u64,
        now: u64,
    ) {
        if !matches!(
            resource_name,
            "lemnos.imu" | "lemnos.orientation" | "lemnos.magnetometer"
        ) {
            return;
        }
        let Ok(snap) = self.imus_snap.read() else {
            return;
        };
        for imu in snap.iter() {
            if !self.endpoint_matches(&imu.target, endpoint) {
                continue;
            }
            let mut updated = false;
            let sample_copy = {
                let Ok(mut partial) = imu.latest_partial.write() else {
                    continue;
                };
                match (resource_name, field_name) {
                    ("lemnos.imu", "acceleration.x") => {
                        partial.accel_mps2.x = f;
                        updated = true;
                    }
                    ("lemnos.imu", "acceleration.y") => {
                        partial.accel_mps2.y = f;
                        updated = true;
                    }
                    ("lemnos.imu", "acceleration.z") => {
                        partial.accel_mps2.z = f;
                        updated = true;
                    }
                    ("lemnos.imu", "angular_rate.x") => {
                        partial.gyro_radps.x = f;
                        updated = true;
                    }
                    ("lemnos.imu", "angular_rate.y") => {
                        partial.gyro_radps.y = f;
                        updated = true;
                    }
                    ("lemnos.imu", "angular_rate.z") => {
                        partial.gyro_radps.z = f;
                        updated = true;
                    }
                    ("lemnos.orientation", "roll") => {
                        partial.roll_rad = f;
                        partial.orientation = Quaternion::from_rpy(
                            partial.roll_rad,
                            partial.pitch_rad,
                            partial.yaw_rad,
                        );
                        updated = true;
                    }
                    ("lemnos.orientation", "pitch") => {
                        partial.pitch_rad = f;
                        partial.orientation = Quaternion::from_rpy(
                            partial.roll_rad,
                            partial.pitch_rad,
                            partial.yaw_rad,
                        );
                        updated = true;
                    }
                    ("lemnos.orientation", "yaw") => {
                        partial.yaw_rad = f;
                        partial.orientation = Quaternion::from_rpy(
                            partial.roll_rad,
                            partial.pitch_rad,
                            partial.yaw_rad,
                        );
                        updated = true;
                    }
                    ("lemnos.magnetometer", "magnetic_field.x") => {
                        partial.mag_ut.x = f * 1e6;
                        updated = true;
                    }
                    ("lemnos.magnetometer", "magnetic_field.y") => {
                        partial.mag_ut.y = f * 1e6;
                        updated = true;
                    }
                    ("lemnos.magnetometer", "magnetic_field.z") => {
                        partial.mag_ut.z = f * 1e6;
                        updated = true;
                    }
                    _ => {}
                }
                *partial
            };
            if updated {
                imu.publish_sample_at(sample_copy, timestamp_ns, now);
            }
        }
    }

    /// Update connection state for all slots associated with `endpoint`.
    pub fn set_endpoint_connected(&self, endpoint: &str, connected: bool) {
        if let Ok(g) = self.pipelines_snap.read().map(|s| Arc::clone(&*s)) {
            for p in g.iter() {
                if self.endpoint_matches(&p.target, endpoint) {
                    p.set_connected(connected);
                }
            }
        }
        if let Ok(g) = self.imus_snap.read().map(|s| Arc::clone(&*s)) {
            for i in g.iter() {
                if self.endpoint_matches(&i.target, endpoint) {
                    i.set_connected(connected);
                }
            }
        }
        if let Ok(g) = self.sensors_snap.read().map(|s| Arc::clone(&*s)) {
            for s in g.iter() {
                if self.endpoint_matches(&s.target, endpoint) {
                    s.set_connected(connected);
                }
            }
        }
    }

    #[inline]
    fn target_matches(&self, target: &TargetSpec, endpoint: &str, resource_name: &str) -> bool {
        if !self.endpoint_matches(target, endpoint) {
            return false;
        }
        selector_matches(target.selector.as_deref(), resource_name)
    }

    /// Build a [`Signal<Value>`] for a named pipeline port.
    pub fn make_port_signal(
        self: &Arc<Self>,
        spec: &TargetSpec,
        pipeline_name: &str,
        port: &str,
    ) -> Signal<Value> {
        let state = self.get_or_create_pipeline(spec, pipeline_name);
        let slot = state.output_slot(port, self.stale_timeout());
        Signal::from_slot(
            format!("{}/{}/{}", spec.canonical_key(), pipeline_name, port),
            slot,
        )
    }
}

#[inline]
fn format_qualified_stack<'a>(
    resource_name: &str,
    field_name: &str,
    buf: &'a mut [u8; 160],
    cached_len: &mut Option<usize>,
) -> Option<&'a str> {
    let total = if let Some(len) = *cached_len {
        len
    } else {
        let r = resource_name.as_bytes();
        let f = field_name.as_bytes();
        let len = r.len() + 1 + f.len();
        if len > buf.len() {
            return None;
        }
        buf[..r.len()].copy_from_slice(r);
        buf[r.len()] = b':';
        buf[r.len() + 1..len].copy_from_slice(f);
        *cached_len = Some(len);
        len
    };
    std::str::from_utf8(&buf[..total]).ok()
}
