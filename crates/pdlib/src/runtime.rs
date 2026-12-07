//! Lazy process-global PDLib runtime: automatic endpoint pooling, signal routing,
//! optional configuration, and seamless live/simulated backend switching.

use crate::decode::{
    DecodedBoardFast, DecodedPipelineFrame, DecodedPortUpdate, parse_pose_estimate_value,
    parse_tags_value,
};
use crate::error::{Error, Result};
use crate::orion_worker::{EndpointHandle, WorkerAction};
use crate::signal::{DEFAULT_HISTORY, DEFAULT_STALE_TIMEOUT, Signal, SignalSlot};
use crate::target::{DEFAULT_LOCAL_SOCKET, TargetSpec, selector_matches};
use crate::types::{
    DeviceInfo, ImuSample, LedPattern, PortInfo, PoseEstimate, Quaternion, TagDetection,
    Transform3d, ValueType, Vec3,
};
use crate::value::Value;
use std::collections::HashMap;
use std::path::PathBuf;
use std::sync::atomic::{AtomicBool, Ordering};
use std::sync::{Arc, OnceLock, RwLock};
use std::time::Duration;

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

/// Shared state for one `(target, pipeline_name)` binding.
pub struct PipelineState {
    pub target: TargetSpec,
    pub pipeline_name: String,
    pub pose: Arc<SignalSlot<PoseEstimate>>,
    pub tags: Arc<SignalSlot<Vec<TagDetection>>>,
    pub outputs: RwLock<HashMap<String, Arc<SignalSlot<Value>>>>,
    pub port_types: RwLock<HashMap<String, ValueType>>,
    pub custom_poses: RwLock<HashMap<String, Arc<SignalSlot<PoseEstimate>>>>,
    pub custom_tags: RwLock<HashMap<String, Arc<SignalSlot<Vec<TagDetection>>>>>,
    pub params: RwLock<HashMap<String, Value>>,
}

impl PipelineState {
    fn new(target: TargetSpec, pipeline_name: String, stale_timeout: Duration) -> Self {
        Self {
            target,
            pipeline_name,
            pose: Arc::new(SignalSlot::new(DEFAULT_HISTORY, stale_timeout)),
            tags: Arc::new(SignalSlot::new(DEFAULT_HISTORY, stale_timeout)),
            outputs: RwLock::new(HashMap::new()),
            port_types: RwLock::new(HashMap::new()),
            custom_poses: RwLock::new(HashMap::new()),
            custom_tags: RwLock::new(HashMap::new()),
            params: RwLock::new(HashMap::new()),
        }
    }

    pub fn output_slot(&self, port: &str, stale_timeout: Duration) -> Arc<SignalSlot<Value>> {
        if let Ok(guard) = self.outputs.read()
            && let Some(slot) = guard.get(port)
        {
            return Arc::clone(slot);
        }
        let mut guard = self.outputs.write().expect("outputs lock");
        Arc::clone(
            guard
                .entry(port.to_owned())
                .or_insert_with(|| Arc::new(SignalSlot::new(DEFAULT_HISTORY, stale_timeout))),
        )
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
        Arc::clone(
            guard
                .entry(port.to_owned())
                .or_insert_with(|| Arc::new(SignalSlot::new(DEFAULT_HISTORY, stale_timeout))),
        )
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
        Arc::clone(
            guard
                .entry(port.to_owned())
                .or_insert_with(|| Arc::new(SignalSlot::new(DEFAULT_HISTORY, stale_timeout))),
        )
    }

    pub fn publish_port(
        &self,
        port: &str,
        value: Value,
        timestamp_ns: u64,
        mount: Transform3d,
        stale: Duration,
    ) {
        let update = DecodedPortUpdate {
            name: port.to_owned(),
            type_hint: Some(value.value_type()),
            value,
            timestamp_ns,
            is_trigger: true,
        };
        self.publish_port_update(&update, mount, stale);
    }

    pub fn publish_port_update(
        &self,
        update: &DecodedPortUpdate,
        mount: Transform3d,
        stale: Duration,
    ) {
        let vt = update
            .type_hint
            .unwrap_or_else(|| update.value.value_type());
        if let Ok(mut pt) = self.port_types.write() {
            pt.insert(update.name.clone(), vt);
        }
        let slot = self.output_slot(&update.name, stale);

        // Preserve strict per-port `sequence()` / `has_updated()` independence when processing
        // summary entries from `<resource>.outputs`'s `"ports"` map.
        let should_publish = if update.is_trigger {
            true
        } else {
            match slot.latest() {
                None => true,
                Some(prev) => {
                    (update.timestamp_ns > 0 && update.timestamp_ns > prev.timestamp_ns)
                        || prev.value != update.value
                }
            }
        };
        if !should_publish {
            return;
        }

        slot.publish(update.value.clone(), update.timestamp_ns);

        // Update any typed pose_on(port) / april_tags_on(port) bindings.
        let json = update.value.as_json();
        if let Ok(poses) = self.custom_poses.read()
            && let Some(pslot) = poses.get(&update.name)
            && let Some(est) = parse_pose_estimate_value(&json, update.timestamp_ns)
        {
            pslot.publish(est, update.timestamp_ns);
        }
        if let Ok(tags) = self.custom_tags.read()
            && let Some(tslot) = tags.get(&update.name)
            && let Some(det) = parse_tags_value(&json, mount)
        {
            tslot.publish(det, update.timestamp_ns);
        }
    }

    pub fn ports(&self) -> Vec<PortInfo> {
        let mut out: Vec<PortInfo> = self
            .port_types
            .read()
            .map(|g| {
                g.iter()
                    .map(|(k, &v)| PortInfo {
                        name: k.clone(),
                        value_type: v,
                    })
                    .collect()
            })
            .unwrap_or_default();
        out.sort_by(|a, b| a.name.cmp(&b.name));
        out
    }

    pub fn set_connected(&self, connected: bool) {
        self.pose.set_connected(connected);
        self.tags.set_connected(connected);
        if let Ok(guard) = self.outputs.read() {
            for slot in guard.values() {
                slot.set_connected(connected);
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
    pub yaw_offset_rad: RwLock<f64>,
    pub raw_yaw_rad: RwLock<f64>,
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
            yaw_offset_rad: RwLock::new(0.0),
            raw_yaw_rad: RwLock::new(0.0),
            latest_partial: RwLock::new(ImuSample::default()),
        }
    }

    pub fn publish_sample(&self, mut s: ImuSample, timestamp_ns: u64) {
        if let Ok(mut raw) = self.raw_yaw_rad.write() {
            *raw = s.yaw_rad;
        }
        let offset = self.yaw_offset_rad.read().map(|g| *g).unwrap_or(0.0);
        if offset.abs() > 1e-12 {
            s.yaw_rad -= offset;
            let q_off = Quaternion::from_rpy(0.0, 0.0, -offset);
            s.orientation = (q_off * s.orientation).normalized();
        }
        if let Ok(mut partial) = self.latest_partial.write() {
            *partial = s;
        }
        self.sample.publish(s, timestamp_ns);
        self.orientation.publish(s.orientation, timestamp_ns);
        self.accel.publish(s.accel_mps2, timestamp_ns);
        self.gyro.publish(s.gyro_radps, timestamp_ns);
        self.mag.publish(s.mag_ut, timestamp_ns);
    }

    pub fn zero_yaw(&self) {
        let raw = self.raw_yaw_rad.read().map(|g| *g).unwrap_or(0.0);
        if let Ok(mut off) = self.yaw_offset_rad.write() {
            *off = raw;
        }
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
}

impl LedState {
    fn new(target: TargetSpec) -> Self {
        Self {
            target,
            pattern: RwLock::new(LedPattern::Off),
            brightness: RwLock::new(1.0),
        }
    }
}

/// Shared state for a generic [`crate::Sensor`] target.
pub struct SensorState {
    pub target: TargetSpec,
    pub scalars: RwLock<HashMap<String, Arc<SignalSlot<f64>>>>,
    pub values: RwLock<HashMap<String, Arc<SignalSlot<Value>>>>,
    pub set_values: RwLock<HashMap<String, Value>>,
}

impl SensorState {
    fn new(target: TargetSpec) -> Self {
        Self {
            target,
            scalars: RwLock::new(HashMap::new()),
            values: RwLock::new(HashMap::new()),
            set_values: RwLock::new(HashMap::new()),
        }
    }

    pub fn scalar_slot(&self, field: &str, stale: Duration) -> Arc<SignalSlot<f64>> {
        if let Ok(g) = self.scalars.read()
            && let Some(s) = g.get(field)
        {
            return Arc::clone(s);
        }
        let mut g = self.scalars.write().expect("scalars lock");
        Arc::clone(
            g.entry(field.to_owned())
                .or_insert_with(|| Arc::new(SignalSlot::new(DEFAULT_HISTORY, stale))),
        )
    }

    pub fn value_slot(&self, field: &str, stale: Duration) -> Arc<SignalSlot<Value>> {
        if let Ok(g) = self.values.read()
            && let Some(s) = g.get(field)
        {
            return Arc::clone(s);
        }
        let mut g = self.values.write().expect("values lock");
        Arc::clone(
            g.entry(field.to_owned())
                .or_insert_with(|| Arc::new(SignalSlot::new(DEFAULT_HISTORY, stale))),
        )
    }

    pub fn publish_value(&self, field: &str, val: Value, timestamp_ns: u64, stale: Duration) {
        if let Some(f) = val.as_f64() {
            self.scalar_slot(field, stale).publish(f, timestamp_ns);
        }
        self.value_slot(field, stale).publish(val, timestamp_ns);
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
    pub simulated: AtomicBool,
    pub endpoints: RwLock<HashMap<String, Arc<EndpointHandle>>>,
    pub pipelines: RwLock<HashMap<(String, String), Arc<PipelineState>>>,
    pub imus: RwLock<HashMap<String, Arc<ImuState>>>,
    pub leds: RwLock<HashMap<String, Arc<LedState>>>,
    pub sensors: RwLock<HashMap<String, Arc<SensorState>>>,
    pub mounts: RwLock<HashMap<String, Transform3d>>,
    pub active_pipelines: RwLock<HashMap<String, String>>,
    pub sim_connected: RwLock<HashMap<String, bool>>,
    pub discovered: RwLock<HashMap<String, Vec<DeviceInfo>>>,
}

static GLOBAL_RUNTIME: OnceLock<Arc<Runtime>> = OnceLock::new();

/// Access the lazy process-global runtime (starts automatically, zero ceremony).
#[must_use]
pub fn global() -> &'static Arc<Runtime> {
    GLOBAL_RUNTIME.get_or_init(|| {
        Arc::new(Runtime {
            config: RwLock::new(Config::default()),
            simulated: AtomicBool::new(false),
            endpoints: RwLock::new(HashMap::new()),
            pipelines: RwLock::new(HashMap::new()),
            imus: RwLock::new(HashMap::new()),
            leds: RwLock::new(HashMap::new()),
            sensors: RwLock::new(HashMap::new()),
            mounts: RwLock::new(HashMap::new()),
            active_pipelines: RwLock::new(HashMap::new()),
            sim_connected: RwLock::new(HashMap::new()),
            discovered: RwLock::new(HashMap::new()),
        })
    })
}

/// Apply optional runtime configuration.
pub fn configure(cfg: Config) {
    if let Ok(mut guard) = global().config.write() {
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
    #[must_use]
    pub fn stale_timeout(&self) -> Duration {
        self.config
            .read()
            .map(|c| c.stale_timeout)
            .unwrap_or(DEFAULT_STALE_TIMEOUT)
    }

    /// Resolve the Orion endpoint URI for a parsed target.
    #[must_use]
    pub fn resolve_endpoint(&self, spec: &TargetSpec) -> String {
        if let Some(ref ep) = spec.endpoint {
            return ep.clone();
        }
        if let Ok(cfg) = self.config.read()
            && let Some(ref addr) = cfg.default_address
        {
            let parsed = TargetSpec::parse(addr);
            if let Some(ep) = parsed.endpoint {
                return ep;
            }
        }
        if let Ok(env_addr) = std::env::var("PDLIB_ADDRESS")
            && !env_addr.trim().is_empty()
        {
            let parsed = TargetSpec::parse(&env_addr);
            if let Some(ep) = parsed.endpoint {
                return ep;
            }
        }
        format!("unix:{DEFAULT_LOCAL_SOCKET}")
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

    pub fn get_or_create_pipeline(
        self: &Arc<Self>,
        spec: &TargetSpec,
        pipeline_name: &str,
    ) -> Arc<PipelineState> {
        let key = (spec.canonical_key(), pipeline_name.to_owned());
        let state = {
            let mut g = self.pipelines.write().expect("pipelines lock");
            Arc::clone(g.entry(key).or_insert_with(|| {
                Arc::new(PipelineState::new(
                    spec.clone(),
                    pipeline_name.to_owned(),
                    self.stale_timeout(),
                ))
            }))
        };
        let _ = self.ensure_endpoint(spec);
        state
    }

    pub fn get_or_create_imu(self: &Arc<Self>, spec: &TargetSpec) -> Arc<ImuState> {
        let key = spec.canonical_key();
        let state = {
            let mut g = self.imus.write().expect("imus lock");
            Arc::clone(
                g.entry(key)
                    .or_insert_with(|| Arc::new(ImuState::new(spec.clone(), self.stale_timeout()))),
            )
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
            Arc::clone(
                g.entry(key)
                    .or_insert_with(|| Arc::new(SensorState::new(spec.clone()))),
            )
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
        self.mounts
            .read()
            .ok()
            .and_then(|g| g.get(key).copied())
            .unwrap_or_else(Transform3d::identity)
    }

    pub fn set_local_mount(&self, key: &str, mount: Transform3d) {
        if let Ok(mut g) = self.mounts.write() {
            g.insert(key.to_owned(), mount);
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

    /// Route a decoded pipeline frame from `(endpoint, resource_name)` to all matching pipelines.
    pub fn route_pipeline_frame(
        &self,
        endpoint: &str,
        resource_name: &str,
        frame: &DecodedPipelineFrame,
    ) {
        let stale = self.stale_timeout();
        if let Some(ref graph) = frame.graph
            && let Ok(mut ap) = self.active_pipelines.write()
        {
            ap.insert(resource_name.to_owned(), graph.clone());
            ap.insert(endpoint.to_owned(), graph.clone());
        }

        let states: Vec<Arc<PipelineState>> = self
            .pipelines
            .read()
            .map(|g| g.values().cloned().collect())
            .unwrap_or_default();

        for state in states {
            if !self.target_matches(&state.target, endpoint, resource_name) {
                continue;
            }
            if !state.pipeline_name.is_empty() {
                match frame.graph.as_deref() {
                    Some(g) if g.eq_ignore_ascii_case(&state.pipeline_name) => {}
                    _ => continue,
                }
            }
            let mount = self.mount_for(&state.target.canonical_key());
            if let Some(ref pose) = frame.robot_pose {
                state.pose.publish(pose.clone(), frame.timestamp_ns);
            }
            if frame.has_detections {
                state.tags.publish(frame.tags.clone(), frame.timestamp_ns);
            }
            for update in &frame.ports {
                state.publish_port_update(update, mount, stale);
            }
        }
    }

    /// Route a decoded `<resource>.board_fast` message to matching IMUs, sensors, and pipelines.
    pub fn route_board_fast(&self, endpoint: &str, resource_name: &str, fast: &DecodedBoardFast) {
        let stale = self.stale_timeout();
        if let Some(imu_sample) = fast.imu {
            let imus: Vec<Arc<ImuState>> = self
                .imus
                .read()
                .map(|g| g.values().cloned().collect())
                .unwrap_or_default();
            for imu in imus {
                if self.target_matches(&imu.target, endpoint, resource_name) {
                    imu.publish_sample(imu_sample, fast.timestamp_ns);
                }
            }
        }
        if !fast.scalars.is_empty() {
            let sensors: Vec<Arc<SensorState>> = self
                .sensors
                .read()
                .map(|g| g.values().cloned().collect())
                .unwrap_or_default();
            for sensor in sensors {
                if self.target_matches(&sensor.target, endpoint, resource_name) {
                    for (k, v) in &fast.scalars {
                        sensor.publish_value(k, Value::Float(*v), fast.timestamp_ns, stale);
                    }
                }
            }
        }
        if let Some(ref pipe) = fast.pipeline {
            self.route_pipeline_frame(endpoint, resource_name, pipe);
        }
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
        let stale = self.stale_timeout();
        // Generic Sensor routing
        let sensors: Vec<Arc<SensorState>> = self
            .sensors
            .read()
            .map(|g| g.values().cloned().collect())
            .unwrap_or_default();
        for sensor in sensors {
            if self.target_matches(&sensor.target, endpoint, resource_name) {
                sensor.publish_value(field_name, val.clone(), timestamp_ns, stale);
                // Also expose `<resource>:<field>` form for multi-device queries
                let qualified = format!("{resource_name}:{field_name}");
                sensor.publish_value(&qualified, val.clone(), timestamp_ns, stale);
            }
        }

        // IMU fusion from lemnos.imu / lemnos.orientation / lemnos.magnetometer
        if matches!(
            resource_name,
            "lemnos.imu" | "lemnos.orientation" | "lemnos.magnetometer"
        ) && let Some(f) = val.as_f64()
        {
            let imus: Vec<Arc<ImuState>> = self
                .imus
                .read()
                .map(|g| g.values().cloned().collect())
                .unwrap_or_default();
            for imu in imus {
                let matches_ep = self.resolve_endpoint(&imu.target) == endpoint;
                if !matches_ep {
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
                    imu.publish_sample(sample_copy, timestamp_ns);
                }
            }
        }
    }

    /// Update connection state for all slots associated with `endpoint`.
    pub fn set_endpoint_connected(&self, endpoint: &str, connected: bool) {
        if let Ok(g) = self.pipelines.read() {
            for p in g.values() {
                if self.resolve_endpoint(&p.target) == endpoint {
                    p.set_connected(connected);
                }
            }
        }
        if let Ok(g) = self.imus.read() {
            for i in g.values() {
                if self.resolve_endpoint(&i.target) == endpoint {
                    i.set_connected(connected);
                }
            }
        }
        if let Ok(g) = self.sensors.read() {
            for s in g.values() {
                if self.resolve_endpoint(&s.target) == endpoint {
                    s.set_connected(connected);
                }
            }
        }
    }

    fn target_matches(&self, target: &TargetSpec, endpoint: &str, resource_name: &str) -> bool {
        if self.resolve_endpoint(target) != endpoint {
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
