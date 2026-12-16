//! Live simulated camera bridge (`SimCamera`) for driving real/virtual `helios-sim`
//! Orion nodes from WPILib / desktop simulation (and deterministic `use_simulated()` tests).
//!
//! Robot code connects to a running `helios-sim` node via normal [`crate::Raze`] /
//! [`crate::Pipeline`] handles (e.g. `"127.0.0.1:9210"` or `"sim-cam-1"`) with zero
//! code changes, while simulation code drives the virtual robot pose, camera mount/pose,
//! and sensor/lens configuration via [`SimCamera`]:
//!
//! - `sim.robot_pose` (or `<resource>.sim.robot_pose`) — robot field pose in SI + FLU
//! - `sim.camera_pose` (or `<resource>.sim.camera_pose`) — camera mount/world pose in SI + FLU
//! - `sim.sensor_config` (or `<resource>.sim.sensor_config`) — resolution, FPS, HFOV, lens model,
//!   exposure, gain, and scene identifier.

use crate::devices::Raze;
use crate::error::{Error, Result};
use crate::orion_worker::load_operator_identity;
use crate::runtime::{Runtime, global, is_simulated};
use crate::signal::monotonic_now_ns;
use crate::sim_bundle::{ManagedSimCamera, SimLaunchOptions};
use crate::target::{TargetSpec, selector_matches};
use crate::types::{Pose3d, Quaternion, Transform3d, Vec3};
use orion::topics::{Field, FieldId, FieldType, OnSubscribe, Publisher, SampleTime, TopicDecl};
use orion::{Address, Options, Orion, Patience, Roles};
use serde::{Deserialize, Serialize};
use std::collections::HashMap;
use std::io::Write as _;
use std::mem::DropGuard;
use std::sync::atomic::{AtomicBool, Ordering};
use std::sync::{Arc, Condvar, Mutex, mpsc};
use std::thread;
use std::time::Duration;

const SIM_JSON_FIELDS: [Field<'static>; 1] = [Field {
    name: "json",
    ty: FieldType::Text,
    unit: "",
    type_name: "",
}];

const SIM_MAX_PAYLOAD: u32 = 8 * 1024;
const SIM_HISTORY: u32 = 4;

/// Live sensor, lens, and scene configuration for a virtual `helios-sim` camera.
#[derive(Clone, Debug, PartialEq, Serialize, Deserialize)]
pub struct SimSensorConfig {
    /// Image width in pixels (e.g. `1280`).
    pub width: u32,
    /// Image height in pixels (e.g. `800`).
    pub height: u32,
    /// Target frame rate in Hz (e.g. `60.0` or `120.0`).
    pub fps: f64,
    /// Horizontal field of view in degrees (e.g. `75.0`).
    pub hfov_deg: f64,
    /// Lens model (`"pinhole"` or `"fisheye"`).
    pub lens_model: String,
    /// Sensor exposure duration in microseconds (e.g. `1500.0`).
    pub exposure_us: f64,
    /// Analog/digital sensor gain in dB (e.g. `0.0`).
    pub gain_db: f64,
    /// Virtual scene / field identifier (e.g. `"frc2026_rebuilt"`).
    pub scene: String,
}

impl Default for SimSensorConfig {
    fn default() -> Self {
        Self {
            width: 1280,
            height: 800,
            fps: 60.0,
            hfov_deg: 75.0,
            lens_model: "pinhole".to_owned(),
            exposure_us: 1500.0,
            gain_db: 0.0,
            scene: "frc2026_rebuilt".to_owned(),
        }
    }
}

impl SimSensorConfig {
    /// Validate configuration parameters before publishing.
    pub fn validate(&self) -> Result<()> {
        if self.width == 0 || self.height == 0 {
            return Err(Error::InvalidArgument(
                "sensor width and height must be > 0".into(),
            ));
        }
        if !self.fps.is_finite() || self.fps <= 0.0 {
            return Err(Error::InvalidArgument(
                "sensor fps must be finite > 0".into(),
            ));
        }
        if !self.hfov_deg.is_finite() || self.hfov_deg <= 0.0 || self.hfov_deg >= 180.0 {
            return Err(Error::InvalidArgument(
                "sensor hfov_deg must be in (0, 180)".into(),
            ));
        }
        if !self.exposure_us.is_finite() || self.exposure_us < 0.0 {
            return Err(Error::InvalidArgument(
                "sensor exposure_us must be finite >= 0".into(),
            ));
        }
        if !self.gain_db.is_finite() {
            return Err(Error::InvalidArgument(
                "sensor gain_db must be finite".into(),
            ));
        }
        Ok(())
    }
}

enum SimPublishCmd {
    RobotPose {
        selector: Option<String>,
        pose: Pose3d,
        timestamp_ns: u64,
    },
    CameraPose {
        selector: Option<String>,
        pose: Pose3d,
        frame: &'static str,
        timestamp_ns: u64,
    },
    SensorConfig {
        selector: Option<String>,
        config: SimSensorConfig,
        timestamp_ns: u64,
    },
}

/// Pooled background Orion publisher worker for driving one `helios-sim` endpoint at 50–200+ Hz.
pub struct SimEndpointHandle {
    endpoint: String,
    tx: mpsc::Sender<SimPublishCmd>,
    connected: Arc<AtomicBool>,
    conn_notify: Arc<(Mutex<bool>, Condvar)>,
}

impl SimEndpointHandle {
    /// Spawn a dedicated low-latency Orion publisher worker for `endpoint`.
    #[must_use]
    pub fn spawn(endpoint: String, runtime: Arc<Runtime>) -> Arc<Self> {
        let (tx, rx) = mpsc::channel();
        let connected = Arc::new(AtomicBool::new(false));
        let conn_notify = Arc::new((Mutex::new(false), Condvar::new()));

        let ep_clone = endpoint.clone();
        let conn_clone = Arc::clone(&connected);
        let notify_clone = Arc::clone(&conn_notify);

        let _ = thread::Builder::new()
            .name(format!("pdlib-sim-{ep_clone}"))
            .spawn(move || {
                sim_worker_loop(ep_clone, runtime, rx, conn_clone, notify_clone);
            });

        Arc::new(Self {
            endpoint,
            tx,
            connected,
            conn_notify,
        })
    }

    #[must_use]
    pub fn is_connected(&self) -> bool {
        self.connected.load(Ordering::Acquire)
    }

    pub fn wait_connected(&self, timeout: Duration) -> bool {
        if self.is_connected() {
            return true;
        }
        let (lock, cv) = &*self.conn_notify;
        let Ok(guard) = lock.lock() else {
            return self.is_connected();
        };
        if *guard {
            return true;
        }
        let Ok((guard, _)) = cv.wait_timeout_while(guard, timeout, |c| !*c) else {
            return self.is_connected();
        };
        *guard
    }

    fn send(&self, cmd: SimPublishCmd) -> Result<()> {
        self.tx.send(cmd).map_err(|_| {
            Error::Disconnected(format!(
                "sim publisher worker stopped for {}",
                self.endpoint
            ))
        })
    }
}

fn set_sim_conn(flag: &AtomicBool, notify: &(Mutex<bool>, Condvar), state: bool) {
    flag.store(state, Ordering::Release);
    if let Ok(mut g) = notify.0.lock() {
        *g = state;
        notify.1.notify_all();
    }
}

fn declare_sim_topic(orion: &Orion, name: &str) -> Option<Publisher> {
    let decl_latest = TopicDecl {
        name,
        fields: &SIM_JSON_FIELDS,
        history: SIM_HISTORY,
        expiry_ms: 0,
        max_payload: SIM_MAX_PAYLOAD,
        on_subscribe: OnSubscribe::Latest,
    };
    match orion.declare(&decl_latest) {
        Ok(p) => Some(p),
        Err(_) => {
            let decl_live = TopicDecl {
                on_subscribe: OnSubscribe::FromNow,
                ..decl_latest
            };
            orion.declare(&decl_live).ok()
        }
    }
}

/// Format a `sim.robot_pose` JSON payload into `buf` (zero allocations when `buf` has capacity).
pub fn format_robot_pose_json(pose: Pose3d, timestamp_ns: u64, buf: &mut Vec<u8>) {
    buf.clear();
    let t = pose.translation;
    let q = pose.rotation;
    let _ = write!(
        buf,
        r#"{{"x":{},"y":{},"z":{},"qw":{},"qx":{},"qy":{},"qz":{},"translation":[{},{},{}],"quat":[{},{},{},{}],"timestamp_ns":{}}}"#,
        t.x, t.y, t.z, q.w, q.x, q.y, q.z, t.x, t.y, t.z, q.w, q.x, q.y, q.z, timestamp_ns
    );
}

/// Format a `sim.camera_pose` JSON payload into `buf` (zero allocations when `buf` has capacity).
pub fn format_camera_pose_json(pose: Pose3d, frame: &str, timestamp_ns: u64, buf: &mut Vec<u8>) {
    buf.clear();
    let t = pose.translation;
    let q = pose.rotation;
    let _ = write!(
        buf,
        r#"{{"x":{},"y":{},"z":{},"qw":{},"qx":{},"qy":{},"qz":{},"translation":[{},{},{}],"quat":[{},{},{},{}],"frame":"{}","timestamp_ns":{}}}"#,
        t.x, t.y, t.z, q.w, q.x, q.y, q.z, t.x, t.y, t.z, q.w, q.x, q.y, q.z, frame, timestamp_ns
    );
}

/// Format a `sim.sensor_config` JSON payload into `buf`.
pub fn format_sensor_config_json(config: &SimSensorConfig, timestamp_ns: u64, buf: &mut Vec<u8>) {
    buf.clear();
    let val = serde_json::json!({
        "width": config.width,
        "height": config.height,
        "fps": config.fps,
        "hfov_deg": config.hfov_deg,
        "lens_model": config.lens_model,
        "exposure_us": config.exposure_us,
        "gain_db": config.gain_db,
        "scene": config.scene,
        "timestamp_ns": timestamp_ns,
    });
    let _ = serde_json::to_writer(buf, &val);
}

fn sim_worker_loop(
    endpoint: String,
    runtime: Arc<Runtime>,
    rx: mpsc::Receiver<SimPublishCmd>,
    connected: Arc<AtomicBool>,
    conn_notify: Arc<(Mutex<bool>, Condvar)>,
) -> ! {
    let mut backoff = Duration::from_millis(200);
    let max_backoff = Duration::from_secs(5);
    let mut pending_robot: Option<SimPublishCmd> = None;
    let mut pending_camera: Option<SimPublishCmd> = None;
    let mut pending_sensor: Option<SimPublishCmd> = None;
    let mut scratch_buf: Vec<u8> = Vec::with_capacity(512);

    loop {
        // Coalesce latest state while disconnected so initial values publish immediately on connect.
        while let Ok(cmd) = rx.try_recv() {
            match cmd {
                SimPublishCmd::RobotPose { .. } => pending_robot = Some(cmd),
                SimPublishCmd::CameraPose { .. } => pending_camera = Some(cmd),
                SimPublishCmd::SensorConfig { .. } => pending_sensor = Some(cmd),
            }
        }

        let addr: Address = match endpoint.parse() {
            Ok(a) => a,
            Err(e) => {
                tracing::warn!("pdlib sim invalid address {endpoint}: {e}");
                thread::sleep(max_backoff);
                continue;
            }
        };

        let (client_name, key_path) = runtime
            .config
            .read()
            .map(|c| (c.client_name.clone(), c.operator_key_path.clone()))
            .unwrap_or_else(|_| ("pdlib".to_owned(), None));

        let identity = if matches!(addr, Address::Local(_)) {
            None
        } else {
            load_operator_identity(key_path.as_deref())
        };

        let options = Options {
            roles: Roles::CLIENT,
            identity,
            max_frame: 64 * 1024,
            timeout: Duration::from_secs(4),
            patience: Patience::Within(Duration::from_secs(2)),
            ..Options::default()
        };

        let sim_client_name = format!("{client_name}-sim");
        let orion = match Orion::connect_with(&addr, &sim_client_name, options) {
            Ok(o) => o,
            Err(err) => {
                tracing::debug!("pdlib sim connect to {endpoint} failed: {err}");
                set_sim_conn(&connected, &conn_notify, false);
                thread::sleep(backoff);
                backoff = (backoff * 2).min(max_backoff);
                continue;
            }
        };

        backoff = Duration::from_millis(200);
        set_sim_conn(&connected, &conn_notify, true);
        let _conn_guard = DropGuard::new((), |()| {
            set_sim_conn(&connected, &conn_notify, false);
        });

        let discovered_resources: Vec<String> = orion
            .resources("")
            .map(|list| list.into_iter().map(|r| r.name).collect())
            .unwrap_or_default();

        let mut pubs: HashMap<String, Option<Publisher>> = HashMap::new();

        // Flush any coalesced initial commands set prior to connection.
        for initial in [
            pending_sensor.take(),
            pending_camera.take(),
            pending_robot.take(),
        ]
        .into_iter()
        .flatten()
        {
            if !publish_sim_cmd(
                &orion,
                &discovered_resources,
                &mut pubs,
                initial,
                &mut scratch_buf,
            ) {
                break;
            }
        }

        'session: loop {
            match rx.recv_timeout(Duration::from_millis(50)) {
                Ok(cmd) => {
                    if !publish_sim_cmd(
                        &orion,
                        &discovered_resources,
                        &mut pubs,
                        cmd,
                        &mut scratch_buf,
                    ) {
                        break 'session;
                    }
                    // Drain any queued burst immediately before sleeping again.
                    while let Ok(more) = rx.try_recv() {
                        if !publish_sim_cmd(
                            &orion,
                            &discovered_resources,
                            &mut pubs,
                            more,
                            &mut scratch_buf,
                        ) {
                            break 'session;
                        }
                    }
                }
                Err(mpsc::RecvTimeoutError::Timeout) => {
                    if let Err(e) = orion.pump(Duration::ZERO)
                        && e.is_lost()
                    {
                        break 'session;
                    }
                }
                Err(mpsc::RecvTimeoutError::Disconnected) => {
                    break 'session;
                }
            }
        }

        drop(_conn_guard);
        thread::sleep(backoff);
    }
}

fn publish_sim_cmd(
    orion: &Orion,
    discovered: &[String],
    pubs: &mut HashMap<String, Option<Publisher>>,
    cmd: SimPublishCmd,
    buf: &mut Vec<u8>,
) -> bool {
    let (selector, suffix, ts_ns) = match &cmd {
        SimPublishCmd::RobotPose {
            selector,
            pose,
            timestamp_ns,
        } => {
            format_robot_pose_json(*pose, *timestamp_ns, buf);
            (selector.as_deref(), "sim.robot_pose", *timestamp_ns)
        }
        SimPublishCmd::CameraPose {
            selector,
            pose,
            frame,
            timestamp_ns,
        } => {
            format_camera_pose_json(*pose, frame, *timestamp_ns, buf);
            (selector.as_deref(), "sim.camera_pose", *timestamp_ns)
        }
        SimPublishCmd::SensorConfig {
            selector,
            config,
            timestamp_ns,
        } => {
            format_sensor_config_json(config, *timestamp_ns, buf);
            (selector.as_deref(), "sim.sensor_config", *timestamp_ns)
        }
    };

    let sample_time = SampleTime::from_nanos(ts_ns);
    let mut topic_names: [Option<String>; 2] = [None, None];
    if let Some(sel) = selector {
        let prefix = discovered
            .iter()
            .find(|r| selector_matches(Some(sel), r.as_str()))
            .map_or(sel, String::as_str);
        topic_names[0] = Some(format!("{prefix}.{suffix}"));
        topic_names[1] = Some(suffix.to_owned());
    } else {
        topic_names[0] = Some(suffix.to_owned());
    }

    for topic in topic_names.into_iter().flatten() {
        let entry = pubs
            .entry(topic.clone())
            .or_insert_with(|| declare_sim_topic(orion, &topic));
        if let Some(publisher) = entry.as_mut()
            && let Err(err) = publisher.publish(FieldId(0), sample_time, buf.as_slice())
            && matches!(err, orion::topics::TopicError::Client(ref c) if c.is_lost())
        {
            return false;
        }
    }
    true
}

fn validate_pose(x: f64, y: f64, z: f64, qw: f64, qx: f64, qy: f64, qz: f64) -> Result<Pose3d> {
    if !(x.is_finite()
        && y.is_finite()
        && z.is_finite()
        && qw.is_finite()
        && qx.is_finite()
        && qy.is_finite()
        && qz.is_finite())
    {
        return Err(Error::InvalidArgument(
            "pose coordinates and quaternion must be finite".into(),
        ));
    }
    let norm_sq = qw * qw + qx * qx + qy * qy + qz * qz;
    if norm_sq <= 1e-18 {
        return Err(Error::InvalidArgument(
            "quaternion norm must be non-zero".into(),
        ));
    }
    Ok(Pose3d::new(
        Vec3::new(x, y, z),
        Quaternion::new(qw, qx, qy, qz).normalized(),
    ))
}

/// Live simulation control handle for a virtual `helios-sim` Orion camera node.
///
/// Connects to any running `helios-sim` Orion target by name or address (e.g.
/// `"sim-cam-1"`, `"127.0.0.1:9210"`, `"orion+tcp://127.0.0.1:9210"`) and publishes
/// robot field pose (`sim.robot_pose`), camera pose/mount (`sim.camera_pose`), and
/// sensor/lens config (`sim.sensor_config`) at robot-loop rates without blocking.
///
/// When [`crate::use_simulated()`] offline test mode is active, records all updates
/// deterministically into [`crate::SimWorld`] without opening sockets.
#[derive(Clone)]
pub struct SimCamera {
    spec: TargetSpec,
}

impl SimCamera {
    /// Bind a live simulation control bridge to `target` (e.g. `"sim-cam-1"` or `"127.0.0.1:9210"`).
    #[must_use]
    pub fn new(target: impl AsRef<str>) -> Self {
        let spec = TargetSpec::parse(target.as_ref());
        let _ = global().ensure_sim_endpoint(&spec);
        Self { spec }
    }

    /// Locate/verify/extract a `helios-sim` `.simbundle` (or extracted runtime directory),
    /// spawn `bin/helios-sim` on free localhost Orion/HTTP/Sim ports, wait for live Orion
    /// readiness, and return a managed [`ManagedSimCamera`] that terminates the child on drop.
    pub fn launch(options: SimLaunchOptions) -> Result<ManagedSimCamera> {
        ManagedSimCamera::launch(options)
    }

    /// Launch a managed local `helios-sim` instance named `name` with default FRC 2026 options
    /// and automatic bundle discovery.
    pub fn launch_default(name: impl Into<String>) -> Result<ManagedSimCamera> {
        ManagedSimCamera::launch(SimLaunchOptions::new(name))
    }

    /// Original target identifier string.
    #[must_use]
    pub fn target(&self) -> &str {
        &self.spec.raw
    }

    /// Convenience handle to read real vision outputs (`robot_pose`, `april_tags`, custom pipelines)
    /// from the same `helios-sim` camera device over Orion.
    #[must_use]
    pub fn raze(&self) -> Raze {
        Raze::new(&self.spec.raw)
    }

    /// Publish the simulated robot's 3D field pose (SI meters + unit quaternion in FLU)
    /// to Orion topic `sim.robot_pose`.
    #[allow(clippy::too_many_arguments)]
    pub fn set_robot_pose(
        &self,
        x: f64,
        y: f64,
        z: f64,
        qw: f64,
        qx: f64,
        qy: f64,
        qz: f64,
    ) -> Result<()> {
        let pose = validate_pose(x, y, z, qw, qx, qy, qz)?;
        self.set_robot_pose_3d(pose)
    }

    /// Publish the simulated robot's [`Pose3d`] field pose to Orion topic `sim.robot_pose`.
    pub fn set_robot_pose_3d(&self, pose: Pose3d) -> Result<()> {
        let ts_ns = monotonic_now_ns();
        let rt = global();
        if let Ok(mut g) = rt.sim_robot_poses.write() {
            g.insert(self.spec.canonical_key(), pose);
        }
        if is_simulated() {
            return Ok(());
        }
        let Some(ep) = rt.ensure_sim_endpoint(&self.spec) else {
            return Ok(());
        };
        ep.send(SimPublishCmd::RobotPose {
            selector: self.spec.selector.clone(),
            pose,
            timestamp_ns: ts_ns,
        })
    }

    /// Publish the simulated camera's 3D robot-to-camera mount (or world) pose (SI meters + FLU)
    /// to Orion topic `sim.camera_pose`.
    #[allow(clippy::too_many_arguments)]
    pub fn set_camera_pose(
        &self,
        x: f64,
        y: f64,
        z: f64,
        qw: f64,
        qx: f64,
        qy: f64,
        qz: f64,
    ) -> Result<()> {
        let pose = validate_pose(x, y, z, qw, qx, qy, qz)?;
        self.set_camera_pose_3d(pose)
    }

    /// Publish the simulated camera's [`Pose3d`] mount pose to Orion topic `sim.camera_pose`.
    pub fn set_camera_pose_3d(&self, pose: Pose3d) -> Result<()> {
        self.publish_camera_pose(pose, "robot")
    }

    /// Publish the simulated camera's [`Pose3d`] in world/field coordinates to `sim.camera_pose`.
    pub fn set_camera_pose_world(&self, pose: Pose3d) -> Result<()> {
        self.publish_camera_pose(pose, "world")
    }

    /// Publish the simulated camera's robot-to-camera [`Transform3d`] mount and update PDLib's
    /// local mount cache so tag `robot_to_tag` transforms stay in sync.
    pub fn set_camera_mount(&self, mount: Transform3d) -> Result<()> {
        global().set_local_mount(&self.spec.canonical_key(), mount);
        self.publish_camera_pose(mount.to_pose3d(), "robot")
    }

    fn publish_camera_pose(&self, pose: Pose3d, frame: &'static str) -> Result<()> {
        let ts_ns = monotonic_now_ns();
        let rt = global();
        if let Ok(mut g) = rt.sim_camera_poses.write() {
            g.insert(self.spec.canonical_key(), pose);
        }
        if is_simulated() {
            return Ok(());
        }
        let Some(ep) = rt.ensure_sim_endpoint(&self.spec) else {
            return Ok(());
        };
        ep.send(SimPublishCmd::CameraPose {
            selector: self.spec.selector.clone(),
            pose,
            frame,
            timestamp_ns: ts_ns,
        })
    }

    /// Publish live sensor, lens, and scene configuration to Orion topic `sim.sensor_config`.
    pub fn set_sensor_config(&self, config: &SimSensorConfig) -> Result<()> {
        config.validate()?;
        let ts_ns = monotonic_now_ns();
        let rt = global();
        if let Ok(mut g) = rt.sim_sensor_configs.write() {
            g.insert(self.spec.canonical_key(), config.clone());
        }
        if is_simulated() {
            return Ok(());
        }
        let Some(ep) = rt.ensure_sim_endpoint(&self.spec) else {
            return Ok(());
        };
        ep.send(SimPublishCmd::SensorConfig {
            selector: self.spec.selector.clone(),
            config: config.clone(),
            timestamp_ns: ts_ns,
        })
    }

    /// True if the `helios-sim` Orion publisher connection is up (or simulated target is connected).
    #[must_use]
    pub fn is_connected(&self) -> bool {
        global().is_sim_target_connected(&self.spec)
    }

    /// Wait up to `timeout` for the `helios-sim` Orion publisher connection to come up.
    pub fn wait_connected(&self, timeout: Duration) -> bool {
        global().wait_sim_connected(&self.spec, timeout)
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn formats_valid_sim_wire_json_payloads() {
        let mut buf = Vec::new();
        let robot = Pose3d::from_xyz_rpy(3.5, 2.1, 0.0, 0.0, 0.0, 0.5);
        format_robot_pose_json(robot, 123_456, &mut buf);
        let rp: serde_json::Value = serde_json::from_slice(&buf).expect("valid robot_pose json");
        assert!((rp["x"].as_f64().unwrap() - 3.5).abs() < 1e-12);
        assert!((rp["y"].as_f64().unwrap() - 2.1).abs() < 1e-12);
        assert_eq!(rp["translation"].as_array().unwrap().len(), 3);
        assert_eq!(rp["quat"].as_array().unwrap().len(), 4);
        assert_eq!(rp["timestamp_ns"], 123_456);

        let cam = Pose3d::from_xyz_rpy(0.25, 0.0, 0.55, 0.0, -0.2, 0.0);
        format_camera_pose_json(cam, "robot", 234_567, &mut buf);
        let cp: serde_json::Value = serde_json::from_slice(&buf).expect("valid camera_pose json");
        assert!((cp["x"].as_f64().unwrap() - 0.25).abs() < 1e-12);
        assert_eq!(cp["frame"], "robot");
        assert_eq!(cp["timestamp_ns"], 234_567);

        let cfg = SimSensorConfig {
            width: 1600,
            height: 1200,
            fps: 120.0,
            hfov_deg: 82.5,
            lens_model: "fisheye".to_owned(),
            exposure_us: 1200.0,
            gain_db: 3.5,
            scene: "frc2026_rebuilt".to_owned(),
        };
        format_sensor_config_json(&cfg, 345_678, &mut buf);
        let sc: serde_json::Value = serde_json::from_slice(&buf).expect("valid sensor_config json");
        assert_eq!(sc["width"], 1600);
        assert_eq!(sc["height"], 1200);
        assert_eq!(sc["fps"], 120.0);
        assert_eq!(sc["hfov_deg"], 82.5);
        assert_eq!(sc["lens_model"], "fisheye");
        assert_eq!(sc["exposure_us"], 1200.0);
        assert_eq!(sc["gain_db"], 3.5);
        assert_eq!(sc["scene"], "frc2026_rebuilt");
        assert_eq!(sc["timestamp_ns"], 345_678);
    }
}
