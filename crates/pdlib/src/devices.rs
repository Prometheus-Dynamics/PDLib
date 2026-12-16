//! First-class device and pipeline handles (`Raze` / `VisionCamera`, `Pipeline`, `Imu`, `LedRing`, `Sensor`).
//!
//! Every constructor binds directly to the lazy process-global Orion runtime with zero
//! upfront `connect()` ceremony.

use crate::decode::decode_detections_json;
use crate::error::{Error, Result};
use crate::orion_worker::WorkerAction;
use crate::runtime::{ImuState, LedState, PipelineState, SensorState, global, is_simulated};
use crate::signal::{Sample, Signal, SignalStatus};
use crate::target::TargetSpec;
use crate::types::{
    ImuSample, LedPattern, PortInfo, PoseEstimate, Quaternion, TagDetection, Transform3d, Vec3,
};
use crate::value::Value;
use std::sync::Arc;
use std::time::Duration;

/// Vision camera / HeliOS Raze (or HeliOS ESP32) handle.
///
/// Construct directly with any IP, hostname, board ID, or friendly name:
/// ```no_run
/// use pdlib::Raze;
/// let cam = Raze::new("raze-front");
/// let pose = cam.robot_pose().get();
/// let reef = cam.pipeline("reef-loc");
/// ```
#[derive(Clone)]
pub struct Raze {
    spec: TargetSpec,
    default_pipeline: Arc<PipelineState>,
}

/// Alias for [`Raze`] for camera-generic code.
pub type VisionCamera = Raze;

impl Raze {
    /// Bind directly to a HeliOS Raze, ESP32 vision board, or camera target by IP,
    /// hostname, board ID, or friendly name. Starts the lazy runtime automatically.
    #[must_use]
    pub fn new(target: impl AsRef<str>) -> Self {
        let spec = TargetSpec::parse(target.as_ref());
        let default_pipeline = global().get_or_create_pipeline(&spec, "");
        Self {
            spec,
            default_pipeline,
        }
    }

    /// Original target identifier string.
    #[must_use]
    pub fn target(&self) -> &str {
        &self.spec.raw
    }

    /// Bind an explicit named pipeline (e.g. `"reef-loc"`, `"barge-loc"`, `"algae-detector"`).
    /// Multiple pipelines on the same board never collide.
    #[must_use]
    pub fn pipeline(&self, name: impl AsRef<str>) -> Pipeline {
        Pipeline::from_spec(self.spec.clone(), name.as_ref())
    }

    /// Default robot pose signal (latest pose from whichever localization pipeline is active).
    #[must_use]
    pub fn robot_pose(&self) -> Signal<PoseEstimate> {
        Signal::from_slot(
            format!("{}/pose", self.spec.canonical_key()),
            Arc::clone(&self.default_pipeline.pose),
        )
    }

    /// Default AprilTag detections signal.
    #[must_use]
    pub fn april_tags(&self) -> Signal<Vec<TagDetection>> {
        Signal::from_slot(
            format!("{}/tags", self.spec.canonical_key()),
            Arc::clone(&self.default_pipeline.tags),
        )
    }

    /// Borrow the latest default robot pose snapshot with zero allocations or clones.
    pub fn with_pose_latest<R>(
        &self,
        f: impl FnOnce(Option<&Sample<PoseEstimate>>, f64, SignalStatus) -> R,
    ) -> R {
        self.default_pipeline.pose.with_latest(|s, conn| {
            let (age, st) = self
                .default_pipeline
                .pose
                .age_and_status(s.map(|x| x.received_ns), conn);
            f(s, age, st)
        })
    }

    /// Borrow the latest default AprilTag detections snapshot with zero allocations or clones.
    pub fn with_tags_latest<R>(
        &self,
        f: impl FnOnce(Option<&Sample<Vec<TagDetection>>>, f64, SignalStatus) -> R,
    ) -> R {
        self.default_pipeline.tags.with_latest(|s, conn| {
            let (age, st) = self
                .default_pipeline
                .tags
                .age_and_status(s.map(|x| x.received_ns), conn);
            f(s, age, st)
        })
    }

    /// True if the latest detections contain fiducial `id`.
    #[must_use]
    pub fn has_tag(&self, id: i32) -> bool {
        self.default_pipeline
            .tags
            .with_latest(|s, _| s.is_some_and(|x| x.value.iter().any(|t| t.id == id)))
    }

    /// List available pipeline / graph names on this board.
    #[must_use]
    pub fn pipelines(&self) -> Vec<String> {
        if is_simulated() {
            let key = self.spec.canonical_key();
            let mut names: Vec<String> = global()
                .pipelines
                .read()
                .map(|g| {
                    g.keys()
                        .filter(|(k, p)| k == &key && !p.is_empty())
                        .map(|(_, p)| p.clone())
                        .collect()
                })
                .unwrap_or_default();
            names.sort();
            names.dedup();
            return names;
        }
        let Ok(val) = global().send_action(
            &self.spec,
            WorkerAction::ListPipelines {
                selector: self.spec.selector.clone(),
            },
        ) else {
            return Vec::new();
        };
        val.get("graphs")
            .and_then(serde_json::Value::as_array)
            .map(|arr| {
                arr.iter()
                    .filter_map(|item| {
                        item.as_str().map(str::to_owned).or_else(|| {
                            item.get("name")
                                .and_then(serde_json::Value::as_str)
                                .map(str::to_owned)
                        })
                    })
                    .collect()
            })
            .unwrap_or_default()
    }

    /// Activate / switch the board's active pipeline by name.
    pub fn switch_pipeline(&self, name: &str) -> Result<()> {
        if name.trim().is_empty() {
            return Err(Error::InvalidArgument("pipeline name is empty".into()));
        }
        if is_simulated() {
            if let Ok(mut g) = global().active_pipelines.write() {
                g.insert(self.spec.canonical_key(), name.to_owned());
            }
            return Ok(());
        }
        let _ = global().send_action(
            &self.spec,
            WorkerAction::ActivatePipeline {
                selector: self.spec.selector.clone(),
                name: name.to_owned(),
            },
        )?;
        Ok(())
    }

    /// Set the robot-to-camera mount transform (SI + FLU).
    pub fn set_mount(&self, mount: Transform3d) -> Result<()> {
        global().set_local_mount(&self.spec.canonical_key(), mount);
        if is_simulated() {
            return Ok(());
        }
        let _ = global().send_action(
            &self.spec,
            WorkerAction::SetMount {
                selector: self.spec.selector.clone(),
                mount,
            },
        )?;
        Ok(())
    }

    /// Current robot-to-camera mount transform.
    #[must_use]
    pub fn mount(&self) -> Transform3d {
        global().mount_for(&self.spec.canonical_key())
    }

    /// Pull the latest detections via synchronous `board.pipeline.detections` action
    /// (works on both Raze and ESP32 MCUs that don't stream `.detections`).
    pub fn query_detections(&self) -> Result<(Option<PoseEstimate>, Vec<TagDetection>)> {
        if is_simulated() {
            let pose = self.default_pipeline.pose.latest().map(|s| s.value);
            let tags = self
                .default_pipeline
                .tags
                .latest()
                .map(|s| s.value)
                .unwrap_or_default();
            return Ok((pose, tags));
        }
        let json = global().send_action(
            &self.spec,
            WorkerAction::QueryDetections {
                selector: self.spec.selector.clone(),
            },
        )?;
        let decoded = decode_detections_json(&json, 0, self.mount());
        Ok((decoded.robot_pose, decoded.tags))
    }

    /// True if the target endpoint is currently connected.
    #[must_use]
    pub fn is_connected(&self) -> bool {
        global().is_target_connected(&self.spec)
    }

    /// Wait up to `timeout` for the target endpoint to connect (optional helper).
    pub fn wait_connected(&self, timeout: Duration) -> bool {
        global().wait_connected(&self.spec, timeout)
    }
}

/// First-class handle to a specific Daedalus graph / pipeline on a target board.
///
/// Supports arbitrary custom Daedalus port outputs (`output("centroid_x")`, `ports()`)
/// as well as typed views (`pose()`, `pose_on("custom_pose")`, `april_tags()`,
/// `april_tags_on("tags")`) so multiple localization pipelines on one camera never collide.
#[derive(Clone)]
pub struct Pipeline {
    spec: TargetSpec,
    name: String,
    state: Arc<PipelineState>,
}

impl Pipeline {
    /// Bind directly to `(target, pipeline_name)`.
    #[must_use]
    pub fn new(target: impl AsRef<str>, pipeline_name: impl AsRef<str>) -> Self {
        let spec = TargetSpec::parse(target.as_ref());
        Self::from_spec(spec, pipeline_name.as_ref())
    }

    fn from_spec(spec: TargetSpec, pipeline_name: &str) -> Self {
        let state = global().get_or_create_pipeline(&spec, pipeline_name);
        Self {
            spec,
            name: pipeline_name.to_owned(),
            state,
        }
    }

    /// Pipeline / graph name.
    #[must_use]
    pub fn name(&self) -> &str {
        &self.name
    }

    /// Target identifier string.
    #[must_use]
    pub fn target(&self) -> &str {
        &self.spec.raw
    }

    /// Generic typed signal for ANY custom Daedalus host output port on this pipeline.
    #[must_use]
    pub fn output(&self, port: impl AsRef<str>) -> Signal<Value> {
        let port_name = port.as_ref();
        let slot = self.state.output_slot(port_name, global().stale_timeout());
        Signal::from_slot(
            format!("{}/{}/{}", self.spec.canonical_key(), self.name, port_name),
            slot,
        )
    }

    /// Runtime introspection of output ports observed on this pipeline.
    #[must_use]
    pub fn ports(&self) -> Vec<PortInfo> {
        self.state.ports()
    }

    /// Default pose estimate output for *this* pipeline.
    #[must_use]
    pub fn pose(&self) -> Signal<PoseEstimate> {
        Signal::from_slot(
            format!("{}/{}/pose", self.spec.canonical_key(), self.name),
            Arc::clone(&self.state.pose),
        )
    }

    /// Typed pose estimate view reading from a custom output port name on this pipeline.
    #[must_use]
    pub fn pose_on(&self, port: impl AsRef<str>) -> Signal<PoseEstimate> {
        let port_name = port.as_ref();
        let slot = self
            .state
            .custom_pose_slot(port_name, global().stale_timeout());
        Signal::from_slot(
            format!("{}/{}/{}", self.spec.canonical_key(), self.name, port_name),
            slot,
        )
    }

    /// Default AprilTag detections output for *this* pipeline.
    #[must_use]
    pub fn april_tags(&self) -> Signal<Vec<TagDetection>> {
        Signal::from_slot(
            format!("{}/{}/tags", self.spec.canonical_key(), self.name),
            Arc::clone(&self.state.tags),
        )
    }

    /// Typed AprilTag detections view reading from a custom output port name on this pipeline.
    #[must_use]
    pub fn april_tags_on(&self, port: impl AsRef<str>) -> Signal<Vec<TagDetection>> {
        let port_name = port.as_ref();
        let slot = self
            .state
            .custom_tags_slot(port_name, global().stale_timeout());
        Signal::from_slot(
            format!("{}/{}/{}", self.spec.canonical_key(), self.name, port_name),
            slot,
        )
    }

    /// Borrow the latest default pose snapshot for this pipeline with zero allocations or clones.
    pub fn with_pose_latest<R>(
        &self,
        f: impl FnOnce(Option<&Sample<PoseEstimate>>, f64, SignalStatus) -> R,
    ) -> R {
        self.state.pose.with_latest(|s, conn| {
            let (age, st) = self
                .state
                .pose
                .age_and_status(s.map(|x| x.received_ns), conn);
            f(s, age, st)
        })
    }

    /// Borrow the latest pose snapshot from a custom output port with zero allocations or clones.
    pub fn with_pose_on_latest<R>(
        &self,
        port: &str,
        f: impl FnOnce(Option<&Sample<PoseEstimate>>, f64, SignalStatus) -> R,
    ) -> R {
        let mut cb = Some(f);
        if let Some(res) = self.state.with_custom_pose_slot(port, |slot| {
            slot.map(|slot| {
                let f = cb.take().expect("callback once");
                slot.with_latest(|s, conn| {
                    let (age, st) = slot.age_and_status(s.map(|x| x.received_ns), conn);
                    f(s, age, st)
                })
            })
        }) {
            return res;
        }
        // Cold path (first read of this custom port): register slot so future frames populate it,
        // and seed immediately if an output sample already arrived on `port`.
        let slot = self.state.custom_pose_slot(port, global().stale_timeout());
        if let Some((est, ts)) = self.state.with_output_slot(port, |oslot| {
            oslot.and_then(|s| {
                s.with_latest(|sample, _| {
                    let sample = sample?;
                    let json = sample.value.as_json();
                    crate::decode::parse_pose_estimate_value(&json, sample.timestamp_ns)
                        .map(|est| (est, sample.timestamp_ns))
                })
            })
        }) {
            slot.publish(est, ts);
        }
        let f = cb.take().expect("callback once");
        slot.with_latest(|s, conn| {
            let (age, st) = slot.age_and_status(s.map(|x| x.received_ns), conn);
            f(s, age, st)
        })
    }

    /// Borrow the latest AprilTag detections snapshot with zero allocations or clones.
    pub fn with_tags_latest<R>(
        &self,
        f: impl FnOnce(Option<&Sample<Vec<TagDetection>>>, f64, SignalStatus) -> R,
    ) -> R {
        self.state.tags.with_latest(|s, conn| {
            let (age, st) = self
                .state
                .tags
                .age_and_status(s.map(|x| x.received_ns), conn);
            f(s, age, st)
        })
    }

    /// Borrow the latest AprilTag detections from a custom output port with zero allocations or clones.
    pub fn with_tags_on_latest<R>(
        &self,
        port: &str,
        f: impl FnOnce(Option<&Sample<Vec<TagDetection>>>, f64, SignalStatus) -> R,
    ) -> R {
        let mut cb = Some(f);
        if let Some(res) = self.state.with_custom_tags_slot(port, |slot| {
            slot.map(|slot| {
                let f = cb.take().expect("callback once");
                slot.with_latest(|s, conn| {
                    let (age, st) = slot.age_and_status(s.map(|x| x.received_ns), conn);
                    f(s, age, st)
                })
            })
        }) {
            return res;
        }
        // Cold path (first read of this custom port): register slot and seed from any existing sample.
        let slot = self.state.custom_tags_slot(port, global().stale_timeout());
        let mount = global().mount_for(&self.spec.canonical_key());
        if let Some((tags, ts)) = self.state.with_output_slot(port, |oslot| {
            oslot.and_then(|s| {
                s.with_latest(|sample, _| {
                    let sample = sample?;
                    let json = sample.value.as_json();
                    crate::decode::parse_tags_value(&json, mount)
                        .map(|tags| (tags, sample.timestamp_ns))
                })
            })
        }) {
            slot.publish(tags, ts);
        }
        let f = cb.take().expect("callback once");
        slot.with_latest(|s, conn| {
            let (age, st) = slot.age_and_status(s.map(|x| x.received_ns), conn);
            f(s, age, st)
        })
    }

    /// Borrow the latest generic output port snapshot with zero allocations or clones.
    pub fn with_output_latest<R>(
        &self,
        port: &str,
        f: impl FnOnce(Option<&Sample<Value>>, f64, SignalStatus) -> R,
    ) -> R {
        self.state.with_output_slot(port, |slot| {
            if let Some(slot) = slot {
                slot.with_latest(|s, conn| {
                    let (age, st) = slot.age_and_status(s.map(|x| x.received_ns), conn);
                    f(s, age, st)
                })
            } else {
                let st = if self.state.pose.is_connected() {
                    SignalStatus::NotAvailable
                } else {
                    SignalStatus::Disconnected
                };
                f(None, f64::INFINITY, st)
            }
        })
    }

    /// True if this pipeline's latest detections contain fiducial `id`.
    #[must_use]
    pub fn has_tag(&self, id: i32) -> bool {
        self.state
            .tags
            .with_latest(|s, _| s.is_some_and(|x| x.value.iter().any(|t| t.id == id)))
    }

    /// Set a runtime parameter / node knob on this pipeline.
    pub fn set_param(&self, key: &str, value: impl Into<Value>) -> Result<()> {
        if key.trim().is_empty() {
            return Err(Error::InvalidArgument("parameter key is empty".into()));
        }
        let val = value.into();
        if let Ok(mut g) = self.state.params.write() {
            g.insert(key.to_owned(), val.clone());
        }
        if is_simulated() {
            return Ok(());
        }
        let _ = global().send_action(
            &self.spec,
            WorkerAction::SetParam {
                selector: self.spec.selector.clone(),
                pipeline: self.name.clone(),
                key: key.to_owned(),
                value: val,
            },
        )?;
        Ok(())
    }

    /// Activate this pipeline on the target board.
    pub fn activate(&self) -> Result<()> {
        if self.name.trim().is_empty() {
            return Err(Error::InvalidArgument("pipeline name is empty".into()));
        }
        if is_simulated() {
            if let Ok(mut g) = global().active_pipelines.write() {
                g.insert(self.spec.canonical_key(), self.name.clone());
            }
            return Ok(());
        }
        let _ = global().send_action(
            &self.spec,
            WorkerAction::ActivatePipeline {
                selector: self.spec.selector.clone(),
                name: self.name.clone(),
            },
        )?;
        Ok(())
    }

    /// Fire a one-shot trigger or state value onto an Orion/Daedalus graph topic
    /// (e.g. `"trigger.mapping.reset"`, `"trigger.mapping.pause"`) via HeliOS `board.pipeline.trigger`.
    pub fn trigger(&self, topic: &str, value: impl Into<Value>) -> Result<()> {
        let topic = topic.trim();
        if topic.is_empty() {
            return Err(Error::InvalidArgument("trigger topic is empty".into()));
        }
        let val = value.into();
        if is_simulated() {
            if let Ok(mut g) = global().last_triggers.write() {
                g.insert((self.spec.canonical_key(), topic.to_owned()), val);
            }
            return Ok(());
        }
        let _ = global().send_action(
            &self.spec,
            WorkerAction::TriggerPipeline {
                selector: self.spec.selector.clone(),
                topic: topic.to_owned(),
                value: val,
            },
        )?;
        Ok(())
    }

    /// True if the target endpoint is currently connected.
    #[must_use]
    pub fn is_connected(&self) -> bool {
        global().is_target_connected(&self.spec)
    }
}

/// IMU handle (SystemCore, HeliOS Raze, HeliOS ESP32, or direct `lemnos.imu`).
#[derive(Clone)]
pub struct Imu {
    spec: TargetSpec,
    state: Arc<ImuState>,
}

impl Imu {
    /// Bind directly to an IMU on `target` (e.g. `"systemcore"`, `"raze-front"`, `"172.31.209.217"`).
    #[must_use]
    pub fn new(target: impl AsRef<str>) -> Self {
        let spec = TargetSpec::parse(target.as_ref());
        let state = global().get_or_create_imu(&spec);
        Self { spec, state }
    }

    /// Full timestamped [`ImuSample`] signal.
    #[must_use]
    pub fn sample(&self) -> Signal<ImuSample> {
        Signal::from_slot(
            format!("{}/imu", self.spec.canonical_key()),
            Arc::clone(&self.state.sample),
        )
    }

    /// Unit quaternion orientation signal in FLU.
    #[must_use]
    pub fn orientation(&self) -> Signal<Quaternion> {
        self.state.enable_sub_signals();
        Signal::from_slot(
            format!("{}/imu/orientation", self.spec.canonical_key()),
            Arc::clone(&self.state.orientation),
        )
    }

    /// Linear acceleration signal (`m/s^2`, FLU).
    #[must_use]
    pub fn accel(&self) -> Signal<Vec3> {
        self.state.enable_sub_signals();
        Signal::from_slot(
            format!("{}/imu/accel", self.spec.canonical_key()),
            Arc::clone(&self.state.accel),
        )
    }

    /// Angular velocity signal (`rad/s`, FLU).
    #[must_use]
    pub fn gyro(&self) -> Signal<Vec3> {
        self.state.enable_sub_signals();
        Signal::from_slot(
            format!("{}/imu/gyro", self.spec.canonical_key()),
            Arc::clone(&self.state.gyro),
        )
    }

    /// Magnetic field signal (`uT`, FLU).
    #[must_use]
    pub fn mag(&self) -> Signal<Vec3> {
        self.state.enable_sub_signals();
        Signal::from_slot(
            format!("{}/imu/mag", self.spec.canonical_key()),
            Arc::clone(&self.state.mag),
        )
    }

    /// Borrow the latest IMU sample snapshot with zero allocations or clones.
    pub fn with_sample_latest<R>(
        &self,
        f: impl FnOnce(Option<&Sample<ImuSample>>, f64, SignalStatus) -> R,
    ) -> R {
        self.state.sample.with_latest(|s, conn| {
            let (age, st) = self
                .state
                .sample
                .age_and_status(s.map(|x| x.received_ns), conn);
            f(s, age, st)
        })
    }

    /// Reported IMU update rate in Hz.
    #[must_use]
    pub fn rate_hz(&self) -> f64 {
        self.state
            .sample
            .with_latest(|s, _| s.map_or(0.0, |x| x.value.rate_hz))
    }

    /// Zero the yaw reference frame at the current heading.
    pub fn zero_yaw(&self) -> Result<()> {
        self.state.zero_yaw();
        Ok(())
    }

    /// True if the target endpoint is currently connected.
    #[must_use]
    pub fn is_connected(&self) -> bool {
        global().is_target_connected(&self.spec)
    }
}

/// LED ring / indicator handle (Raze 16-LED ring or ESP32 onboard LED).
#[derive(Clone)]
pub struct LedRing {
    spec: TargetSpec,
    state: Arc<LedState>,
}

impl LedRing {
    /// Bind directly to the LED ring / indicator on `target`.
    #[must_use]
    pub fn new(target: impl AsRef<str>) -> Self {
        let spec = TargetSpec::parse(target.as_ref());
        let state = global().get_or_create_led(&spec);
        Self { spec, state }
    }

    /// Command a pattern to the LED ring.
    pub fn set(&self, pattern: LedPattern) -> Result<()> {
        if let Ok(mut g) = self.state.pattern.write() {
            *g = pattern;
        }
        let brightness = self.brightness();
        if is_simulated() {
            return Ok(());
        }
        let _ = global().send_action(
            &self.spec,
            WorkerAction::SetLed {
                selector: self.spec.selector.clone(),
                pattern,
                brightness,
            },
        )?;
        Ok(())
    }

    /// Turn all LEDs off.
    pub fn off(&self) -> Result<()> {
        self.set(LedPattern::Off)
    }

    /// Play, queue, interrupt, or clear a named on-device LED animation via HeliOS `led.queue`.
    ///
    /// Supported `mode` values: `"replace"`, `"queue"`, `"interrupt"`, `"once"`, `"clear"`.
    /// `priority` is `0..=100` (default `50`); `duration_ms == 0` uses the animation's default cycle.
    pub fn play_animation(
        &self,
        animation: &str,
        mode: &str,
        priority: u8,
        duration_ms: u32,
    ) -> Result<()> {
        let mode = mode.trim();
        let mode = if mode.is_empty() { "queue" } else { mode };
        let anim = animation.trim();
        if !mode.eq_ignore_ascii_case("clear") && anim.is_empty() {
            return Err(Error::InvalidArgument("animation name is empty".into()));
        }
        if let Ok(mut g) = self.state.last_animation.write() {
            *g = if mode.eq_ignore_ascii_case("clear") {
                None
            } else {
                Some(anim.to_owned())
            };
        }
        let brightness = self.brightness();
        if is_simulated() {
            return Ok(());
        }
        let _ = global().send_action(
            &self.spec,
            WorkerAction::PlayLedAnimation {
                selector: self.spec.selector.clone(),
                animation: anim.to_owned(),
                mode: mode.to_owned(),
                priority: priority.min(100),
                duration_ms,
                brightness,
            },
        )?;
        Ok(())
    }

    /// Release any PDLib/API LED override so the board returns to graph-driven / default animations
    /// (HeliOS `led.release`).
    pub fn release(&self) -> Result<()> {
        if let Ok(mut g) = self.state.last_animation.write() {
            *g = None;
        }
        if is_simulated() {
            return Ok(());
        }
        let _ = global().send_action(
            &self.spec,
            WorkerAction::ReleaseLed {
                selector: self.spec.selector.clone(),
            },
        )?;
        Ok(())
    }

    /// List available shipped and custom named LED animations on this board (HeliOS `led.animations`).
    pub fn animations(&self) -> Result<Vec<String>> {
        if is_simulated() {
            return Ok(vec![
                "idle".to_owned(),
                "looking".to_owned(),
                "target".to_owned(),
                "tracking".to_owned(),
                "mapping".to_owned(),
                "ml_detect".to_owned(),
                "calibrating".to_owned(),
                "capture_ok".to_owned(),
                "prometheus".to_owned(),
                "fault".to_owned(),
                "illuminate".to_owned(),
                "off".to_owned(),
            ]);
        }
        let val = global().send_action(
            &self.spec,
            WorkerAction::ListLedAnimations {
                selector: self.spec.selector.clone(),
            },
        )?;
        let names = val
            .get("animations")
            .and_then(serde_json::Value::as_array)
            .map(|arr| {
                arr.iter()
                    .filter_map(|item| {
                        item.as_str().map(str::to_owned).or_else(|| {
                            item.get("name")
                                .and_then(serde_json::Value::as_str)
                                .map(str::to_owned)
                        })
                    })
                    .collect()
            })
            .unwrap_or_default();
        Ok(names)
    }

    /// Set brightness scale (`0.0..=1.0`) and re-apply the current pattern.
    pub fn set_brightness(&self, brightness: f64) -> Result<()> {
        let clamped = brightness.clamp(0.0, 1.0);
        if let Ok(mut g) = self.state.brightness.write() {
            *g = clamped;
        }
        let pat = self.pattern();
        self.set(pat)
    }

    /// Current brightness (`0.0..=1.0`).
    #[must_use]
    pub fn brightness(&self) -> f64 {
        self.state.brightness.read().map(|g| *g).unwrap_or(1.0)
    }

    /// Last commanded pattern.
    #[must_use]
    pub fn pattern(&self) -> LedPattern {
        self.state
            .pattern
            .read()
            .map(|g| *g)
            .unwrap_or(LedPattern::Off)
    }

    /// True if the target endpoint is currently connected.
    #[must_use]
    pub fn is_connected(&self) -> bool {
        global().is_target_connected(&self.spec)
    }
}

/// Dynamic handle for ANY `lemnos.*` device or board scalar telemetry source.
#[derive(Clone)]
pub struct Sensor {
    spec: TargetSpec,
    state: Arc<SensorState>,
}

impl Sensor {
    /// Bind directly to any `lemnos.*` device or board target (e.g. `"lemnos.power"`,
    /// `"lemnos.cpu-thermal"`, `"172.31.209.217/lemnos.power"`, `"127.0.0.1:9210/esp32-p4"`).
    #[must_use]
    pub fn new(target: impl AsRef<str>) -> Self {
        let spec = TargetSpec::parse(target.as_ref());
        let state = global().get_or_create_sensor(&spec);
        Self { spec, state }
    }

    /// Borrow the latest numeric scalar sample snapshot with zero allocations or clones.
    pub fn with_scalar_latest<R>(
        &self,
        field: &str,
        f: impl FnOnce(Option<&Sample<f64>>, f64, SignalStatus) -> R,
    ) -> R {
        self.state.with_scalar_slot(field, |slot| {
            if let Some(slot) = slot {
                slot.with_latest(|s, conn| {
                    let (age, st) = slot.age_and_status(s.map(|x| x.received_ns), conn);
                    f(s, age, st)
                })
            } else {
                let st = if self.is_connected() {
                    SignalStatus::NotAvailable
                } else {
                    SignalStatus::Disconnected
                };
                f(None, f64::INFINITY, st)
            }
        })
    }

    /// Numeric scalar signal for `field` (e.g. `"bus_voltage"`, `"temperature"`, `"fps"`).
    #[must_use]
    pub fn scalar(&self, field: impl AsRef<str>) -> Signal<f64> {
        let f = field.as_ref();
        let slot = self.state.scalar_slot(f, global().stale_timeout());
        Signal::from_slot(format!("{}/{}", self.spec.canonical_key(), f), slot)
    }

    /// Dynamic [`Value`] signal for `field`.
    #[must_use]
    pub fn value(&self, field: impl AsRef<str>) -> Signal<Value> {
        let f = field.as_ref();
        let slot = self.state.value_slot(f, global().stale_timeout());
        Signal::from_slot(format!("{}/{}", self.spec.canonical_key(), f), slot)
    }

    /// Runtime list of fields observed on this sensor.
    #[must_use]
    pub fn fields(&self) -> Vec<String> {
        self.state.fields()
    }

    /// Write a control item on a Lemnos device (`lemnos.<dev>.set`).
    pub fn set(&self, field: &str, value: impl Into<Value>) -> Result<()> {
        if field.trim().is_empty() {
            return Err(Error::InvalidArgument("field name is empty".into()));
        }
        let val = value.into();
        if let Ok(mut g) = self.state.set_values.write() {
            g.insert(field.to_owned(), val.clone());
        }
        if is_simulated() {
            return Ok(());
        }
        let _ = global().send_action(
            &self.spec,
            WorkerAction::SetSensor {
                selector: self.spec.selector.clone(),
                field: field.to_owned(),
                value: val,
            },
        )?;
        Ok(())
    }

    /// True if the target endpoint is currently connected.
    #[must_use]
    pub fn is_connected(&self) -> bool {
        global().is_target_connected(&self.spec)
    }
}
