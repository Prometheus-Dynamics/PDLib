//! Deterministic offline simulation backend (`pdlib::use_simulated()`).

use crate::runtime::{Runtime, global};
use crate::signal::monotonic_now_ns;
use crate::sim_live::SimSensorConfig;
use crate::target::TargetSpec;
use crate::types::{ImuSample, LedPattern, Pose3d, PoseEstimate, TagDetection};
use crate::value::Value;
use std::sync::Arc;
use std::sync::atomic::Ordering;

/// Handle to inject deterministic sensor/vision data and inspect commands in simulation mode.
#[derive(Clone)]
pub struct SimWorld {
    rt: Arc<Runtime>,
}

/// Enable deterministic simulation mode on the lazy global runtime and return a [`SimWorld`]
/// control handle. Never required in production robot code.
#[must_use]
pub fn use_simulated() -> SimWorld {
    let rt = Arc::clone(global());
    rt.simulated.store(true, Ordering::Release);
    let sim = SimWorld { rt };
    sim.reset();
    sim
}

impl SimWorld {
    /// Reset all simulated signals, connection flags, LED states, and parameters.
    pub fn reset(&self) {
        self.rt.clear_simulated_state();
    }

    /// Inject a [`PoseEstimate`] for `(target, pipeline)`.
    ///
    /// If `pipeline` is non-empty, updates both the named pipeline and the camera's default
    /// (`""`) pose signal if no separate pipeline filter excludes it.
    pub fn inject_pose(&self, target: &str, pipeline: &str, mut estimate: PoseEstimate) {
        let ts = if estimate.timestamp_ns == 0 {
            let now = monotonic_now_ns();
            estimate.timestamp_ns = now;
            now
        } else {
            estimate.timestamp_ns
        };
        let spec = TargetSpec::parse(target);
        let state = self.rt.get_or_create_pipeline(&spec, pipeline);
        state.pose.publish(estimate.clone(), ts);
        if !pipeline.is_empty() {
            let default_state = self.rt.get_or_create_pipeline(&spec, "");
            default_state.pose.publish(estimate, ts);
        }
    }

    /// Inject AprilTag detections for `(target, pipeline)`.
    pub fn inject_tags(
        &self,
        target: &str,
        pipeline: &str,
        tags: Vec<TagDetection>,
        timestamp_ns: u64,
    ) {
        let ts = if timestamp_ns == 0 {
            monotonic_now_ns()
        } else {
            timestamp_ns
        };
        let spec = TargetSpec::parse(target);
        let state = self.rt.get_or_create_pipeline(&spec, pipeline);
        state.tags.publish(tags.clone(), ts);
        if !pipeline.is_empty() {
            let default_state = self.rt.get_or_create_pipeline(&spec, "");
            default_state.tags.publish(tags, ts);
        }
    }

    /// Inject an arbitrary custom Daedalus output port value on `(target, pipeline, port)`.
    pub fn inject_port(
        &self,
        target: &str,
        pipeline: &str,
        port: &str,
        value: impl Into<Value>,
        timestamp_ns: u64,
    ) {
        let ts = if timestamp_ns == 0 {
            monotonic_now_ns()
        } else {
            timestamp_ns
        };
        let spec = TargetSpec::parse(target);
        let state = self.rt.get_or_create_pipeline(&spec, pipeline);
        let mount = self.rt.mount_for(&spec.canonical_key());
        state.publish_port(port, value.into(), ts, mount, self.rt.stale_timeout());
    }

    /// Inject an [`ImuSample`] for `target`.
    pub fn inject_imu(&self, target: &str, sample: ImuSample, timestamp_ns: u64) {
        let ts = if timestamp_ns == 0 {
            monotonic_now_ns()
        } else {
            timestamp_ns
        };
        let spec = TargetSpec::parse(target);
        let state = self.rt.get_or_create_imu(&spec);
        state.publish_sample(sample, ts);
    }

    /// Inject a numeric scalar field on a generic [`crate::Sensor`] target.
    pub fn inject_scalar(&self, target: &str, field: &str, value: f64, timestamp_ns: u64) {
        self.inject_sensor_value(target, field, Value::Float(value), timestamp_ns);
    }

    /// Inject any dynamic [`Value`] on a generic [`crate::Sensor`] target.
    pub fn inject_sensor_value(
        &self,
        target: &str,
        field: &str,
        value: impl Into<Value>,
        timestamp_ns: u64,
    ) {
        let ts = if timestamp_ns == 0 {
            monotonic_now_ns()
        } else {
            timestamp_ns
        };
        let spec = TargetSpec::parse(target);
        let state = self.rt.get_or_create_sensor(&spec);
        state.publish_value(field, value.into(), ts, self.rt.stale_timeout());
    }

    /// Simulate connect / disconnect transitions for `target`.
    pub fn set_connected(&self, target: &str, connected: bool) {
        let spec = TargetSpec::parse(target);
        let key = spec.canonical_key();
        if let Ok(mut g) = self.rt.sim_connected.write() {
            g.insert(key.clone(), connected);
        }
        if let Ok(g) = self.rt.pipelines.read() {
            for ((k, _), state) in g.iter() {
                if k == &key {
                    state.set_connected(connected);
                }
            }
        }
        if let Ok(g) = self.rt.imus.read()
            && let Some(imu) = g.get(&key)
        {
            imu.set_connected(connected);
        }
        if let Ok(g) = self.rt.sensors.read()
            && let Some(sensor) = g.get(&key)
        {
            sensor.set_connected(connected);
        }
    }

    /// Inspect the last LED pattern commanded to `target`.
    #[must_use]
    pub fn last_led_pattern(&self, target: &str) -> Option<LedPattern> {
        let key = TargetSpec::parse(target).canonical_key();
        self.rt
            .leds
            .read()
            .ok()
            .and_then(|g| g.get(&key).and_then(|s| s.pattern.read().ok().map(|p| *p)))
    }

    /// Inspect the last named LED animation queued on `target` (`None` if cleared or released).
    #[must_use]
    pub fn last_led_animation(&self, target: &str) -> Option<String> {
        let key = TargetSpec::parse(target).canonical_key();
        self.rt.leds.read().ok().and_then(|g| {
            g.get(&key)
                .and_then(|s| s.last_animation.read().ok().and_then(|a| a.clone()))
        })
    }

    /// Inspect the last pipeline trigger value fired on `(target, topic)`.
    #[must_use]
    pub fn last_trigger(&self, target: &str, topic: &str) -> Option<Value> {
        let key = TargetSpec::parse(target).canonical_key();
        self.rt
            .last_triggers
            .read()
            .ok()
            .and_then(|g| g.get(&(key, topic.to_owned())).cloned())
    }

    /// Inspect the last parameter set on `(target, pipeline, key)`.
    #[must_use]
    pub fn last_param(&self, target: &str, pipeline: &str, key: &str) -> Option<Value> {
        let tkey = TargetSpec::parse(target).canonical_key();
        self.rt.pipelines.read().ok().and_then(|g| {
            g.get(&(tkey, pipeline.to_owned()))
                .and_then(|s| s.params.read().ok().and_then(|p| p.get(key).cloned()))
        })
    }

    /// Inspect the active pipeline name commanded for `target`.
    #[must_use]
    pub fn active_pipeline(&self, target: &str) -> Option<String> {
        let key = TargetSpec::parse(target).canonical_key();
        self.rt
            .active_pipelines
            .read()
            .ok()
            .and_then(|g| g.get(&key).cloned())
    }

    /// Inspect the last robot field pose published via [`crate::SimCamera::set_robot_pose`].
    #[must_use]
    pub fn last_sim_robot_pose(&self, target: &str) -> Option<Pose3d> {
        let key = TargetSpec::parse(target).canonical_key();
        self.rt
            .sim_robot_poses
            .read()
            .ok()
            .and_then(|g| g.get(&key).copied())
    }

    /// Inspect the last camera pose published via [`crate::SimCamera::set_camera_pose`].
    #[must_use]
    pub fn last_sim_camera_pose(&self, target: &str) -> Option<Pose3d> {
        let key = TargetSpec::parse(target).canonical_key();
        self.rt
            .sim_camera_poses
            .read()
            .ok()
            .and_then(|g| g.get(&key).copied())
    }

    /// Inspect the last sensor/lens config published via [`crate::SimCamera::set_sensor_config`].
    #[must_use]
    pub fn last_sim_sensor_config(&self, target: &str) -> Option<SimSensorConfig> {
        let key = TargetSpec::parse(target).canonical_key();
        self.rt
            .sim_sensor_configs
            .read()
            .ok()
            .and_then(|g| g.get(&key).cloned())
    }
}
