//! Flat `#[repr(C)]` POD types for the PDLib C ABI.
//!
//! All fields use SI units and right-handed FLU coordinates. Layouts are verified at
//! compile time so every generated binding (`pdlib.h`, `pdlib.hpp`, `ctypes`) matches
//! the exact byte offsets.

use pdlib::{
    Color, ImuSample, LedPattern, Point2d, Pose3d, PoseEstimate, Quaternion, SignalStatus,
    TagDetection, Transform3d, ValueType, Vec3,
};

pub const PDLIB_ABI_MAJOR: u32 = 1;
pub const PDLIB_ABI_MINOR: u32 = 0;

pub const PDLIB_OK: i32 = 0;
pub const PDLIB_E_ARGUMENT: i32 = -1;
pub const PDLIB_E_DISCONNECTED: i32 = -2;
pub const PDLIB_E_ORION: i32 = -3;
pub const PDLIB_E_TIMEOUT: i32 = -4;
pub const PDLIB_E_NOT_FOUND: i32 = -5;
pub const PDLIB_E_BUFFER: i32 = -6;
pub const PDLIB_E_VERSION: i32 = -7;
pub const PDLIB_E_INTERNAL: i32 = -8;

pub const PDLIB_SIGNAL_OK: i32 = 0;
pub const PDLIB_SIGNAL_STALE: i32 = 1;
pub const PDLIB_SIGNAL_DISCONNECTED: i32 = 2;
pub const PDLIB_SIGNAL_NOT_AVAILABLE: i32 = 3;

pub const PDLIB_VAL_NULL: i32 = 0;
pub const PDLIB_VAL_BOOL: i32 = 1;
pub const PDLIB_VAL_INT: i32 = 2;
pub const PDLIB_VAL_FLOAT: i32 = 3;
pub const PDLIB_VAL_STRING: i32 = 4;
pub const PDLIB_VAL_FLOAT_ARRAY: i32 = 5;
pub const PDLIB_VAL_BYTES: i32 = 6;
pub const PDLIB_VAL_JSON: i32 = 7;

pub const PDLIB_LED_OFF: u32 = 0;
pub const PDLIB_LED_SOLID: u32 = 1;
pub const PDLIB_LED_BREATHE: u32 = 2;
pub const PDLIB_LED_CHASE: u32 = 3;
pub const PDLIB_LED_RAINBOW: u32 = 4;
pub const PDLIB_LED_BLINK: u32 = 5;

#[must_use]
pub const fn status_to_c(s: SignalStatus) -> i32 {
    match s {
        SignalStatus::Ok => PDLIB_SIGNAL_OK,
        SignalStatus::Stale => PDLIB_SIGNAL_STALE,
        SignalStatus::Disconnected => PDLIB_SIGNAL_DISCONNECTED,
        SignalStatus::NotAvailable => PDLIB_SIGNAL_NOT_AVAILABLE,
    }
}

#[must_use]
pub const fn value_type_to_c(t: ValueType) -> i32 {
    match t {
        ValueType::Null => PDLIB_VAL_NULL,
        ValueType::Bool => PDLIB_VAL_BOOL,
        ValueType::Int => PDLIB_VAL_INT,
        ValueType::Float => PDLIB_VAL_FLOAT,
        ValueType::String => PDLIB_VAL_STRING,
        ValueType::FloatArray => PDLIB_VAL_FLOAT_ARRAY,
        ValueType::Bytes => PDLIB_VAL_BYTES,
        ValueType::Json => PDLIB_VAL_JSON,
    }
}

#[repr(C)]
#[derive(Clone, Copy, Debug, Default, PartialEq)]
pub struct PdVec3 {
    pub x: f64,
    pub y: f64,
    pub z: f64,
}

impl From<Vec3> for PdVec3 {
    fn from(v: Vec3) -> Self {
        Self {
            x: v.x,
            y: v.y,
            z: v.z,
        }
    }
}

impl From<PdVec3> for Vec3 {
    fn from(v: PdVec3) -> Self {
        Self {
            x: v.x,
            y: v.y,
            z: v.z,
        }
    }
}

#[repr(C)]
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct PdQuaternion {
    pub w: f64,
    pub x: f64,
    pub y: f64,
    pub z: f64,
}

impl Default for PdQuaternion {
    fn default() -> Self {
        Self {
            w: 1.0,
            x: 0.0,
            y: 0.0,
            z: 0.0,
        }
    }
}

impl From<Quaternion> for PdQuaternion {
    fn from(q: Quaternion) -> Self {
        Self {
            w: q.w,
            x: q.x,
            y: q.y,
            z: q.z,
        }
    }
}

impl From<PdQuaternion> for Quaternion {
    fn from(q: PdQuaternion) -> Self {
        Self {
            w: q.w,
            x: q.x,
            y: q.y,
            z: q.z,
        }
    }
}

#[repr(C)]
#[derive(Clone, Copy, Debug, Default, PartialEq)]
pub struct PdPose3d {
    pub translation: PdVec3,
    pub rotation: PdQuaternion,
}

impl From<Pose3d> for PdPose3d {
    fn from(p: Pose3d) -> Self {
        Self {
            translation: p.translation.into(),
            rotation: p.rotation.into(),
        }
    }
}

impl From<PdPose3d> for Pose3d {
    fn from(p: PdPose3d) -> Self {
        Self {
            translation: p.translation.into(),
            rotation: p.rotation.into(),
        }
    }
}

#[repr(C)]
#[derive(Clone, Copy, Debug, Default, PartialEq)]
pub struct PdTransform3d {
    pub translation: PdVec3,
    pub rotation: PdQuaternion,
}

impl From<Transform3d> for PdTransform3d {
    fn from(t: Transform3d) -> Self {
        Self {
            translation: t.translation.into(),
            rotation: t.rotation.into(),
        }
    }
}

impl From<PdTransform3d> for Transform3d {
    fn from(t: PdTransform3d) -> Self {
        Self {
            translation: t.translation.into(),
            rotation: t.rotation.into(),
        }
    }
}

#[repr(C)]
#[derive(Clone, Copy, Debug, Default, PartialEq)]
pub struct PdPoint2d {
    pub x: f64,
    pub y: f64,
}

impl From<Point2d> for PdPoint2d {
    fn from(p: Point2d) -> Self {
        Self { x: p.x, y: p.y }
    }
}

impl From<PdPoint2d> for Point2d {
    fn from(p: PdPoint2d) -> Self {
        Self { x: p.x, y: p.y }
    }
}

#[repr(C)]
#[derive(Clone, Copy, Debug, Default, PartialEq)]
pub struct PdPoseEstimate {
    pub pose: PdPose3d,
    pub timestamp_ns: u64,
    pub age_s: f64,
    pub sequence: u64,
    pub latency_s: f64,
    pub avg_tag_dist_m: f64,
    pub avg_tag_area: f64,
    pub ambiguity: f64,
    pub std_devs: [f64; 6],
    pub tag_count: u32,
    pub status: i32,
}

impl PdPoseEstimate {
    #[must_use]
    pub fn from_core(est: &PoseEstimate, age_s: f64, sequence: u64, status: SignalStatus) -> Self {
        Self {
            pose: est.pose.into(),
            timestamp_ns: est.timestamp_ns,
            age_s,
            sequence,
            latency_s: est.latency_s,
            avg_tag_dist_m: est.avg_tag_dist_m,
            avg_tag_area: est.avg_tag_area,
            ambiguity: est.ambiguity,
            std_devs: est.std_devs,
            tag_count: est.tag_count,
            status: status_to_c(status),
        }
    }

    #[must_use]
    pub fn to_core(&self) -> PoseEstimate {
        PoseEstimate {
            pose: self.pose.into(),
            timestamp_ns: self.timestamp_ns,
            latency_s: self.latency_s,
            tag_count: self.tag_count,
            avg_tag_dist_m: self.avg_tag_dist_m,
            avg_tag_area: self.avg_tag_area,
            ambiguity: self.ambiguity,
            std_devs: self.std_devs,
            tag_ids: Vec::new(),
        }
    }
}

#[repr(C)]
#[derive(Clone, Copy, Debug, Default, PartialEq)]
pub struct PdTagDetection {
    pub camera_to_tag: PdPose3d,
    pub robot_to_tag: PdPose3d,
    pub center: PdPoint2d,
    pub corners: [PdPoint2d; 4],
    pub decision_margin: f64,
    pub ambiguity: f64,
    pub id: i32,
    pub hamming: u8,
    pub has_pose: u8,
    pub reserved: [u8; 2],
}

impl From<&TagDetection> for PdTagDetection {
    fn from(t: &TagDetection) -> Self {
        Self {
            camera_to_tag: t.camera_to_tag.into(),
            robot_to_tag: t.robot_to_tag.into(),
            center: t.center.into(),
            corners: [
                t.corners[0].into(),
                t.corners[1].into(),
                t.corners[2].into(),
                t.corners[3].into(),
            ],
            decision_margin: t.decision_margin,
            ambiguity: t.ambiguity,
            id: t.id,
            hamming: t.hamming,
            has_pose: u8::from(t.has_pose),
            reserved: [0; 2],
        }
    }
}

impl From<&PdTagDetection> for TagDetection {
    fn from(t: &PdTagDetection) -> Self {
        Self {
            id: t.id,
            decision_margin: t.decision_margin,
            hamming: t.hamming,
            ambiguity: t.ambiguity,
            center: t.center.into(),
            corners: [
                t.corners[0].into(),
                t.corners[1].into(),
                t.corners[2].into(),
                t.corners[3].into(),
            ],
            camera_to_tag: t.camera_to_tag.into(),
            robot_to_tag: t.robot_to_tag.into(),
            has_pose: t.has_pose != 0,
        }
    }
}

#[repr(C)]
#[derive(Clone, Copy, Debug, Default, PartialEq)]
pub struct PdImuSample {
    pub orientation: PdQuaternion,
    pub accel: PdVec3,
    pub gyro: PdVec3,
    pub mag: PdVec3,
    pub roll_rad: f64,
    pub pitch_rad: f64,
    pub yaw_rad: f64,
    pub temperature_c: f64,
    pub rate_hz: f64,
    pub timestamp_ns: u64,
    pub age_s: f64,
    pub sequence: u64,
    pub status: i32,
    pub reserved: i32,
}

impl PdImuSample {
    #[must_use]
    pub fn from_core(
        s: &ImuSample,
        ts_ns: u64,
        age_s: f64,
        sequence: u64,
        status: SignalStatus,
    ) -> Self {
        Self {
            orientation: s.orientation.into(),
            accel: s.accel_mps2.into(),
            gyro: s.gyro_radps.into(),
            mag: s.mag_ut.into(),
            roll_rad: s.roll_rad,
            pitch_rad: s.pitch_rad,
            yaw_rad: s.yaw_rad,
            temperature_c: s.temperature_c,
            rate_hz: s.rate_hz,
            timestamp_ns: ts_ns,
            age_s,
            sequence,
            status: status_to_c(status),
            reserved: 0,
        }
    }

    #[must_use]
    pub fn to_core(&self) -> ImuSample {
        ImuSample {
            orientation: self.orientation.into(),
            roll_rad: self.roll_rad,
            pitch_rad: self.pitch_rad,
            yaw_rad: self.yaw_rad,
            accel_mps2: self.accel.into(),
            gyro_radps: self.gyro.into(),
            mag_ut: self.mag.into(),
            temperature_c: self.temperature_c,
            rate_hz: self.rate_hz,
        }
    }
}

#[repr(C)]
#[derive(Clone, Copy, Debug, Default, PartialEq)]
pub struct PdLedPattern {
    pub mode: u32,
    pub r: u8,
    pub g: u8,
    pub b: u8,
    pub reserved: u8,
    pub param: f64,
}

impl PdLedPattern {
    #[must_use]
    pub fn to_core(self) -> LedPattern {
        let color = Color::rgb(self.r, self.g, self.b);
        match self.mode {
            PDLIB_LED_SOLID => LedPattern::Solid(color),
            PDLIB_LED_BREATHE => LedPattern::Breathe {
                color,
                period_s: self.param,
            },
            PDLIB_LED_CHASE => LedPattern::Chase {
                color,
                speed_hz: self.param,
            },
            PDLIB_LED_RAINBOW => LedPattern::Rainbow {
                speed_hz: self.param,
            },
            PDLIB_LED_BLINK => LedPattern::Blink {
                color,
                period_s: self.param,
            },
            _ => LedPattern::Off,
        }
    }
}

#[repr(C)]
#[derive(Clone, Copy, Debug, Default, PartialEq)]
pub struct PdScalarSample {
    pub value: f64,
    pub timestamp_ns: u64,
    pub age_s: f64,
    pub sequence: u64,
    pub status: i32,
    pub reserved: i32,
}

#[repr(C)]
#[derive(Clone, Copy, Debug, Default, PartialEq)]
pub struct PdPortMeta {
    pub value_type: i32,
    pub status: i32,
    pub timestamp_ns: u64,
    pub age_s: f64,
    pub sequence: u64,
    pub int_val: i64,
    pub float_val: f64,
    pub bool_val: u8,
    pub reserved: [u8; 7],
}

// Compile-time layout assertions to guarantee zero hidden padding drift across C/C++/Python.
const _: () = {
    assert!(size_of::<PdVec3>() == 24);
    assert!(size_of::<PdQuaternion>() == 32);
    assert!(size_of::<PdPose3d>() == 56);
    assert!(size_of::<PdTransform3d>() == 56);
    assert!(size_of::<PdPoint2d>() == 16);
    assert!(size_of::<PdPoseEstimate>() == 168);
    assert!(size_of::<PdTagDetection>() == 216);
    assert!(size_of::<PdImuSample>() == 176);
    assert!(size_of::<PdLedPattern>() == 16);
    assert!(size_of::<PdScalarSample>() == 40);
    assert!(size_of::<PdPortMeta>() == 56);
};
