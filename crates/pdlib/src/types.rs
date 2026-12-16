//! Core SI + FLU geometry, vision, IMU, and LED data types.
//!
//! All quantities use SI units (`m`, `rad`, `s`, `m/s^2`, `rad/s`, `uT`, `degC`)
//! and right-handed FLU coordinates (`+X` forward, `+Y` left, `+Z` up).

use serde::{Deserialize, Serialize};

/// 3D vector in SI units (`m`, `m/s^2`, `rad/s`, `uT`).
#[derive(Clone, Copy, Debug, Default, PartialEq, Serialize, Deserialize)]
pub struct Vec3 {
    pub x: f64,
    pub y: f64,
    pub z: f64,
}

impl Vec3 {
    /// Zero vector.
    #[must_use]
    pub const fn zero() -> Self {
        Self {
            x: 0.0,
            y: 0.0,
            z: 0.0,
        }
    }

    /// Construct a vector from components.
    #[must_use]
    pub const fn new(x: f64, y: f64, z: f64) -> Self {
        Self { x, y, z }
    }

    /// Euclidean norm.
    #[must_use]
    pub fn norm(self) -> f64 {
        (self.x * self.x + self.y * self.y + self.z * self.z).sqrt()
    }

    /// Dot product.
    #[must_use]
    pub fn dot(self, rhs: Self) -> f64 {
        self.x * rhs.x + self.y * rhs.y + self.z * rhs.z
    }

    /// Cross product.
    #[must_use]
    pub fn cross(self, rhs: Self) -> Self {
        Self {
            x: self.y * rhs.z - self.z * rhs.y,
            y: self.z * rhs.x - self.x * rhs.z,
            z: self.x * rhs.y - self.y * rhs.x,
        }
    }
}

impl std::ops::Add for Vec3 {
    type Output = Self;

    fn add(self, rhs: Self) -> Self {
        Self {
            x: self.x + rhs.x,
            y: self.y + rhs.y,
            z: self.z + rhs.z,
        }
    }
}

impl std::ops::Sub for Vec3 {
    type Output = Self;

    fn sub(self, rhs: Self) -> Self {
        Self {
            x: self.x - rhs.x,
            y: self.y - rhs.y,
            z: self.z - rhs.z,
        }
    }
}

/// Unit quaternion `(w, x, y, z)` representing a 3D rotation in FLU.
#[derive(Clone, Copy, Debug, PartialEq, Serialize, Deserialize)]
pub struct Quaternion {
    pub w: f64,
    pub x: f64,
    pub y: f64,
    pub z: f64,
}

impl Default for Quaternion {
    fn default() -> Self {
        Self::identity()
    }
}

impl Quaternion {
    /// Identity rotation `(1, 0, 0, 0)`.
    #[must_use]
    pub const fn identity() -> Self {
        Self {
            w: 1.0,
            x: 0.0,
            y: 0.0,
            z: 0.0,
        }
    }

    /// Construct from `(w, x, y, z)`.
    #[must_use]
    pub const fn new(w: f64, x: f64, y: f64, z: f64) -> Self {
        Self { w, x, y, z }
    }

    /// Construct from intrinsic ZYX / extrinsic XYZ roll, pitch, yaw in radians.
    #[must_use]
    pub fn from_rpy(roll_rad: f64, pitch_rad: f64, yaw_rad: f64) -> Self {
        let (sr, cr) = (roll_rad * 0.5).sin_cos();
        let (sp, cp) = (pitch_rad * 0.5).sin_cos();
        let (sy, cy) = (yaw_rad * 0.5).sin_cos();
        Self {
            w: cr * cp * cy + sr * sp * sy,
            x: sr * cp * cy - cr * sp * sy,
            y: cr * sp * cy + sr * cp * sy,
            z: cr * cp * sy - sr * sp * cy,
        }
    }

    /// Convert to `(roll_rad, pitch_rad, yaw_rad)`.
    #[must_use]
    pub fn to_rpy(self) -> (f64, f64, f64) {
        let q = self.normalized();
        let sinr_cosp = 2.0 * (q.w * q.x + q.y * q.z);
        let cosr_cosp = 1.0 - 2.0 * (q.x * q.x + q.y * q.y);
        let roll = sinr_cosp.atan2(cosr_cosp);

        let sinp = (2.0 * (q.w * q.y - q.z * q.x)).clamp(-1.0, 1.0);
        let pitch = sinp.asin();

        let siny_cosp = 2.0 * (q.w * q.z + q.x * q.y);
        let cosy_cosp = 1.0 - 2.0 * (q.y * q.y + q.z * q.z);
        let yaw = siny_cosp.atan2(cosy_cosp);
        (roll, pitch, yaw)
    }

    /// Roll angle around `+X` in radians.
    #[must_use]
    pub fn roll_rad(self) -> f64 {
        self.to_rpy().0
    }

    /// Pitch angle around `+Y` in radians.
    #[must_use]
    pub fn pitch_rad(self) -> f64 {
        self.to_rpy().1
    }

    /// Yaw angle around `+Z` in radians.
    #[must_use]
    pub fn yaw_rad(self) -> f64 {
        self.to_rpy().2
    }

    /// Normalize to unit length (returns identity if zero norm).
    #[must_use]
    pub fn normalized(self) -> Self {
        let n = (self.w * self.w + self.x * self.x + self.y * self.y + self.z * self.z).sqrt();
        if n <= 1e-12 || !n.is_finite() {
            return Self::identity();
        }
        Self {
            w: self.w / n,
            x: self.x / n,
            y: self.y / n,
            z: self.z / n,
        }
    }

    /// Conjugate / inverse for a unit quaternion.
    #[must_use]
    pub fn inverse(self) -> Self {
        let q = self.normalized();
        Self {
            w: q.w,
            x: -q.x,
            y: -q.y,
            z: -q.z,
        }
    }

    /// Rotate vector `v` by this quaternion.
    #[must_use]
    pub fn rotate_vec3(self, v: Vec3) -> Vec3 {
        let q = self.normalized();
        let u = Vec3::new(q.x, q.y, q.z);
        let t = u.cross(v);
        let t2 = Vec3::new(t.x * 2.0, t.y * 2.0, t.z * 2.0);
        let c = u.cross(t2);
        Vec3::new(
            v.x + q.w * t2.x + c.x,
            v.y + q.w * t2.y + c.y,
            v.z + q.w * t2.z + c.z,
        )
    }
}

impl std::ops::Mul for Quaternion {
    type Output = Self;

    fn mul(self, rhs: Self) -> Self {
        Self {
            w: self.w * rhs.w - self.x * rhs.x - self.y * rhs.y - self.z * rhs.z,
            x: self.w * rhs.x + self.x * rhs.w + self.y * rhs.z - self.z * rhs.y,
            y: self.w * rhs.y - self.x * rhs.z + self.y * rhs.w + self.z * rhs.x,
            z: self.w * rhs.z + self.x * rhs.y - self.y * rhs.x + self.z * rhs.w,
        }
    }
}

/// 2D pose `(x, y, yaw_rad)` in meters and radians (FLU).
#[derive(Clone, Copy, Debug, Default, PartialEq, Serialize, Deserialize)]
pub struct Pose2d {
    pub x: f64,
    pub y: f64,
    pub yaw_rad: f64,
}

impl Pose2d {
    /// Construct from meters and radians.
    #[must_use]
    pub const fn new(x: f64, y: f64, yaw_rad: f64) -> Self {
        Self { x, y, yaw_rad }
    }
}

/// 3D pose in FLU coordinates (meters + unit quaternion).
#[derive(Clone, Copy, Debug, Default, PartialEq, Serialize, Deserialize)]
pub struct Pose3d {
    pub translation: Vec3,
    pub rotation: Quaternion,
}

impl Pose3d {
    /// Identity pose at the origin.
    #[must_use]
    pub const fn identity() -> Self {
        Self {
            translation: Vec3::zero(),
            rotation: Quaternion::identity(),
        }
    }

    /// Construct from translation and quaternion.
    #[must_use]
    pub const fn new(translation: Vec3, rotation: Quaternion) -> Self {
        Self {
            translation,
            rotation,
        }
    }

    /// Construct from translation `(x, y, z)` in meters and `(roll, pitch, yaw)` in radians.
    #[must_use]
    pub fn from_xyz_rpy(x: f64, y: f64, z: f64, roll: f64, pitch: f64, yaw: f64) -> Self {
        Self {
            translation: Vec3::new(x, y, z),
            rotation: Quaternion::from_rpy(roll, pitch, yaw),
        }
    }

    #[must_use]
    pub const fn x(self) -> f64 {
        self.translation.x
    }

    #[must_use]
    pub const fn y(self) -> f64 {
        self.translation.y
    }

    #[must_use]
    pub const fn z(self) -> f64 {
        self.translation.z
    }

    #[must_use]
    pub fn roll_rad(self) -> f64 {
        self.rotation.roll_rad()
    }

    #[must_use]
    pub fn pitch_rad(self) -> f64 {
        self.rotation.pitch_rad()
    }

    #[must_use]
    pub fn yaw_rad(self) -> f64 {
        self.rotation.yaw_rad()
    }

    /// Compose `self` followed by rigid transform `rhs`.
    #[must_use]
    pub fn transform_by(self, rhs: Transform3d) -> Self {
        let rotated = self.rotation.rotate_vec3(rhs.translation);
        Self {
            translation: self.translation + rotated,
            rotation: (self.rotation * rhs.rotation).normalized(),
        }
    }

    /// Rigid inverse of this pose.
    #[must_use]
    pub fn inverse(self) -> Self {
        let inv_rot = self.rotation.inverse();
        let neg_t = Vec3::new(
            -self.translation.x,
            -self.translation.y,
            -self.translation.z,
        );
        Self {
            translation: inv_rot.rotate_vec3(neg_t),
            rotation: inv_rot,
        }
    }

    /// Project to 2D `(x, y, yaw_rad)`.
    #[must_use]
    pub fn to_pose2d(self) -> Pose2d {
        Pose2d::new(self.translation.x, self.translation.y, self.yaw_rad())
    }
}

/// 3D rigid transform (e.g. robot-to-camera mount transform in FLU meters/radians).
#[derive(Clone, Copy, Debug, Default, PartialEq, Serialize, Deserialize)]
pub struct Transform3d {
    pub translation: Vec3,
    pub rotation: Quaternion,
}

impl Transform3d {
    /// Identity transform.
    #[must_use]
    pub const fn identity() -> Self {
        Self {
            translation: Vec3::zero(),
            rotation: Quaternion::identity(),
        }
    }

    /// Construct from translation and quaternion.
    #[must_use]
    pub const fn new(translation: Vec3, rotation: Quaternion) -> Self {
        Self {
            translation,
            rotation,
        }
    }

    /// Construct from `(x, y, z)` in meters and `(roll, pitch, yaw)` in radians.
    #[must_use]
    pub fn from_xyz_rpy(x: f64, y: f64, z: f64, roll: f64, pitch: f64, yaw: f64) -> Self {
        Self {
            translation: Vec3::new(x, y, z),
            rotation: Quaternion::from_rpy(roll, pitch, yaw),
        }
    }

    /// Compose `self` followed by `rhs`.
    #[must_use]
    pub fn compose(self, rhs: Self) -> Self {
        let rotated = self.rotation.rotate_vec3(rhs.translation);
        Self {
            translation: self.translation + rotated,
            rotation: (self.rotation * rhs.rotation).normalized(),
        }
    }

    /// Convert to [`Pose3d`].
    #[must_use]
    pub const fn to_pose3d(self) -> Pose3d {
        Pose3d {
            translation: self.translation,
            rotation: self.rotation,
        }
    }

    /// Rigid inverse.
    #[must_use]
    pub fn inverse(self) -> Self {
        let inv_rot = self.rotation.inverse();
        let neg_t = Vec3::new(
            -self.translation.x,
            -self.translation.y,
            -self.translation.z,
        );
        Self {
            translation: inv_rot.rotate_vec3(neg_t),
            rotation: inv_rot,
        }
    }
}

/// 2D pixel coordinate.
#[derive(Clone, Copy, Debug, Default, PartialEq, Serialize, Deserialize)]
pub struct Point2d {
    pub x: f64,
    pub y: f64,
}

impl Point2d {
    #[must_use]
    pub const fn new(x: f64, y: f64) -> Self {
        Self { x, y }
    }
}

/// Single AprilTag / fiducial detection.
#[derive(Clone, Copy, Debug, Default, PartialEq, Serialize, Deserialize)]
pub struct TagDetection {
    /// Fiducial tag ID.
    pub id: i32,
    /// Detector decision margin (higher is stronger).
    pub decision_margin: f64,
    /// Hamming bit errors corrected.
    pub hamming: u8,
    /// Pose ambiguity ratio (`[0, 1]`, lower is better).
    pub ambiguity: f64,
    /// Center pixel coordinate in the image.
    pub center: Point2d,
    /// Four ordered corner pixels.
    pub corners: [Point2d; 4],
    /// 6-DOF pose of the tag in the camera FLU frame.
    pub camera_to_tag: Pose3d,
    /// 6-DOF pose of the tag in the robot FLU frame (computed with camera mount).
    pub robot_to_tag: Pose3d,
    /// Whether 6-DOF poses were populated for this detection.
    pub has_pose: bool,
}

/// Robot/field pose estimate produced by a localization pipeline.
#[derive(Debug, Default, PartialEq, Serialize, Deserialize)]
pub struct PoseEstimate {
    /// Estimated 3D pose in FLU field coordinates.
    pub pose: Pose3d,
    /// Capture / sample timestamp in nanoseconds (clock-synced Orion `SampleTime`).
    pub timestamp_ns: u64,
    /// End-to-end processing latency in seconds.
    pub latency_s: f64,
    /// Number of tags contributing to this estimate.
    pub tag_count: u32,
    /// Mean distance to contributing tags in meters.
    pub avg_tag_dist_m: f64,
    /// Mean normalized image area of contributing tags.
    pub avg_tag_area: f64,
    /// Solve ambiguity (`[0, 1]`, lower is better).
    pub ambiguity: f64,
    /// Standard deviations `[x, y, z, roll, pitch, yaw]` (SI).
    pub std_devs: [f64; 6],
    /// Tag IDs used in this solve.
    pub tag_ids: Vec<i32>,
}

impl Clone for PoseEstimate {
    #[inline]
    fn clone(&self) -> Self {
        Self {
            pose: self.pose,
            timestamp_ns: self.timestamp_ns,
            latency_s: self.latency_s,
            tag_count: self.tag_count,
            avg_tag_dist_m: self.avg_tag_dist_m,
            avg_tag_area: self.avg_tag_area,
            ambiguity: self.ambiguity,
            std_devs: self.std_devs,
            tag_ids: self.tag_ids.clone(),
        }
    }

    #[inline]
    fn clone_from(&mut self, source: &Self) {
        self.pose = source.pose;
        self.timestamp_ns = source.timestamp_ns;
        self.latency_s = source.latency_s;
        self.tag_count = source.tag_count;
        self.avg_tag_dist_m = source.avg_tag_dist_m;
        self.avg_tag_area = source.avg_tag_area;
        self.ambiguity = source.ambiguity;
        self.std_devs = source.std_devs;
        self.tag_ids.clear();
        self.tag_ids.extend_from_slice(&source.tag_ids);
    }
}

impl PoseEstimate {
    /// Capture timestamp in seconds (`timestamp_ns * 1e-9`).
    #[must_use]
    pub fn timestamp_s(&self) -> f64 {
        self.timestamp_ns as f64 * 1e-9
    }

    /// Convenience 2D projection of the pose.
    #[must_use]
    pub fn pose2d(&self) -> Pose2d {
        self.pose.to_pose2d()
    }

    /// True if non-zero finite standard deviations (`[x, y, z, roll, pitch, yaw]`) were populated
    /// (either directly from `std_devs` or derived from Eidos's 6×6 `covariance`).
    #[must_use]
    pub fn has_std_devs(&self) -> bool {
        self.std_devs.iter().any(|&v| v > 0.0 && v.is_finite())
    }
}

/// IMU sample in SI + FLU units.
#[derive(Clone, Copy, Debug, Default, PartialEq, Serialize, Deserialize)]
pub struct ImuSample {
    pub orientation: Quaternion,
    pub roll_rad: f64,
    pub pitch_rad: f64,
    pub yaw_rad: f64,
    pub accel_mps2: Vec3,
    pub gyro_radps: Vec3,
    pub mag_ut: Vec3,
    pub temperature_c: f64,
    pub rate_hz: f64,
}

/// RGB color (0..=255 per channel).
#[derive(Clone, Copy, Debug, Default, PartialEq, Eq, Serialize, Deserialize)]
pub struct Color {
    pub r: u8,
    pub g: u8,
    pub b: u8,
}

impl Color {
    pub const BLACK: Self = Self::rgb(0, 0, 0);
    pub const WHITE: Self = Self::rgb(255, 255, 255);
    pub const RED: Self = Self::rgb(255, 0, 0);
    pub const GREEN: Self = Self::rgb(0, 255, 0);
    pub const BLUE: Self = Self::rgb(0, 0, 255);
    pub const YELLOW: Self = Self::rgb(255, 255, 0);
    pub const CYAN: Self = Self::rgb(0, 255, 255);
    pub const MAGENTA: Self = Self::rgb(255, 0, 255);

    #[must_use]
    pub const fn rgb(r: u8, g: u8, b: u8) -> Self {
        Self { r, g, b }
    }
}

/// Pattern command for an [`crate::LedRing`].
#[derive(Clone, Copy, Debug, Default, PartialEq, Serialize, Deserialize)]
pub enum LedPattern {
    #[default]
    Off,
    Solid(Color),
    Breathe {
        color: Color,
        period_s: f64,
    },
    Chase {
        color: Color,
        speed_hz: f64,
    },
    Rainbow {
        speed_hz: f64,
    },
    Blink {
        color: Color,
        period_s: f64,
    },
}

/// Value type tag reported by pipeline port introspection.
#[derive(Clone, Copy, Debug, Default, PartialEq, Eq, Serialize, Deserialize)]
#[repr(u8)]
pub enum ValueType {
    #[default]
    Null = 0,
    Bool = 1,
    Int = 2,
    Float = 3,
    String = 4,
    FloatArray = 5,
    Bytes = 6,
    Json = 7,
}

impl ValueType {
    #[inline]
    #[must_use]
    pub const fn to_u8(self) -> u8 {
        self as u8
    }

    #[inline]
    #[must_use]
    pub const fn from_u8(v: u8) -> Self {
        match v {
            1 => Self::Bool,
            2 => Self::Int,
            3 => Self::Float,
            4 => Self::String,
            5 => Self::FloatArray,
            6 => Self::Bytes,
            7 => Self::Json,
            _ => Self::Null,
        }
    }
}

/// Metadata for a discovered pipeline output port.
#[derive(Clone, Debug, PartialEq, Eq, Serialize, Deserialize)]
pub struct PortInfo {
    pub name: String,
    pub value_type: ValueType,
}

/// Metadata for a discovered Orion resource / device.
#[derive(Clone, Debug, PartialEq, Eq, Serialize, Deserialize)]
pub struct DeviceInfo {
    pub name: String,
    pub kind: String,
    pub endpoint: String,
    pub topics: Vec<String>,
    pub actions: Vec<String>,
}
