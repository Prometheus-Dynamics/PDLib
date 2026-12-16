//! Emits standalone typed Python bindings (`bindings/python/pdlib`) over `libpdlib` via `ctypes`
//! with chainable per-signal `.refresh()`, `age_seconds()` / `has_updated()` / `sequence()` /
//! `require()` / `as_float(strict=True)` fail-loud reads, plus tiny pure value-type RobotPy
//! geometry conversions (`bindings/python/pdlib_wpilib`).

use crate::spec::{ABI_MAJOR, GENERATED_BANNER, GeneratedFile, PACKAGE_VERSION};

pub fn generate() -> Vec<GeneratedFile> {
    vec![
        GeneratedFile {
            rel_path: "bindings/python/pyproject.toml".to_owned(),
            content: emit_pyproject(),
        },
        GeneratedFile {
            rel_path: "bindings/python/pdlib/_native.py".to_owned(),
            content: emit_native_py(),
        },
        GeneratedFile {
            rel_path: "bindings/python/pdlib/__init__.py".to_owned(),
            content: emit_init_py(),
        },
        GeneratedFile {
            rel_path: "bindings/python/pdlib_wpilib/__init__.py".to_owned(),
            content: emit_wpilib_py(),
        },
    ]
}

fn emit_pyproject() -> String {
    format!(
        r#"# {GENERATED_BANNER}
[build-system]
requires = ["setuptools>=80"]
build-backend = "setuptools.build_meta"

[project]
name = "pdlib"
version = "{PACKAGE_VERSION}"
description = "Prometheus Dynamics hardware client library over Orion"
requires-python = ">=3.10"
license = {{ text = "GPL-2.0-or-later" }}

[tool.setuptools.packages.find]
include = ["pdlib*", "pdlib_wpilib*"]
"#
    )
}

fn emit_native_py() -> String {
    format!(
        r#"# {GENERATED_BANNER}
"""Low-level ctypes bridge to libpdlib."""

from __future__ import annotations

import ctypes
import os
import sys
from pathlib import Path


class PdVec3(ctypes.Structure):
    _fields_ = [("x", ctypes.c_double), ("y", ctypes.c_double), ("z", ctypes.c_double)]


class PdQuaternion(ctypes.Structure):
    _fields_ = [
        ("w", ctypes.c_double),
        ("x", ctypes.c_double),
        ("y", ctypes.c_double),
        ("z", ctypes.c_double),
    ]


class PdPose3d(ctypes.Structure):
    _fields_ = [("translation", PdVec3), ("rotation", PdQuaternion)]


class PdTransform3d(ctypes.Structure):
    _fields_ = [("translation", PdVec3), ("rotation", PdQuaternion)]


class PdPoint2d(ctypes.Structure):
    _fields_ = [("x", ctypes.c_double), ("y", ctypes.c_double)]


class PdPoseEstimate(ctypes.Structure):
    _fields_ = [
        ("pose", PdPose3d),
        ("timestamp_ns", ctypes.c_uint64),
        ("age_s", ctypes.c_double),
        ("sequence", ctypes.c_uint64),
        ("latency_s", ctypes.c_double),
        ("avg_tag_dist_m", ctypes.c_double),
        ("avg_tag_area", ctypes.c_double),
        ("ambiguity", ctypes.c_double),
        ("std_devs", ctypes.c_double * 6),
        ("tag_count", ctypes.c_uint32),
        ("status", ctypes.c_int32),
    ]


class PdTagDetection(ctypes.Structure):
    _fields_ = [
        ("camera_to_tag", PdPose3d),
        ("robot_to_tag", PdPose3d),
        ("center", PdPoint2d),
        ("corners", PdPoint2d * 4),
        ("decision_margin", ctypes.c_double),
        ("ambiguity", ctypes.c_double),
        ("id", ctypes.c_int32),
        ("hamming", ctypes.c_uint8),
        ("has_pose", ctypes.c_uint8),
        ("reserved", ctypes.c_uint8 * 2),
    ]


class PdImuSample(ctypes.Structure):
    _fields_ = [
        ("orientation", PdQuaternion),
        ("accel", PdVec3),
        ("gyro", PdVec3),
        ("mag", PdVec3),
        ("roll_rad", ctypes.c_double),
        ("pitch_rad", ctypes.c_double),
        ("yaw_rad", ctypes.c_double),
        ("temperature_c", ctypes.c_double),
        ("rate_hz", ctypes.c_double),
        ("timestamp_ns", ctypes.c_uint64),
        ("age_s", ctypes.c_double),
        ("sequence", ctypes.c_uint64),
        ("status", ctypes.c_int32),
        ("reserved", ctypes.c_int32),
    ]


class PdLedPattern(ctypes.Structure):
    _fields_ = [
        ("mode", ctypes.c_uint32),
        ("r", ctypes.c_uint8),
        ("g", ctypes.c_uint8),
        ("b", ctypes.c_uint8),
        ("reserved", ctypes.c_uint8),
        ("param", ctypes.c_double),
    ]


class PdScalarSample(ctypes.Structure):
    _fields_ = [
        ("value", ctypes.c_double),
        ("timestamp_ns", ctypes.c_uint64),
        ("age_s", ctypes.c_double),
        ("sequence", ctypes.c_uint64),
        ("status", ctypes.c_int32),
        ("reserved", ctypes.c_int32),
    ]


class PdPortMeta(ctypes.Structure):
    _fields_ = [
        ("value_type", ctypes.c_int32),
        ("status", ctypes.c_int32),
        ("timestamp_ns", ctypes.c_uint64),
        ("age_s", ctypes.c_double),
        ("sequence", ctypes.c_uint64),
        ("int_val", ctypes.c_int64),
        ("float_val", ctypes.c_double),
        ("bool_val", ctypes.c_uint8),
        ("reserved", ctypes.c_uint8 * 7),
    ]


assert ctypes.sizeof(PdPoseEstimate) == 168
assert ctypes.sizeof(PdTagDetection) == 216
assert ctypes.sizeof(PdImuSample) == 176
assert ctypes.sizeof(PdScalarSample) == 40
assert ctypes.sizeof(PdPortMeta) == 56


def _library_filename() -> str:
    if sys.platform == "darwin":
        return "libpdlib.dylib"
    if sys.platform == "win32":
        return "pdlib.dll"
    return "libpdlib.so"


def _load_library() -> ctypes.CDLL:
    explicit = os.environ.get("PDLIB_LIB_PATH")
    candidates: list[str] = []
    if explicit:
        candidates.append(explicit)
    here = Path(__file__).resolve().parent
    fname = _library_filename()
    candidates.append(str(here / fname))
    candidates.append(fname)

    last_err: Exception | None = None
    for path in candidates:
        try:
            lib = ctypes.CDLL(path)
            _bind(lib)
            major = ctypes.c_uint32()
            minor = ctypes.c_uint32()
            lib.pdlib_abi_version(ctypes.byref(major), ctypes.byref(minor))
            if major.value != {ABI_MAJOR}:
                raise RuntimeError(f"PDLib ABI mismatch: expected {ABI_MAJOR}.x, got {{major.value}}.{{minor.value}}")
            return lib
        except OSError as exc:
            last_err = exc
    raise OSError(f"Could not load {{fname}} (set PDLIB_LIB_PATH): {{last_err}}")


def _bind(lib: ctypes.CDLL) -> None:
    c_vp = ctypes.c_void_p
    c_cp = ctypes.c_char_p
    c_i32 = ctypes.c_int32
    c_u32 = ctypes.c_uint32
    c_u64 = ctypes.c_uint64
    c_sz = ctypes.c_size_t
    c_f64 = ctypes.c_double

    lib.pdlib_abi_version.argtypes = [ctypes.POINTER(c_u32), ctypes.POINTER(c_u32)]
    lib.pdlib_abi_version.restype = None
    lib.pdlib_last_error.argtypes = []
    lib.pdlib_last_error.restype = c_cp

    lib.pdlib_configure.argtypes = [c_cp, c_cp, c_u32]
    lib.pdlib_configure.restype = c_i32
    lib.pdlib_use_simulated.argtypes = []
    lib.pdlib_use_simulated.restype = c_i32
    lib.pdlib_use_live.argtypes = []
    lib.pdlib_use_live.restype = c_i32

    lib.pdlib_raze_new.argtypes = [c_cp]
    lib.pdlib_raze_new.restype = c_vp
    lib.pdlib_raze_free.argtypes = [c_vp]
    lib.pdlib_raze_free.restype = None
    lib.pdlib_raze_pipeline.argtypes = [c_vp, c_cp]
    lib.pdlib_raze_pipeline.restype = c_vp
    lib.pdlib_raze_pose.argtypes = [c_vp, ctypes.POINTER(PdPoseEstimate)]
    lib.pdlib_raze_pose.restype = c_i32
    lib.pdlib_raze_tags.argtypes = [
        c_vp, ctypes.POINTER(PdTagDetection), c_sz, ctypes.POINTER(c_sz), ctypes.POINTER(c_u64), ctypes.POINTER(c_i32)
    ]
    lib.pdlib_raze_tags.restype = c_i32
    lib.pdlib_raze_has_tag.argtypes = [c_vp, c_i32]
    lib.pdlib_raze_has_tag.restype = c_i32
    lib.pdlib_raze_switch_pipeline.argtypes = [c_vp, c_cp]
    lib.pdlib_raze_switch_pipeline.restype = c_i32
    lib.pdlib_raze_set_mount.argtypes = [c_vp, ctypes.POINTER(PdTransform3d)]
    lib.pdlib_raze_set_mount.restype = c_i32
    lib.pdlib_raze_is_connected.argtypes = [c_vp]
    lib.pdlib_raze_is_connected.restype = c_i32
    lib.pdlib_raze_wait_connected.argtypes = [c_vp, c_u32]
    lib.pdlib_raze_wait_connected.restype = c_i32

    lib.pdlib_pipeline_new.argtypes = [c_cp, c_cp]
    lib.pdlib_pipeline_new.restype = c_vp
    lib.pdlib_pipeline_free.argtypes = [c_vp]
    lib.pdlib_pipeline_free.restype = None
    lib.pdlib_pipeline_pose.argtypes = [c_vp, ctypes.POINTER(PdPoseEstimate)]
    lib.pdlib_pipeline_pose.restype = c_i32
    lib.pdlib_pipeline_pose_on.argtypes = [c_vp, c_cp, ctypes.POINTER(PdPoseEstimate)]
    lib.pdlib_pipeline_pose_on.restype = c_i32
    lib.pdlib_pipeline_tags.argtypes = [
        c_vp, ctypes.POINTER(PdTagDetection), c_sz, ctypes.POINTER(c_sz), ctypes.POINTER(c_u64), ctypes.POINTER(c_i32)
    ]
    lib.pdlib_pipeline_tags.restype = c_i32
    lib.pdlib_pipeline_tags_on.argtypes = [
        c_vp, c_cp, ctypes.POINTER(PdTagDetection), c_sz, ctypes.POINTER(c_sz), ctypes.POINTER(c_u64), ctypes.POINTER(c_i32)
    ]
    lib.pdlib_pipeline_tags_on.restype = c_i32
    lib.pdlib_pipeline_has_tag.argtypes = [c_vp, c_i32]
    lib.pdlib_pipeline_has_tag.restype = c_i32
    lib.pdlib_pipeline_output.argtypes = [
        c_vp, c_cp, ctypes.POINTER(PdPortMeta), ctypes.c_char_p, c_sz, ctypes.POINTER(c_sz)
    ]
    lib.pdlib_pipeline_output.restype = c_i32
    lib.pdlib_pipeline_ports_json.argtypes = [c_vp, ctypes.c_char_p, c_sz, ctypes.POINTER(c_sz)]
    lib.pdlib_pipeline_ports_json.restype = c_i32
    lib.pdlib_pipeline_set_param_json.argtypes = [c_vp, c_cp, c_cp]
    lib.pdlib_pipeline_set_param_json.restype = c_i32
    lib.pdlib_pipeline_activate.argtypes = [c_vp]
    lib.pdlib_pipeline_activate.restype = c_i32
    lib.pdlib_pipeline_trigger_json.argtypes = [c_vp, c_cp, c_cp]
    lib.pdlib_pipeline_trigger_json.restype = c_i32

    lib.pdlib_imu_new.argtypes = [c_cp]
    lib.pdlib_imu_new.restype = c_vp
    lib.pdlib_imu_free.argtypes = [c_vp]
    lib.pdlib_imu_free.restype = None
    lib.pdlib_imu_sample.argtypes = [c_vp, ctypes.POINTER(PdImuSample)]
    lib.pdlib_imu_sample.restype = c_i32
    lib.pdlib_imu_zero_yaw.argtypes = [c_vp]
    lib.pdlib_imu_zero_yaw.restype = c_i32

    lib.pdlib_led_new.argtypes = [c_cp]
    lib.pdlib_led_new.restype = c_vp
    lib.pdlib_led_free.argtypes = [c_vp]
    lib.pdlib_led_free.restype = None
    lib.pdlib_led_set.argtypes = [c_vp, ctypes.POINTER(PdLedPattern)]
    lib.pdlib_led_set.restype = c_i32
    lib.pdlib_led_off.argtypes = [c_vp]
    lib.pdlib_led_off.restype = c_i32
    lib.pdlib_led_set_brightness.argtypes = [c_vp, c_f64]
    lib.pdlib_led_set_brightness.restype = c_i32
    lib.pdlib_led_brightness.argtypes = [c_vp]
    lib.pdlib_led_brightness.restype = c_f64
    lib.pdlib_led_play_animation.argtypes = [c_vp, c_cp, c_cp, ctypes.c_uint8, c_u32]
    lib.pdlib_led_play_animation.restype = c_i32
    lib.pdlib_led_release.argtypes = [c_vp]
    lib.pdlib_led_release.restype = c_i32
    lib.pdlib_led_animations_json.argtypes = [c_vp, ctypes.c_char_p, c_sz, ctypes.POINTER(c_sz)]
    lib.pdlib_led_animations_json.restype = c_i32

    lib.pdlib_sensor_new.argtypes = [c_cp]
    lib.pdlib_sensor_new.restype = c_vp
    lib.pdlib_sensor_free.argtypes = [c_vp]
    lib.pdlib_sensor_free.restype = None
    lib.pdlib_sensor_scalar.argtypes = [c_vp, c_cp, ctypes.POINTER(PdScalarSample)]
    lib.pdlib_sensor_scalar.restype = c_i32

    lib.pdlib_sim_inject_pose.argtypes = [c_cp, c_cp, ctypes.POINTER(PdPoseEstimate)]
    lib.pdlib_sim_inject_pose.restype = c_i32
    lib.pdlib_sim_inject_tags.argtypes = [c_cp, c_cp, ctypes.POINTER(PdTagDetection), c_sz, c_u64]
    lib.pdlib_sim_inject_tags.restype = c_i32
    lib.pdlib_sim_inject_port_json.argtypes = [c_cp, c_cp, c_cp, c_cp, c_u64]
    lib.pdlib_sim_inject_port_json.restype = c_i32
    lib.pdlib_sim_inject_imu.argtypes = [c_cp, ctypes.POINTER(PdImuSample)]
    lib.pdlib_sim_inject_imu.restype = c_i32
    lib.pdlib_sim_inject_scalar.argtypes = [c_cp, c_cp, c_f64, c_u64]
    lib.pdlib_sim_inject_scalar.restype = c_i32

    lib.pdlib_sim_camera_new.argtypes = [c_cp]
    lib.pdlib_sim_camera_new.restype = c_vp
    lib.pdlib_sim_camera_free.argtypes = [c_vp]
    lib.pdlib_sim_camera_free.restype = None
    lib.pdlib_sim_camera_set_robot_pose.argtypes = [c_vp, c_f64, c_f64, c_f64, c_f64, c_f64, c_f64, c_f64]
    lib.pdlib_sim_camera_set_robot_pose.restype = c_i32
    lib.pdlib_sim_camera_set_camera_pose.argtypes = [c_vp, c_f64, c_f64, c_f64, c_f64, c_f64, c_f64, c_f64]
    lib.pdlib_sim_camera_set_camera_pose.restype = c_i32
    lib.pdlib_sim_camera_set_sensor_config.argtypes = [
        c_vp, c_u32, c_u32, c_f64, c_f64, c_cp, c_f64, c_f64, c_cp
    ]
    lib.pdlib_sim_camera_set_sensor_config.restype = c_i32
    lib.pdlib_sim_camera_is_connected.argtypes = [c_vp]
    lib.pdlib_sim_camera_is_connected.restype = c_i32
    lib.pdlib_sim_camera_wait_connected.argtypes = [c_vp, c_u32]
    lib.pdlib_sim_camera_wait_connected.restype = c_i32

    lib.pdlib_sim_locate_bundle.argtypes = [c_cp, ctypes.c_char_p, c_sz, ctypes.POINTER(c_sz)]
    lib.pdlib_sim_locate_bundle.restype = c_i32
    lib.pdlib_sim_download_release_bundle.argtypes = [c_cp, c_cp, ctypes.c_char_p, c_sz, ctypes.POINTER(c_sz)]
    lib.pdlib_sim_download_release_bundle.restype = c_i32
    lib.pdlib_sim_launch.argtypes = [c_cp, c_cp, c_cp, c_u32, c_u32, c_f64, c_f64, c_cp, c_u32]
    lib.pdlib_sim_launch.restype = c_vp
    lib.pdlib_sim_managed_free.argtypes = [c_vp]
    lib.pdlib_sim_managed_free.restype = None
    lib.pdlib_sim_managed_stop.argtypes = [c_vp]
    lib.pdlib_sim_managed_stop.restype = c_i32
    lib.pdlib_sim_managed_camera.argtypes = [c_vp]
    lib.pdlib_sim_managed_camera.restype = c_vp
    lib.pdlib_sim_managed_raze.argtypes = [c_vp]
    lib.pdlib_sim_managed_raze.restype = c_vp
    lib.pdlib_sim_managed_orion_addr.argtypes = [c_vp, ctypes.c_char_p, c_sz, ctypes.POINTER(c_sz)]
    lib.pdlib_sim_managed_orion_addr.restype = c_i32
    lib.pdlib_sim_managed_http_url.argtypes = [c_vp, ctypes.c_char_p, c_sz, ctypes.POINTER(c_sz)]
    lib.pdlib_sim_managed_http_url.restype = c_i32
    lib.pdlib_sim_managed_sim_url.argtypes = [c_vp, ctypes.c_char_p, c_sz, ctypes.POINTER(c_sz)]
    lib.pdlib_sim_managed_sim_url.restype = c_i32


_LIB: ctypes.CDLL | None = None


def lib() -> ctypes.CDLL:
    global _LIB
    if _LIB is None:
        _LIB = _load_library()
    return _LIB
"#
    )
}

fn emit_init_py() -> String {
    format!(
        r#"# {GENERATED_BANNER}
"""PDLib Python client — pure SI + FLU hardware access over Orion with zero connect() ceremony,
chainable per-signal `.refresh()`, and fail-loud checked reads."""

from __future__ import annotations

import ctypes
import enum
import json
import math
from dataclasses import dataclass
from typing import Any

from ._native import (
    PdImuSample,
    PdLedPattern,
    PdPoint2d,
    PdPortMeta,
    PdPose3d,
    PdPoseEstimate,
    PdQuaternion,
    PdScalarSample,
    PdTagDetection,
    PdVec3,
    lib,
)


class SignalStatus(enum.IntEnum):
    OK = 0
    STALE = 1
    DISCONNECTED = 2
    NOT_AVAILABLE = 3


class ValueType(enum.IntEnum):
    NULL = 0
    BOOL = 1
    INT = 2
    FLOAT = 3
    STRING = 4
    FLOAT_ARRAY = 5
    BYTES = 6
    JSON = 7


_STATUS_BY_CODE = (
    SignalStatus.OK,
    SignalStatus.STALE,
    SignalStatus.DISCONNECTED,
    SignalStatus.NOT_AVAILABLE,
)
_VALTYPE_BY_CODE = (
    ValueType.NULL,
    ValueType.BOOL,
    ValueType.INT,
    ValueType.FLOAT,
    ValueType.STRING,
    ValueType.FLOAT_ARRAY,
    ValueType.BYTES,
    ValueType.JSON,
)


class SignalError(RuntimeError):
    """Fail-loud error raised when a signal is missing, stale, disconnected, or mismatched."""

    def __init__(self, kind: str, message: str) -> None:
        super().__init__(message)
        self.kind = kind


@dataclass(frozen=True, slots=True)
class Vec3:
    x: float = 0.0
    y: float = 0.0
    z: float = 0.0


@dataclass(frozen=True, slots=True)
class Quaternion:
    w: float = 1.0
    x: float = 0.0
    y: float = 0.0
    z: float = 0.0

    @property
    def yaw_rad(self) -> float:
        return math.atan2(
            2.0 * (self.w * self.z + self.x * self.y),
            1.0 - 2.0 * (self.y * self.y + self.z * self.z),
        )


@dataclass(frozen=True, slots=True)
class Pose3d:
    x: float = 0.0
    y: float = 0.0
    z: float = 0.0
    qw: float = 1.0
    qx: float = 0.0
    qy: float = 0.0
    qz: float = 0.0

    @property
    def yaw_rad(self) -> float:
        return Quaternion(self.qw, self.qx, self.qy, self.qz).yaw_rad


@dataclass(frozen=True, slots=True)
class PoseEstimate:
    pose: Pose3d
    timestamp_ns: int
    age_seconds: float
    sequence: int
    latency_s: float
    tag_count: int
    avg_tag_dist_m: float
    avg_tag_area: float
    ambiguity: float
    status: SignalStatus
    std_devs: tuple[float, float, float, float, float, float] = (0.0, 0.0, 0.0, 0.0, 0.0, 0.0)

    @property
    def timestamp_s(self) -> float:
        return self.timestamp_ns * 1e-9

    @property
    def is_fresh(self) -> bool:
        return self.status == SignalStatus.OK

    @property
    def has_std_devs(self) -> bool:
        return any(v > 0.0 and math.isfinite(v) for v in self.std_devs)


@dataclass(frozen=True, slots=True)
class TagDetection:
    id: int
    hamming: int
    has_pose: bool
    decision_margin: float
    ambiguity: float
    center: tuple[float, float]
    corners: tuple[tuple[float, float], tuple[float, float], tuple[float, float], tuple[float, float]]
    camera_to_tag: Pose3d
    robot_to_tag: Pose3d

    @property
    def distance_m(self) -> float:
        t = self.camera_to_tag
        return math.hypot(t.x, math.hypot(t.y, t.z))

    @property
    def yaw_to_tag_rad(self) -> float:
        t = self.camera_to_tag
        return math.atan2(t.y, t.x)


@dataclass(frozen=True, slots=True)
class ImuSample:
    orientation: Quaternion
    accel: Vec3
    gyro: Vec3
    mag: Vec3
    roll_rad: float
    pitch_rad: float
    yaw_rad: float
    temperature_c: float
    rate_hz: float
    timestamp_ns: int
    age_seconds: float
    sequence: int
    status: SignalStatus

    @property
    def is_fresh(self) -> bool:
        return self.status == SignalStatus.OK


def _check(rc: int) -> None:
    if rc < 0:
        msg = lib().pdlib_last_error()
        raise RuntimeError(msg.decode("utf-8", errors="replace") if msg else f"pdlib error {{rc}}")


def _require_fresh(status: SignalStatus, age_s: float, seq: int, max_age_s: float | None, name: str) -> None:
    if status == SignalStatus.DISCONNECTED:
        raise SignalError("disconnected", f"{{name}} is disconnected")
    if status == SignalStatus.NOT_AVAILABLE or seq == 0:
        raise SignalError("missing", f"{{name}} has no sample yet")
    if status == SignalStatus.STALE or (max_age_s is not None and age_s > max_age_s):
        raise SignalError("stale", f"{{name}} is stale (age={{age_s:.3f}}s)")


def _pose_from_c(c: PdPoseEstimate, prev: PoseEstimate | None = None) -> PoseEstimate:
    seq = c.sequence
    st_code = c.status
    st = _STATUS_BY_CODE[st_code] if 0 <= st_code < 4 else SignalStatus.NOT_AVAILABLE
    if prev is not None and prev.sequence == seq and seq > 0:
        return PoseEstimate(
            pose=prev.pose,
            timestamp_ns=prev.timestamp_ns,
            age_seconds=c.age_s,
            sequence=seq,
            latency_s=prev.latency_s,
            tag_count=prev.tag_count,
            avg_tag_dist_m=prev.avg_tag_dist_m,
            avg_tag_area=prev.avg_tag_area,
            ambiguity=prev.ambiguity,
            status=st,
            std_devs=prev.std_devs,
        )
    p = c.pose
    t = p.translation
    r = p.rotation
    sd = c.std_devs
    return PoseEstimate(
        pose=Pose3d(
            x=t.x,
            y=t.y,
            z=t.z,
            qw=r.w,
            qx=r.x,
            qy=r.y,
            qz=r.z,
        ),
        timestamp_ns=c.timestamp_ns,
        age_seconds=c.age_s,
        sequence=seq,
        latency_s=c.latency_s,
        tag_count=c.tag_count,
        avg_tag_dist_m=c.avg_tag_dist_m,
        avg_tag_area=c.avg_tag_area,
        ambiguity=c.ambiguity,
        status=st,
        std_devs=(sd[0], sd[1], sd[2], sd[3], sd[4], sd[5]),
    )


def _tag_from_c(c: PdTagDetection) -> TagDetection:
    def _pose(cp: PdPose3d) -> Pose3d:
        return Pose3d(
            x=cp.translation.x,
            y=cp.translation.y,
            z=cp.translation.z,
            qw=cp.rotation.w,
            qx=cp.rotation.x,
            qy=cp.rotation.y,
            qz=cp.rotation.z,
        )

    corners = tuple((c.corners[i].x, c.corners[i].y) for i in range(4))
    return TagDetection(
        id=int(c.id),
        hamming=int(c.hamming),
        has_pose=bool(c.has_pose),
        decision_margin=float(c.decision_margin),
        ambiguity=float(c.ambiguity),
        center=(float(c.center.x), float(c.center.y)),
        corners=corners,  # type: ignore[arg-type]
        camera_to_tag=_pose(c.camera_to_tag),
        robot_to_tag=_pose(c.robot_to_tag),
    )


def _tag_to_c(t: TagDetection) -> PdTagDetection:
    def _cpose(p: Pose3d) -> PdPose3d:
        return PdPose3d(
            translation=PdVec3(p.x, p.y, p.z),
            rotation=PdQuaternion(p.qw, p.qx, p.qy, p.qz),
        )

    arr = (PdPoint2d * 4)(*(PdPoint2d(cx, cy) for cx, cy in t.corners[:4]))
    return PdTagDetection(
        camera_to_tag=_cpose(t.camera_to_tag),
        robot_to_tag=_cpose(t.robot_to_tag),
        center=PdPoint2d(t.center[0], t.center[1]),
        corners=arr,
        decision_margin=float(t.decision_margin),
        ambiguity=float(t.ambiguity),
        id=int(t.id),
        hamming=int(t.hamming) & 0xFF,
        has_pose=1 if t.has_pose else 0,
    )


def configure(
    default_address: str | None = None,
    key_path: str | None = None,
    stale_timeout_ms: int = 0,
) -> None:
    _check(
        lib().pdlib_configure(
            default_address.encode() if default_address else None,
            key_path.encode() if key_path else None,
            stale_timeout_ms,
        )
    )


def use_simulated() -> None:
    _check(lib().pdlib_use_simulated())


def use_live() -> None:
    _check(lib().pdlib_use_live())


class PoseSignal:
    """Chainable per-signal handle for a pipeline or Raze pose estimate."""

    __slots__ = (
        "_owner",
        "_handle",
        "_port_b",
        "_fn",
        "_c",
        "_c_ptr",
        "_cached",
        "_last_seq",
        "_updated",
    )

    def __init__(self, owner: Any, handle: int, port: str | None = None, is_raze: bool = False) -> None:
        self._owner = owner
        self._handle = handle
        self._port_b = port.encode("utf-8") if port else None
        native = lib()
        if is_raze:
            self._fn = native.pdlib_raze_pose
        elif not self._port_b:
            self._fn = native.pdlib_pipeline_pose
        else:
            self._fn = native.pdlib_pipeline_pose_on
        self._c = PdPoseEstimate()
        self._c_ptr = ctypes.byref(self._c)
        self._cached: PoseEstimate | None = None
        self._last_seq = 0
        self._updated = False

    def _read(self) -> PoseEstimate:
        if self._port_b is None:
            rc = self._fn(self._handle, self._c_ptr)
        else:
            rc = self._fn(self._handle, self._port_b, self._c_ptr)
        if rc < 0:
            _check(rc)
        return _pose_from_c(self._c, self._cached)

    def refresh(self) -> PoseSignal:
        cur = self._read()
        self._updated = cur.sequence > self._last_seq
        self._last_seq = cur.sequence
        self._cached = cur
        return self

    def _active(self) -> PoseEstimate:
        return self._cached if self._cached is not None else self._read()

    def get(self) -> PoseEstimate:
        return self._active()

    def require(self, max_age_s: float | None = None) -> PoseEstimate:
        cur = self._active()
        _require_fresh(cur.status, cur.age_seconds, cur.sequence, max_age_s, "pose")
        return cur

    def age_seconds(self) -> float:
        return self._active().age_seconds

    def age_ms(self) -> float:
        s = self.age_seconds()
        return s * 1e3 if math.isfinite(s) else s

    def is_present(self) -> bool:
        return self._active().sequence > 0

    def is_fresh(self, max_age_s: float = 0.25) -> bool:
        cur = self._active()
        return cur.status == SignalStatus.OK and cur.age_seconds <= max_age_s

    def is_stale(self, max_age_s: float = 0.25) -> bool:
        return not self.is_fresh(max_age_s)

    def has_updated(self) -> bool:
        return self._updated if self._cached is not None else (self._read().sequence > self._last_seq)

    def sequence(self) -> int:
        return self._active().sequence

    def timestamp_ns(self) -> int:
        return self._active().timestamp_ns

    def timestamp_seconds(self) -> float:
        return self._active().timestamp_s

    def status(self) -> SignalStatus:
        return self._active().status


class PortSignal:
    """Chainable per-signal handle for any custom Daedalus output port."""

    __slots__ = (
        "_owner",
        "_handle",
        "_port",
        "_port_b",
        "_fn",
        "_meta",
        "_meta_ptr",
        "_n",
        "_n_ptr",
        "_buf",
        "_cached",
        "_last_seq",
        "_updated",
    )

    def __init__(self, owner: Any, handle: int, port: str) -> None:
        self._owner = owner
        self._handle = handle
        self._port = port
        self._port_b = port.encode("utf-8")
        self._fn = lib().pdlib_pipeline_output
        self._meta = PdPortMeta()
        self._meta_ptr = ctypes.byref(self._meta)
        self._n = ctypes.c_size_t(0)
        self._n_ptr = ctypes.byref(self._n)
        self._buf = ctypes.create_string_buffer(256)
        self._cached: tuple[ValueType, SignalStatus, int, float, int, Any] | None = None
        self._last_seq = 0
        self._updated = False

    def _read(self) -> tuple[ValueType, SignalStatus, int, float, int, Any]:
        meta = self._meta
        rc = self._fn(self._handle, self._port_b, self._meta_ptr, None, 0, None)
        if rc < 0:
            _check(rc)
        vt_code = meta.value_type
        st_code = meta.status
        vt = _VALTYPE_BY_CODE[vt_code] if 0 <= vt_code < 8 else ValueType.NULL
        st = _STATUS_BY_CODE[st_code] if 0 <= st_code < 4 else SignalStatus.NOT_AVAILABLE
        if vt_code == 3:
            parsed: Any = meta.float_val
        elif vt_code == 2:
            parsed = meta.int_val
        elif vt_code == 1:
            parsed = bool(meta.bool_val)
        elif vt_code == 0:
            parsed = None
        else:
            rc = self._fn(self._handle, self._port_b, self._meta_ptr, self._buf, len(self._buf), self._n_ptr)
            if rc == -6:
                self._buf = ctypes.create_string_buffer(self._n.value + 1)
                rc = self._fn(self._handle, self._port_b, self._meta_ptr, self._buf, len(self._buf), self._n_ptr)
            if rc < 0:
                _check(rc)
            n_val = self._n.value
            parsed = json.loads(self._buf.raw[:n_val].decode("utf-8")) if n_val > 0 else None
        return (
            vt,
            st,
            meta.timestamp_ns,
            meta.age_s,
            meta.sequence,
            parsed,
        )

    def refresh(self) -> PortSignal:
        cur = self._read()
        self._updated = cur[4] > self._last_seq
        self._last_seq = cur[4]
        self._cached = cur
        return self

    def _active(self) -> tuple[ValueType, SignalStatus, int, float, int, Any]:
        return self._cached if self._cached is not None else self._read()

    def require(self, max_age_s: float | None = None) -> Any:
        _, status, _, age_s, seq, val = self._active()
        _require_fresh(status, age_s, seq, max_age_s, self._port)
        return val

    def as_float(self, *, strict: bool = False, default: float | None = None, max_age_s: float | None = None) -> float | None:
        if strict:
            val = self.require(max_age_s=max_age_s)
            if isinstance(val, bool) or not isinstance(val, (int, float)):
                raise SignalError("type_mismatch", f"{{self._port}}: expected float, got {{type(val).__name__}}")
            return float(val)
        _, _, _, _, seq, val = self._active()
        if seq > 0 and isinstance(val, (int, float)) and not isinstance(val, bool):
            return float(val)
        return default

    def as_int(self, *, strict: bool = False, default: int | None = None, max_age_s: float | None = None) -> int | None:
        if strict:
            val = self.require(max_age_s=max_age_s)
            if isinstance(val, bool) or not isinstance(val, (int, float)):
                raise SignalError("type_mismatch", f"{{self._port}}: expected int, got {{type(val).__name__}}")
            return int(val)
        _, _, _, _, seq, val = self._active()
        if seq > 0 and isinstance(val, (int, float)) and not isinstance(val, bool):
            return int(val)
        return default

    def as_bool(self, *, strict: bool = False, default: bool | None = None, max_age_s: float | None = None) -> bool | None:
        if strict:
            val = self.require(max_age_s=max_age_s)
            if not isinstance(val, bool):
                raise SignalError("type_mismatch", f"{{self._port}}: expected bool, got {{type(val).__name__}}")
            return val
        _, _, _, _, seq, val = self._active()
        return bool(val) if seq > 0 and isinstance(val, (bool, int)) else default

    def age_seconds(self) -> float:
        return self._active()[3]

    def age_ms(self) -> float:
        s = self.age_seconds()
        return s * 1e3 if math.isfinite(s) else s

    def is_present(self) -> bool:
        return self._active()[4] > 0

    def is_fresh(self, max_age_s: float = 0.25) -> bool:
        _, status, _, age_s, _, _ = self._active()
        return status == SignalStatus.OK and age_s <= max_age_s

    def is_stale(self, max_age_s: float = 0.25) -> bool:
        return not self.is_fresh(max_age_s)

    def has_updated(self) -> bool:
        return self._updated if self._cached is not None else (self._read()[4] > self._last_seq)

    def sequence(self) -> int:
        return self._active()[4]

    def timestamp_ns(self) -> int:
        return self._active()[2]

    def timestamp_seconds(self) -> float:
        return self.timestamp_ns() * 1e-9

    def status(self) -> SignalStatus:
        return self._active()[1]


class Pipeline:
    """First-class handle to a named Daedalus pipeline on any target board."""

    def __init__(self, target: str, name: str, _raw_handle: int | None = None) -> None:
        self._handle = (
            _raw_handle
            if _raw_handle is not None
            else lib().pdlib_pipeline_new(target.encode(), name.encode())
        )
        if not self._handle:
            _check(-1)

    def __del__(self) -> None:
        h = getattr(self, "_handle", None)
        if h:
            lib().pdlib_pipeline_free(h)
            self._handle = None

    def pose(self) -> PoseSignal:
        return PoseSignal(self, self._handle)

    def pose_on(self, port: str) -> PoseSignal:
        return PoseSignal(self, self._handle, port=port)

    def output(self, port: str) -> PortSignal:
        return PortSignal(self, self._handle, port)

    def april_tags(self) -> list[TagDetection]:
        buf = (PdTagDetection * 16)()
        n = ctypes.c_size_t(0)
        _check(lib().pdlib_pipeline_tags(self._handle, buf, 16, ctypes.byref(n), None, None))
        if n.value <= 16:
            return [_tag_from_c(buf[i]) for i in range(n.value)]
        big = (PdTagDetection * n.value)()
        _check(lib().pdlib_pipeline_tags(self._handle, big, n.value, ctypes.byref(n), None, None))
        return [_tag_from_c(big[i]) for i in range(n.value)]

    def april_tags_on(self, port: str) -> list[TagDetection]:
        buf = (PdTagDetection * 16)()
        n = ctypes.c_size_t(0)
        _check(lib().pdlib_pipeline_tags_on(self._handle, port.encode(), buf, 16, ctypes.byref(n), None, None))
        if n.value <= 16:
            return [_tag_from_c(buf[i]) for i in range(n.value)]
        big = (PdTagDetection * n.value)()
        _check(lib().pdlib_pipeline_tags_on(self._handle, port.encode(), big, n.value, ctypes.byref(n), None, None))
        return [_tag_from_c(big[i]) for i in range(n.value)]

    def has_tag(self, tag_id: int) -> bool:
        return lib().pdlib_pipeline_has_tag(self._handle, int(tag_id)) == 1

    def ports(self) -> list[dict[str, str]]:
        n = ctypes.c_size_t(0)
        _check(lib().pdlib_pipeline_ports_json(self._handle, None, 0, ctypes.byref(n)))
        buf = ctypes.create_string_buffer(n.value + 1)
        _check(lib().pdlib_pipeline_ports_json(self._handle, buf, len(buf), ctypes.byref(n)))
        return json.loads(buf.value.decode("utf-8")) if n.value > 0 else []

    def set_param(self, key: str, value: Any) -> None:
        _check(lib().pdlib_pipeline_set_param_json(self._handle, key.encode(), json.dumps(value).encode()))

    def activate(self) -> None:
        _check(lib().pdlib_pipeline_activate(self._handle))

    def trigger(self, topic: str, value: Any = True) -> None:
        _check(lib().pdlib_pipeline_trigger_json(self._handle, topic.encode(), json.dumps(value).encode()))


class Raze:
    """HeliOS Raze / ESP32 vision board handle (zero connect() ceremony)."""

    def __init__(self, target: str) -> None:
        self._target = target
        self._handle = lib().pdlib_raze_new(target.encode())
        if not self._handle:
            _check(-1)

    def __del__(self) -> None:
        h = getattr(self, "_handle", None)
        if h:
            lib().pdlib_raze_free(h)
            self._handle = None

    def pipeline(self, name: str) -> Pipeline:
        raw = lib().pdlib_raze_pipeline(self._handle, name.encode())
        return Pipeline(self._target, name, _raw_handle=raw)

    def robot_pose(self) -> PoseSignal:
        return PoseSignal(self, self._handle, is_raze=True)

    def april_tags(self) -> list[TagDetection]:
        buf = (PdTagDetection * 16)()
        n = ctypes.c_size_t(0)
        _check(lib().pdlib_raze_tags(self._handle, buf, 16, ctypes.byref(n), None, None))
        if n.value <= 16:
            return [_tag_from_c(buf[i]) for i in range(n.value)]
        big = (PdTagDetection * n.value)()
        _check(lib().pdlib_raze_tags(self._handle, big, n.value, ctypes.byref(n), None, None))
        return [_tag_from_c(big[i]) for i in range(n.value)]

    def has_tag(self, tag_id: int) -> bool:
        return lib().pdlib_raze_has_tag(self._handle, tag_id) == 1

    def switch_pipeline(self, name: str) -> None:
        _check(lib().pdlib_raze_switch_pipeline(self._handle, name.encode()))

    def is_connected(self) -> bool:
        return lib().pdlib_raze_is_connected(self._handle) == 1

    def wait_connected(self, timeout_ms: int = 3000) -> bool:
        return lib().pdlib_raze_wait_connected(self._handle, timeout_ms) == 1


VisionCamera = Raze


class ImuSignal:
    """Chainable per-signal handle for IMU samples."""

    __slots__ = ("_owner", "_handle", "_fn", "_c", "_c_ptr", "_cached", "_last_seq", "_updated")

    def __init__(self, owner: Any, handle: int) -> None:
        self._owner = owner
        self._handle = handle
        self._fn = lib().pdlib_imu_sample
        self._c = PdImuSample()
        self._c_ptr = ctypes.byref(self._c)
        self._cached: ImuSample | None = None
        self._last_seq = 0
        self._updated = False

    def _read(self) -> ImuSample:
        c = self._c
        rc = self._fn(self._handle, self._c_ptr)
        if rc < 0:
            _check(rc)
        seq = c.sequence
        st_code = c.status
        st = _STATUS_BY_CODE[st_code] if 0 <= st_code < 4 else SignalStatus.NOT_AVAILABLE
        prev = self._cached
        if prev is not None and prev.sequence == seq and seq > 0:
            return ImuSample(
                orientation=prev.orientation,
                accel=prev.accel,
                gyro=prev.gyro,
                mag=prev.mag,
                roll_rad=prev.roll_rad,
                pitch_rad=prev.pitch_rad,
                yaw_rad=prev.yaw_rad,
                temperature_c=prev.temperature_c,
                rate_hz=prev.rate_hz,
                timestamp_ns=prev.timestamp_ns,
                age_seconds=c.age_s,
                sequence=seq,
                status=st,
            )
        o = c.orientation
        a = c.accel
        g = c.gyro
        m = c.mag
        return ImuSample(
            orientation=Quaternion(o.w, o.x, o.y, o.z),
            accel=Vec3(a.x, a.y, a.z),
            gyro=Vec3(g.x, g.y, g.z),
            mag=Vec3(m.x, m.y, m.z),
            roll_rad=c.roll_rad,
            pitch_rad=c.pitch_rad,
            yaw_rad=c.yaw_rad,
            temperature_c=c.temperature_c,
            rate_hz=c.rate_hz,
            timestamp_ns=c.timestamp_ns,
            age_seconds=c.age_s,
            sequence=seq,
            status=st,
        )

    def refresh(self) -> ImuSignal:
        cur = self._read()
        self._updated = cur.sequence > self._last_seq
        self._last_seq = cur.sequence
        self._cached = cur
        return self

    def get(self) -> ImuSample:
        return self._cached if self._cached is not None else self._read()

    def require(self, max_age_s: float | None = None) -> ImuSample:
        cur = self.get()
        _require_fresh(cur.status, cur.age_seconds, cur.sequence, max_age_s, "imu")
        return cur

    def has_updated(self) -> bool:
        return self._updated if self._cached is not None else (self._read().sequence > self._last_seq)

    def sequence(self) -> int:
        return self.get().sequence

    def age_seconds(self) -> float:
        return self.get().age_seconds


class Imu:
    def __init__(self, target: str) -> None:
        self._handle = lib().pdlib_imu_new(target.encode())
        if not self._handle:
            _check(-1)

    def __del__(self) -> None:
        h = getattr(self, "_handle", None)
        if h:
            lib().pdlib_imu_free(h)
            self._handle = None

    def sample(self) -> ImuSignal:
        return ImuSignal(self, self._handle)

    def zero_yaw(self) -> None:
        _check(lib().pdlib_imu_zero_yaw(self._handle))


class LedRing:
    def __init__(self, target: str) -> None:
        self._handle = lib().pdlib_led_new(target.encode())
        if not self._handle:
            _check(-1)

    def __del__(self) -> None:
        h = getattr(self, "_handle", None)
        if h:
            lib().pdlib_led_free(h)
            self._handle = None

    def set_solid(self, r: int, g: int, b: int) -> None:
        pat = PdLedPattern(mode=1, r=r, g=g, b=b, reserved=0, param=0.0)
        _check(lib().pdlib_led_set(self._handle, ctypes.byref(pat)))

    def set_breathe(self, r: int, g: int, b: int, period_s: float = 1.5) -> None:
        pat = PdLedPattern(mode=2, r=r, g=g, b=b, reserved=0, param=period_s)
        _check(lib().pdlib_led_set(self._handle, ctypes.byref(pat)))

    def set_chase(self, r: int, g: int, b: int, speed_hz: float = 1.0) -> None:
        pat = PdLedPattern(mode=3, r=r, g=g, b=b, reserved=0, param=speed_hz)
        _check(lib().pdlib_led_set(self._handle, ctypes.byref(pat)))

    def set_rainbow(self, speed_hz: float = 0.5) -> None:
        pat = PdLedPattern(mode=4, r=0, g=0, b=0, reserved=0, param=speed_hz)
        _check(lib().pdlib_led_set(self._handle, ctypes.byref(pat)))

    def set_blink(self, r: int, g: int, b: int, period_s: float = 0.5) -> None:
        pat = PdLedPattern(mode=5, r=r, g=g, b=b, reserved=0, param=period_s)
        _check(lib().pdlib_led_set(self._handle, ctypes.byref(pat)))

    def set_brightness(self, brightness: float) -> None:
        _check(lib().pdlib_led_set_brightness(self._handle, float(brightness)))

    def brightness(self) -> float:
        return float(lib().pdlib_led_brightness(self._handle))

    def play_animation(
        self,
        animation: str,
        mode: str = "queue",
        priority: int = 50,
        duration_ms: int = 0,
    ) -> None:
        _check(
            lib().pdlib_led_play_animation(
                self._handle,
                animation.encode(),
                mode.encode(),
                int(priority) & 0xFF,
                int(duration_ms),
            )
        )

    def release(self) -> None:
        _check(lib().pdlib_led_release(self._handle))

    def animations(self) -> list[str]:
        n = ctypes.c_size_t(0)
        _check(lib().pdlib_led_animations_json(self._handle, None, 0, ctypes.byref(n)))
        buf = ctypes.create_string_buffer(n.value + 1)
        _check(lib().pdlib_led_animations_json(self._handle, buf, len(buf), ctypes.byref(n)))
        return json.loads(buf.value.decode("utf-8")) if n.value > 0 else []

    def off(self) -> None:
        _check(lib().pdlib_led_off(self._handle))


class ScalarSignal:
    """Chainable per-signal handle for a dynamic Lemnos sensor scalar field."""

    __slots__ = (
        "_owner",
        "_handle",
        "_field",
        "_field_b",
        "_fn",
        "_c",
        "_c_ptr",
        "_refreshed",
        "_last_seq",
        "_updated",
    )

    def __init__(self, owner: Any, handle: int, field: str) -> None:
        self._owner = owner
        self._handle = handle
        self._field = field
        self._field_b = field.encode("utf-8")
        self._fn = lib().pdlib_sensor_scalar
        self._c = PdScalarSample()
        self._c_ptr = ctypes.byref(self._c)
        self._refreshed = False
        self._last_seq = 0
        self._updated = False

    def _read(self) -> PdScalarSample:
        rc = self._fn(self._handle, self._field_b, self._c_ptr)
        if rc < 0:
            _check(rc)
        return self._c

    def refresh(self) -> ScalarSignal:
        cur = self._read()
        seq = cur.sequence
        self._updated = seq > self._last_seq
        self._last_seq = seq
        self._refreshed = True
        return self

    def _active(self) -> PdScalarSample:
        return self._c if self._refreshed else self._read()

    def get(self) -> float:
        return self._active().value

    def require(self, max_age_s: float | None = None) -> float:
        cur = self._active()
        st_code = cur.status
        st = _STATUS_BY_CODE[st_code] if 0 <= st_code < 4 else SignalStatus.NOT_AVAILABLE
        _require_fresh(st, cur.age_s, cur.sequence, max_age_s, self._field)
        return cur.value

    def age_seconds(self) -> float:
        return self._active().age_s

    def is_present(self) -> bool:
        return self._active().sequence > 0

    def has_updated(self) -> bool:
        return self._updated if self._refreshed else (self._read().sequence > self._last_seq)

    def sequence(self) -> int:
        return self._active().sequence


class Sensor:
    def __init__(self, target: str) -> None:
        self._handle = lib().pdlib_sensor_new(target.encode())
        if not self._handle:
            _check(-1)

    def __del__(self) -> None:
        h = getattr(self, "_handle", None)
        if h:
            lib().pdlib_sensor_free(h)
            self._handle = None

    def scalar(self, field: str) -> ScalarSignal:
        return ScalarSignal(self, self._handle, field)


class SimCamera:
    """Live simulation control handle for a running `helios-sim` Orion camera node."""

    def __init__(self, target: str, _raw_handle: int | None = None) -> None:
        self._target = target
        self._handle = (
            _raw_handle
            if _raw_handle is not None
            else lib().pdlib_sim_camera_new(target.encode())
        )
        if not self._handle:
            _check(-1)

    @staticmethod
    def launch(
        name: str = "sim-cam-1",
        bundle_path: str | None = None,
        scene: str = "frc2026",
        width: int = 1280,
        height: int = 800,
        fps: float = 60.0,
        hfov_deg: float = 75.0,
        lens_model: str = "pinhole",
        ready_timeout_ms: int = 15000,
    ) -> ManagedSimCamera:
        return ManagedSimCamera.launch(
            name=name,
            bundle_path=bundle_path,
            scene=scene,
            width=width,
            height=height,
            fps=fps,
            hfov_deg=hfov_deg,
            lens_model=lens_model,
            ready_timeout_ms=ready_timeout_ms,
        )

    def close(self) -> None:
        h = getattr(self, "_handle", None)
        if h:
            lib().pdlib_sim_camera_free(h)
            self._handle = None

    def __del__(self) -> None:
        self.close()

    def __enter__(self) -> SimCamera:
        return self

    def __exit__(self, *args: Any) -> None:
        self.close()

    def raze(self) -> Raze:
        return Raze(self._target)

    def set_robot_pose(
        self,
        x: float | Pose3d,
        y: float = 0.0,
        z: float = 0.0,
        qw: float = 1.0,
        qx: float = 0.0,
        qy: float = 0.0,
        qz: float = 0.0,
    ) -> None:
        if isinstance(x, Pose3d):
            x, y, z, qw, qx, qy, qz = x.x, x.y, x.z, x.qw, x.qx, x.qy, x.qz
        _check(
            lib().pdlib_sim_camera_set_robot_pose(
                self._handle, float(x), float(y), float(z), float(qw), float(qx), float(qy), float(qz)
            )
        )

    def set_camera_pose(
        self,
        x: float | Pose3d,
        y: float = 0.0,
        z: float = 0.0,
        qw: float = 1.0,
        qx: float = 0.0,
        qy: float = 0.0,
        qz: float = 0.0,
    ) -> None:
        if isinstance(x, Pose3d):
            x, y, z, qw, qx, qy, qz = x.x, x.y, x.z, x.qw, x.qx, x.qy, x.qz
        _check(
            lib().pdlib_sim_camera_set_camera_pose(
                self._handle, float(x), float(y), float(z), float(qw), float(qx), float(qy), float(qz)
            )
        )

    def set_sensor_config(
        self,
        width: int = 1280,
        height: int = 800,
        fps: float = 60.0,
        hfov_deg: float = 75.0,
        lens_model: str = "pinhole",
        exposure_us: float = 1500.0,
        gain_db: float = 0.0,
        scene: str = "frc2026_rebuilt",
    ) -> None:
        _check(
            lib().pdlib_sim_camera_set_sensor_config(
                self._handle,
                int(width),
                int(height),
                float(fps),
                float(hfov_deg),
                lens_model.encode(),
                float(exposure_us),
                float(gain_db),
                scene.encode(),
            )
        )

    def is_connected(self) -> bool:
        return lib().pdlib_sim_camera_is_connected(self._handle) == 1

    def wait_connected(self, timeout_ms: int = 2000) -> bool:
        return lib().pdlib_sim_camera_wait_connected(self._handle, int(timeout_ms)) == 1


class ManagedSimCamera:
    """Managed local `helios-sim` process launched from a signed `.simbundle` or runtime dir."""

    def __init__(self, raw_handle: int) -> None:
        self._handle: int | None = raw_handle
        self._cam: SimCamera | None = None

    @classmethod
    def launch(
        cls,
        name: str = "sim-cam-1",
        bundle_path: str | None = None,
        scene: str = "frc2026",
        width: int = 1280,
        height: int = 800,
        fps: float = 60.0,
        hfov_deg: float = 75.0,
        lens_model: str = "pinhole",
        ready_timeout_ms: int = 15000,
    ) -> ManagedSimCamera:
        raw = lib().pdlib_sim_launch(
            name.encode(),
            bundle_path.encode() if bundle_path else None,
            scene.encode() if scene else None,
            int(width),
            int(height),
            float(fps),
            float(hfov_deg),
            lens_model.encode() if lens_model else None,
            int(ready_timeout_ms),
        )
        if not raw:
            _check(-1)
        return cls(raw)

    def _read_str(self, fn: Any) -> str:
        n = ctypes.c_size_t(0)
        _check(fn(self._handle, None, 0, ctypes.byref(n)))
        buf = ctypes.create_string_buffer(n.value + 1)
        _check(fn(self._handle, buf, len(buf), ctypes.byref(n)))
        return buf.value.decode("utf-8")

    @property
    def orion_addr(self) -> str:
        return self._read_str(lib().pdlib_sim_managed_orion_addr)

    @property
    def http_url(self) -> str:
        return self._read_str(lib().pdlib_sim_managed_http_url)

    @property
    def sim_url(self) -> str:
        return self._read_str(lib().pdlib_sim_managed_sim_url)

    def camera(self) -> SimCamera:
        if self._cam is None:
            raw = lib().pdlib_sim_managed_camera(self._handle)
            self._cam = SimCamera(self.orion_addr, _raw_handle=raw)
        return self._cam

    def raze(self) -> Raze:
        return Raze(self.orion_addr)

    def set_robot_pose(self, *args: Any, **kwargs: Any) -> None:
        self.camera().set_robot_pose(*args, **kwargs)

    def set_camera_pose(self, *args: Any, **kwargs: Any) -> None:
        self.camera().set_camera_pose(*args, **kwargs)

    def set_sensor_config(self, *args: Any, **kwargs: Any) -> None:
        self.camera().set_sensor_config(*args, **kwargs)

    def stop(self) -> None:
        h = getattr(self, "_handle", None)
        if h:
            _check(lib().pdlib_sim_managed_stop(h))

    def close(self) -> None:
        if self._cam is not None:
            self._cam.close()
            self._cam = None
        h = getattr(self, "_handle", None)
        if h:
            lib().pdlib_sim_managed_free(h)
            self._handle = None

    def __del__(self) -> None:
        self.close()

    def __enter__(self) -> ManagedSimCamera:
        return self

    def __exit__(self, *args: Any) -> None:
        self.close()


def locate_sim_bundle(explicit_path: str | None = None) -> str:
    ep = explicit_path.encode() if explicit_path else None
    n = ctypes.c_size_t(0)
    _check(lib().pdlib_sim_locate_bundle(ep, None, 0, ctypes.byref(n)))
    buf = ctypes.create_string_buffer(n.value + 1)
    _check(lib().pdlib_sim_locate_bundle(ep, buf, len(buf), ctypes.byref(n)))
    return buf.value.decode("utf-8")


def download_sim_bundle(version: str, dest_dir: str | None = None) -> str:
    ver = version.encode()
    dest = dest_dir.encode() if dest_dir else None
    n = ctypes.c_size_t(0)
    _check(lib().pdlib_sim_download_release_bundle(ver, dest, None, 0, ctypes.byref(n)))
    buf = ctypes.create_string_buffer(n.value + 1)
    _check(lib().pdlib_sim_download_release_bundle(ver, dest, buf, len(buf), ctypes.byref(n)))
    return buf.value.decode("utf-8")


def sim_inject_pose(
    target: str,
    pipeline: str,
    pose: Pose3d,
    timestamp_ns: int = 0,
    tag_count: int = 1,
    avg_dist_m: float = 1.0,
    ambiguity: float = 0.0,
    std_devs: tuple[float, ...] | list[float] | None = None,
) -> None:
    c_std = (ctypes.c_double * 6)()
    if std_devs is not None:
        for i, v in enumerate(std_devs[:6]):
            c_std[i] = float(v)
    est = PdPoseEstimate(
        pose=PdPose3d(
            translation=PdVec3(pose.x, pose.y, pose.z),
            rotation=PdQuaternion(pose.qw, pose.qx, pose.qy, pose.qz),
        ),
        timestamp_ns=timestamp_ns,
        tag_count=tag_count,
        avg_tag_dist_m=avg_dist_m,
        ambiguity=ambiguity,
        std_devs=c_std,
    )
    _check(lib().pdlib_sim_inject_pose(target.encode(), pipeline.encode(), ctypes.byref(est)))


def sim_inject_tags(
    target: str, pipeline: str, tags: list[TagDetection] | tuple[TagDetection, ...], timestamp_ns: int = 0
) -> None:
    arr = (PdTagDetection * len(tags))(*(_tag_to_c(t) for t in tags))
    _check(lib().pdlib_sim_inject_tags(target.encode(), pipeline.encode(), arr, len(tags), int(timestamp_ns)))


def sim_inject_port(target: str, pipeline: str, port: str, value: Any, timestamp_ns: int = 0) -> None:
    _check(
        lib().pdlib_sim_inject_port_json(
            target.encode(), pipeline.encode(), port.encode(), json.dumps(value).encode(), timestamp_ns
        )
    )


def sim_inject_imu(
    target: str,
    yaw_rad: float = 0.0,
    roll_rad: float = 0.0,
    pitch_rad: float = 0.0,
    rate_hz: float = 100.0,
    timestamp_ns: int = 0,
) -> None:
    cr, sr = math.cos(roll_rad * 0.5), math.sin(roll_rad * 0.5)
    cp, sp = math.cos(pitch_rad * 0.5), math.sin(pitch_rad * 0.5)
    cy, sy = math.cos(yaw_rad * 0.5), math.sin(yaw_rad * 0.5)
    s = PdImuSample(
        orientation=PdQuaternion(
            w=cr * cp * cy + sr * sp * sy,
            x=sr * cp * cy - cr * sp * sy,
            y=cr * sp * cy + sr * cp * sy,
            z=cr * cp * sy - sr * sp * cy,
        ),
        roll_rad=roll_rad,
        pitch_rad=pitch_rad,
        yaw_rad=yaw_rad,
        rate_hz=rate_hz,
        timestamp_ns=timestamp_ns,
    )
    _check(lib().pdlib_sim_inject_imu(target.encode(), ctypes.byref(s)))


def sim_inject_scalar(target: str, field: str, value: float, timestamp_ns: int = 0) -> None:
    _check(lib().pdlib_sim_inject_scalar(target.encode(), field.encode(), value, timestamp_ns))


__all__ = [
    "Imu",
    "ImuSample",
    "ImuSignal",
    "LedRing",
    "ManagedSimCamera",
    "Pipeline",
    "PortSignal",
    "Pose3d",
    "PoseEstimate",
    "PoseSignal",
    "Quaternion",
    "Raze",
    "ScalarSignal",
    "Sensor",
    "SignalError",
    "SignalStatus",
    "SimCamera",
    "TagDetection",
    "ValueType",
    "Vec3",
    "VisionCamera",
    "configure",
    "download_sim_bundle",
    "locate_sim_bundle",
    "sim_inject_imu",
    "sim_inject_port",
    "sim_inject_pose",
    "sim_inject_scalar",
    "sim_inject_tags",
    "use_live",
    "use_simulated",
]
"#
    )
}

fn emit_wpilib_py() -> String {
    format!(
        r#"# {GENERATED_BANNER}
"""Pure value-type conversions between PDLib SI+FLU geometry and RobotPy wpimath.geometry.

Contains ZERO WPILib wrapper or proxy classes: pass converted poses directly to
your own SwerveDrive4PoseEstimator.addVisionMeasurement(...).
"""

from __future__ import annotations

from wpimath.geometry import Pose2d, Pose3d, Quaternion, Rotation2d, Rotation3d, Transform3d

from pdlib import Pose3d as PdPose3d


def to_rotation3d(p: PdPose3d) -> Rotation3d:
    return Rotation3d(Quaternion(p.qw, p.qx, p.qy, p.qz))


def to_pose3d(p: PdPose3d) -> Pose3d:
    return Pose3d(p.x, p.y, p.z, to_rotation3d(p))


def to_pose2d(p: PdPose3d) -> Pose2d:
    return Pose2d(p.x, p.y, Rotation2d(p.yaw_rad))


def from_pose3d(p: Pose3d) -> PdPose3d:
    q = p.rotation().getQuaternion()
    return PdPose3d(p.X(), p.Y(), p.Z(), q.W(), q.X(), q.Y(), q.Z())


def from_pose2d(p: Pose2d) -> PdPose3d:
    return from_pose3d(Pose3d(p))


def from_transform3d(t: Transform3d) -> PdPose3d:
    q = t.rotation().getQuaternion()
    return PdPose3d(t.X(), t.Y(), t.Z(), q.W(), q.X(), q.Y(), q.Z())


__all__ = [
    "from_pose2d",
    "from_pose3d",
    "from_transform3d",
    "to_pose2d",
    "to_pose3d",
    "to_rotation3d",
]
"#
    )
}
