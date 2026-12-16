//! Embedded JNI entrypoints (`ca.pd.lib.internal.PdlibNative`) compiled directly into
//! `libpdlib.so` so Java (SystemCore ARM64, roboRIO, desktop) loads one single native library
//! with zero target JDK header dependencies during cross-compilation.
//!
//! # Safety
//! Every exported `Java_ca_pd_lib_internal_PdlibNative_*` function is invoked by the JVM
//! according to the JNI 1.6 calling convention with valid `JNIEnv*` and reference arguments.
#![allow(clippy::missing_safety_doc, clippy::too_many_arguments)]

use crate::types::{
    PDLIB_ABI_MAJOR, PDLIB_ABI_MINOR, PDLIB_E_ARGUMENT, PDLIB_E_INTERNAL, PDLIB_OK, PDLIB_VAL_NULL,
    PdLedPattern, status_to_c, value_type_to_c,
};
use crate::{
    PdImu, PdLedRing, PdManagedSimCamera, PdPipeline, PdRaze, PdSensor, PdSimCamera, remember,
};
use jni_sys::{
    JNIEnv, jboolean, jclass, jdouble, jdoubleArray, jint, jlong, jlongArray, jobject, jsize,
    jstring,
};
use pdlib::{
    Config, Imu, ImuSample, LedRing, Pipeline, Point2d, Pose3d, PoseEstimate, Quaternion, Raze,
    Sample, Sensor, SignalStatus, SimBundle, SimCamera, SimLaunchOptions, SimSensorConfig,
    TagDetection, Transform3d, Value, Vec3,
};
use std::cell::RefCell;
use std::ffi::CStr;
use std::mem::DropGuard;
use std::panic::{AssertUnwindSafe, catch_unwind};
use std::path::PathBuf;
use std::time::Duration;

thread_local! {
    static JNI_STR_BUF: RefCell<Vec<u8>> = RefCell::new(Vec::with_capacity(256));
}

/// Borrow a JVM `jstring` as `&str` without Rust heap allocation in the UTF-8 fast path.
///
/// # Safety
/// `env` must be a valid `JNIEnv*`; `s` must be null or a valid `jstring`.
unsafe fn with_jstring_str<R>(
    env: *mut JNIEnv,
    s: jstring,
    f: impl FnOnce(&str) -> R,
) -> Option<R> {
    if env.is_null() || s.is_null() {
        return None;
    }
    // SAFETY: Caller guarantees valid JNIEnv and jstring.
    let vtable = unsafe { (**env).v1_1 };
    let mut is_copy: jboolean = false;
    // SAFETY: Valid JNI call on non-null jstring.
    let chars = unsafe { (vtable.GetStringUTFChars)(env, s, &mut is_copy) };
    if chars.is_null() {
        return None;
    }
    // Guarantee `ReleaseStringUTFChars` runs even if `f` unwinds.
    let chars = DropGuard::new(chars, |ptr| {
        // SAFETY: Matches `GetStringUTFChars` on the same valid `JNIEnv` and `jstring`.
        unsafe { (vtable.ReleaseStringUTFChars)(env, s, ptr) };
    });
    // SAFETY: JVM guarantees NUL-terminated modified UTF-8 until `chars` drops.
    let cstr = unsafe { CStr::from_ptr(*chars) };
    match cstr.to_str() {
        Ok(valid) => Some(f(valid)),
        Err(_) => {
            let owned = cstr.to_string_lossy();
            Some(f(&owned))
        }
    }
}

/// # Safety
/// `env` must be a valid `JNIEnv*`; `s` must be null or a valid `jstring`.
unsafe fn jstring_to_string(env: *mut JNIEnv, s: jstring) -> Option<String> {
    // SAFETY: Forwarding caller contract.
    unsafe { with_jstring_str(env, s, str::to_owned) }
}

/// # Safety
/// `env` must be a valid `JNIEnv*`.
unsafe fn string_to_jstring(env: *mut JNIEnv, text: &str) -> jstring {
    if env.is_null() {
        return std::ptr::null_mut();
    }
    JNI_STR_BUF.with(|cell| {
        let mut buf = cell.borrow_mut();
        buf.clear();
        buf.reserve(text.len() + 1);
        for &b in text.as_bytes() {
            buf.push(if b == 0 { b' ' } else { b });
        }
        buf.push(0);
        // SAFETY: Valid JNIEnv.
        let vtable = unsafe { (**env).v1_1 };
        // SAFETY: `buf` is NUL-terminated and contains no interior NULs.
        unsafe { (vtable.NewStringUTF)(env, buf.as_ptr().cast()) }
    })
}

/// # Safety
/// `env` must be valid; `buf` must be a direct `java.nio.ByteBuffer` with capacity >= `min_bytes`.
#[inline]
unsafe fn direct_buf_ptr_mut(env: *mut JNIEnv, buf: jobject, min_bytes: usize) -> Option<*mut u8> {
    if env.is_null() || buf.is_null() {
        return None;
    }
    // SAFETY: Valid JNIEnv (JNI >= 1.4).
    let vtable = unsafe { (**env).v1_4 };
    // SAFETY: Valid direct ByteBuffer reference.
    let cap = unsafe { (vtable.GetDirectBufferCapacity)(env, buf) };
    if cap < min_bytes as jlong {
        return None;
    }
    // SAFETY: Valid direct ByteBuffer reference.
    let ptr = unsafe { (vtable.GetDirectBufferAddress)(env, buf) };
    if ptr.is_null() {
        return None;
    }
    Some(ptr.cast::<u8>())
}

/// Borrow a UTF-8 string stored in a direct `java.nio.ByteBuffer` (zero transcoding, zero alloc).
///
/// # Safety
/// `env` must be valid; `buf` must be a direct `java.nio.ByteBuffer` containing UTF-8 bytes.
#[inline]
unsafe fn direct_buf_str<'a>(env: *mut JNIEnv, buf: jobject) -> Option<&'a str> {
    if env.is_null() || buf.is_null() {
        return None;
    }
    // SAFETY: Valid JNIEnv (JNI >= 1.4).
    let vtable = unsafe { (**env).v1_4 };
    // SAFETY: Valid direct ByteBuffer reference.
    let cap = unsafe { (vtable.GetDirectBufferCapacity)(env, buf) };
    if cap < 0 {
        return None;
    }
    // SAFETY: Valid direct ByteBuffer reference.
    let ptr = unsafe { (vtable.GetDirectBufferAddress)(env, buf) };
    if ptr.is_null() {
        return None;
    }
    // SAFETY: JVM direct buffer memory is valid for `cap` bytes for the duration of the JNI call.
    let slice = unsafe { std::slice::from_raw_parts(ptr.cast::<u8>(), cap as usize) };
    std::str::from_utf8(slice).ok()
}

/// # Safety
/// `dst` must be writable for `doubles.len() * 8 + longs.len() * 8` bytes.
#[inline]
unsafe fn write_direct_doubles_longs(dst: *mut u8, doubles: &[f64], longs: &[i64]) {
    let mut off = 0_usize;
    for &d in doubles {
        // SAFETY: Caller verified direct buffer capacity covers all written elements.
        unsafe { std::ptr::write_unaligned(dst.add(off).cast::<f64>(), d) };
        off += 8;
    }
    for &l in longs {
        // SAFETY: Caller verified direct buffer capacity covers all written elements.
        unsafe { std::ptr::write_unaligned(dst.add(off).cast::<i64>(), l) };
        off += 8;
    }
}

#[inline]
fn pose_snapshot_buffers(
    sample: Option<&Sample<PoseEstimate>>,
    age_s: f64,
    status: SignalStatus,
) -> ([f64; 18], [i64; 4]) {
    if let Some(s) = sample {
        let est = &s.value;
        (
            [
                est.pose.translation.x,
                est.pose.translation.y,
                est.pose.translation.z,
                est.pose.rotation.w,
                est.pose.rotation.x,
                est.pose.rotation.y,
                est.pose.rotation.z,
                est.latency_s,
                est.avg_tag_dist_m,
                est.avg_tag_area,
                est.ambiguity,
                est.std_devs[0],
                est.std_devs[1],
                est.std_devs[2],
                est.std_devs[3],
                est.std_devs[4],
                est.std_devs[5],
                age_s,
            ],
            [
                est.timestamp_ns as i64,
                i64::from(est.tag_count),
                i64::from(status_to_c(status)),
                s.generation as i64,
            ],
        )
    } else {
        (
            [
                0.0, 0.0, 0.0, 1.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0,
                0.0, age_s,
            ],
            [0, 0, i64::from(status_to_c(status)), 0],
        )
    }
}

#[inline]
fn imu_snapshot_buffers(
    sample: Option<&Sample<ImuSample>>,
    age_s: f64,
    status: SignalStatus,
) -> ([f64; 19], [i64; 3]) {
    if let Some(s) = sample {
        let v = &s.value;
        (
            [
                v.orientation.w,
                v.orientation.x,
                v.orientation.y,
                v.orientation.z,
                v.roll_rad,
                v.pitch_rad,
                v.yaw_rad,
                v.accel_mps2.x,
                v.accel_mps2.y,
                v.accel_mps2.z,
                v.gyro_radps.x,
                v.gyro_radps.y,
                v.gyro_radps.z,
                v.mag_ut.x,
                v.mag_ut.y,
                v.mag_ut.z,
                v.temperature_c,
                v.rate_hz,
                age_s,
            ],
            [
                s.timestamp_ns as i64,
                i64::from(status_to_c(status)),
                s.generation as i64,
            ],
        )
    } else {
        (
            [
                1.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0,
                0.0, 0.0, age_s,
            ],
            [0, i64::from(status_to_c(status)), 0],
        )
    }
}

/// Serialize a non-primitive [`Value`] to a JVM `jstring` using a reusable thread-local buffer.
///
/// # Safety
/// `env` must be a valid `JNIEnv*`.
unsafe fn value_to_jstring(env: *mut JNIEnv, val: &Value) -> jstring {
    if env.is_null() {
        return std::ptr::null_mut();
    }
    JNI_STR_BUF.with(|cell| {
        let mut buf = cell.borrow_mut();
        buf.clear();
        match val {
            Value::Null => buf.extend_from_slice(b"null"),
            Value::Bool(true) => buf.extend_from_slice(b"true"),
            Value::Bool(false) => buf.extend_from_slice(b"false"),
            Value::Int(i) => {
                let mut nb = std::fmt::NumBuffer::new();
                buf.extend_from_slice(i.format_into(&mut nb).as_bytes());
            }
            Value::Float(f) => {
                let _ = serde_json::to_writer(&mut *buf, f);
            }
            Value::String(s) => {
                let _ = serde_json::to_writer(&mut *buf, s);
            }
            Value::FloatArray(arr) => {
                let _ = serde_json::to_writer(&mut *buf, arr);
            }
            Value::Bytes(bytes) => {
                let _ = serde_json::to_writer(&mut *buf, bytes);
            }
            Value::Json(j) => {
                let _ = serde_json::to_writer(&mut *buf, j);
            }
        };
        for b in &mut *buf {
            if *b == 0 {
                *b = b' ';
            }
        }
        buf.push(0);
        // SAFETY: Valid JNIEnv.
        let vtable = unsafe { (**env).v1_1 };
        // SAFETY: `buf` is NUL-terminated with no interior NULs.
        unsafe { (vtable.NewStringUTF)(env, buf.as_ptr().cast()) }
    })
}

/// # Safety
/// `env` must be a valid `JNIEnv*`; `arr` must be a valid `jdoubleArray` with length >= `src.len()`.
unsafe fn write_jdouble_array(env: *mut JNIEnv, arr: jdoubleArray, src: &[f64]) -> bool {
    if env.is_null() || arr.is_null() {
        return false;
    }
    // SAFETY: Valid JNIEnv.
    let vtable = unsafe { (**env).v1_1 };
    // SAFETY: Valid JNI array.
    let len = unsafe { (vtable.GetArrayLength)(env, arr) };
    if len < src.len() as jsize {
        return false;
    }
    // SAFETY: Checked length >= src.len().
    unsafe { (vtable.SetDoubleArrayRegion)(env, arr, 0, src.len() as jsize, src.as_ptr()) };
    true
}

/// Pack a slice of [`TagDetection`]s into a JVM `double[]` (28 doubles per tag).
///
/// # Safety
/// `env` must be a valid `JNIEnv*`.
unsafe fn tags_to_jdouble_array(env: *mut JNIEnv, tags: &[TagDetection]) -> jdoubleArray {
    if env.is_null() {
        return std::ptr::null_mut();
    }
    const STRIDE: usize = 28;
    let total = tags.len().saturating_mul(STRIDE);
    let mut flat = Vec::with_capacity(total);
    for t in tags {
        flat.extend_from_slice(&[
            t.camera_to_tag.translation.x,
            t.camera_to_tag.translation.y,
            t.camera_to_tag.translation.z,
            t.camera_to_tag.rotation.w,
            t.camera_to_tag.rotation.x,
            t.camera_to_tag.rotation.y,
            t.camera_to_tag.rotation.z,
            t.robot_to_tag.translation.x,
            t.robot_to_tag.translation.y,
            t.robot_to_tag.translation.z,
            t.robot_to_tag.rotation.w,
            t.robot_to_tag.rotation.x,
            t.robot_to_tag.rotation.y,
            t.robot_to_tag.rotation.z,
            t.center.x,
            t.center.y,
            t.corners[0].x,
            t.corners[0].y,
            t.corners[1].x,
            t.corners[1].y,
            t.corners[2].x,
            t.corners[2].y,
            t.corners[3].x,
            t.corners[3].y,
            t.decision_margin,
            t.ambiguity,
            f64::from(t.id),
            f64::from(u32::from(t.hamming) | if t.has_pose { 256 } else { 0 }),
        ]);
    }
    // SAFETY: Valid JNIEnv.
    let vtable = unsafe { (**env).v1_1 };
    // SAFETY: Creating `double[]` of exact length `flat.len()`.
    let arr = unsafe { (vtable.NewDoubleArray)(env, flat.len() as jsize) };
    if arr.is_null() {
        return std::ptr::null_mut();
    }
    if !flat.is_empty() {
        // SAFETY: Checked non-null array of length `flat.len()`.
        unsafe { (vtable.SetDoubleArrayRegion)(env, arr, 0, flat.len() as jsize, flat.as_ptr()) };
    }
    arr
}

/// # Safety
/// `env` must be a valid `JNIEnv*`; `arr` must be a valid `jlongArray` with length >= `src.len()`.
unsafe fn write_jlong_array(env: *mut JNIEnv, arr: jlongArray, src: &[i64]) -> bool {
    if env.is_null() || arr.is_null() {
        return false;
    }
    // SAFETY: Valid JNIEnv.
    let vtable = unsafe { (**env).v1_1 };
    // SAFETY: Valid JNI array.
    let len = unsafe { (vtable.GetArrayLength)(env, arr) };
    if len < src.len() as jsize {
        return false;
    }
    // SAFETY: Checked length >= src.len().
    unsafe { (vtable.SetLongArrayRegion)(env, arr, 0, src.len() as jsize, src.as_ptr()) };
    true
}

#[cold]
#[inline(never)]
fn jni_record_panic() -> jint {
    remember("JNI entrypoint panicked");
    PDLIB_E_INTERNAL
}

#[inline]
fn jni_guard_i32(f: impl FnOnce() -> jint) -> jint {
    match catch_unwind(AssertUnwindSafe(f)) {
        Ok(v) => v,
        Err(_) => jni_record_panic(),
    }
}

#[unsafe(no_mangle)]
pub extern "system" fn Java_ca_pd_lib_internal_PdlibNative_abiMajor(
    _env: *mut JNIEnv,
    _cls: jclass,
) -> jint {
    PDLIB_ABI_MAJOR as jint
}

#[unsafe(no_mangle)]
pub extern "system" fn Java_ca_pd_lib_internal_PdlibNative_abiMinor(
    _env: *mut JNIEnv,
    _cls: jclass,
) -> jint {
    PDLIB_ABI_MINOR as jint
}

#[unsafe(no_mangle)]
pub extern "system" fn Java_ca_pd_lib_internal_PdlibNative_useSimulated(
    _env: *mut JNIEnv,
    _cls: jclass,
) {
    let _ = catch_unwind(AssertUnwindSafe(|| {
        let _ = pdlib::use_simulated();
    }));
}

#[unsafe(no_mangle)]
pub extern "system" fn Java_ca_pd_lib_internal_PdlibNative_useLive(
    _env: *mut JNIEnv,
    _cls: jclass,
) {
    let _ = catch_unwind(AssertUnwindSafe(pdlib::use_live));
}

#[unsafe(no_mangle)]
pub unsafe extern "system" fn Java_ca_pd_lib_internal_PdlibNative_configure(
    env: *mut JNIEnv,
    _cls: jclass,
    default_addr: jstring,
    key_path: jstring,
    stale_timeout_ms: jint,
) {
    let _ = catch_unwind(AssertUnwindSafe(|| {
        // SAFETY: Valid JNI pointers from JVM.
        let addr = unsafe { jstring_to_string(env, default_addr) }.filter(|s| !s.is_empty());
        // SAFETY: Valid JNI pointers from JVM.
        let key = unsafe { jstring_to_string(env, key_path) }
            .filter(|s| !s.is_empty())
            .map(PathBuf::from);
        let cfg = Config {
            default_address: addr,
            operator_key_path: key,
            stale_timeout: if stale_timeout_ms > 0 {
                Duration::from_millis(stale_timeout_ms as u64)
            } else {
                Config::default().stale_timeout
            },
            ..Config::default()
        };
        pdlib::configure(cfg);
    }));
}

#[unsafe(no_mangle)]
pub unsafe extern "system" fn Java_ca_pd_lib_internal_PdlibNative_razeNew(
    env: *mut JNIEnv,
    _cls: jclass,
    target: jstring,
) -> jlong {
    catch_unwind(AssertUnwindSafe(|| {
        // SAFETY: Valid JVM string.
        let Some(t) = (unsafe { jstring_to_string(env, target) }) else {
            return 0;
        };
        Box::into_raw(Box::new(PdRaze(Raze::new(t)))) as jlong
    }))
    .unwrap_or(0)
}

#[unsafe(no_mangle)]
pub unsafe extern "system" fn Java_ca_pd_lib_internal_PdlibNative_razeFree(
    _env: *mut JNIEnv,
    _cls: jclass,
    handle: jlong,
) {
    if handle != 0 {
        // SAFETY: Handle came from `razeNew`.
        let _ = catch_unwind(AssertUnwindSafe(|| unsafe {
            drop(Box::from_raw(handle as *mut PdRaze));
        }));
    }
}

#[unsafe(no_mangle)]
pub unsafe extern "system" fn Java_ca_pd_lib_internal_PdlibNative_razePipeline(
    env: *mut JNIEnv,
    _cls: jclass,
    handle: jlong,
    name: jstring,
) -> jlong {
    catch_unwind(AssertUnwindSafe(|| {
        if handle == 0 {
            return 0;
        }
        // SAFETY: Valid JVM string.
        let Some(n) = (unsafe { jstring_to_string(env, name) }) else {
            return 0;
        };
        // SAFETY: Valid `PdRaze` pointer.
        let r = unsafe { &*(handle as *const PdRaze) };
        Box::into_raw(Box::new(PdPipeline(r.0.pipeline(n)))) as jlong
    }))
    .unwrap_or(0)
}

#[unsafe(no_mangle)]
pub unsafe extern "system" fn Java_ca_pd_lib_internal_PdlibNative_razePose(
    env: *mut JNIEnv,
    _cls: jclass,
    handle: jlong,
    out_doubles: jdoubleArray,
    out_longs: jlongArray,
) -> jint {
    jni_guard_i32(|| {
        if handle == 0 {
            return PDLIB_E_ARGUMENT;
        }
        // SAFETY: Valid `PdRaze` handle.
        let (doubles, longs) = unsafe { &*(handle as *const PdRaze) }
            .0
            .with_pose_latest(pose_snapshot_buffers);
        // SAFETY: Output arrays are validated inside helpers.
        if unsafe {
            write_jdouble_array(env, out_doubles, &doubles)
                && write_jlong_array(env, out_longs, &longs)
        } {
            PDLIB_OK
        } else {
            PDLIB_E_ARGUMENT
        }
    })
}

#[unsafe(no_mangle)]
pub unsafe extern "system" fn Java_ca_pd_lib_internal_PdlibNative_razePoseDirect(
    env: *mut JNIEnv,
    _cls: jclass,
    handle: jlong,
    out_buf: jobject,
) -> jint {
    jni_guard_i32(|| {
        if handle == 0 {
            return PDLIB_E_ARGUMENT;
        }
        // SAFETY: Valid JNIEnv and direct ByteBuffer checked for 176 bytes.
        let Some(dst) = (unsafe { direct_buf_ptr_mut(env, out_buf, (18 + 4) * 8) }) else {
            return PDLIB_E_ARGUMENT;
        };
        // SAFETY: Valid `PdRaze` handle.
        let (doubles, longs) = unsafe { &*(handle as *const PdRaze) }
            .0
            .with_pose_latest(pose_snapshot_buffers);
        // SAFETY: Capacity >= 176 bytes verified above.
        unsafe { write_direct_doubles_longs(dst, &doubles, &longs) };
        PDLIB_OK
    })
}

#[unsafe(no_mangle)]
pub unsafe extern "system" fn Java_ca_pd_lib_internal_PdlibNative_razeTags(
    env: *mut JNIEnv,
    _cls: jclass,
    handle: jlong,
) -> jdoubleArray {
    catch_unwind(AssertUnwindSafe(|| {
        if handle == 0 {
            return std::ptr::null_mut();
        }
        // SAFETY: Valid `PdRaze` handle & JNIEnv.
        unsafe { &*(handle as *const PdRaze) }
            .0
            .with_tags_latest(|sample, _, _| {
                let tags = sample.map_or(&[][..], |s| s.value.as_slice());
                unsafe { tags_to_jdouble_array(env, tags) }
            })
    }))
    .unwrap_or(std::ptr::null_mut())
}

#[unsafe(no_mangle)]
pub unsafe extern "system" fn Java_ca_pd_lib_internal_PdlibNative_razeHasTag(
    _env: *mut JNIEnv,
    _cls: jclass,
    handle: jlong,
    tag_id: jint,
) -> jboolean {
    if handle == 0 {
        return false;
    }
    // SAFETY: Valid `PdRaze` handle.
    catch_unwind(AssertUnwindSafe(|| {
        unsafe { &*(handle as *const PdRaze) }.0.has_tag(tag_id)
    }))
    .unwrap_or(false)
}

#[unsafe(no_mangle)]
pub unsafe extern "system" fn Java_ca_pd_lib_internal_PdlibNative_razeSwitchPipeline(
    env: *mut JNIEnv,
    _cls: jclass,
    handle: jlong,
    name: jstring,
) -> jint {
    jni_guard_i32(|| {
        if handle == 0 {
            return PDLIB_E_ARGUMENT;
        }
        // SAFETY: Valid JVM string.
        let Some(n) = (unsafe { jstring_to_string(env, name) }) else {
            return PDLIB_E_ARGUMENT;
        };
        // SAFETY: Valid `PdRaze` handle.
        match unsafe { &*(handle as *const PdRaze) }.0.switch_pipeline(&n) {
            Ok(()) => PDLIB_OK,
            Err(e) => {
                remember(&e.to_string());
                PDLIB_E_INTERNAL
            }
        }
    })
}

#[unsafe(no_mangle)]
pub unsafe extern "system" fn Java_ca_pd_lib_internal_PdlibNative_razeSetMount(
    _env: *mut JNIEnv,
    _cls: jclass,
    handle: jlong,
    x: jdouble,
    y: jdouble,
    z: jdouble,
    qw: jdouble,
    qx: jdouble,
    qy: jdouble,
    qz: jdouble,
) -> jint {
    jni_guard_i32(|| {
        if handle == 0 {
            return PDLIB_E_ARGUMENT;
        }
        let mount = Transform3d::new(Vec3::new(x, y, z), Quaternion::new(qw, qx, qy, qz));
        // SAFETY: Valid `PdRaze` handle.
        match unsafe { &*(handle as *const PdRaze) }.0.set_mount(mount) {
            Ok(()) => PDLIB_OK,
            Err(e) => {
                remember(&e.to_string());
                PDLIB_E_INTERNAL
            }
        }
    })
}

#[unsafe(no_mangle)]
pub unsafe extern "system" fn Java_ca_pd_lib_internal_PdlibNative_razeIsConnected(
    _env: *mut JNIEnv,
    _cls: jclass,
    handle: jlong,
) -> jboolean {
    if handle == 0 {
        return false;
    }
    // SAFETY: Valid `PdRaze` handle.
    catch_unwind(AssertUnwindSafe(|| {
        unsafe { &*(handle as *const PdRaze) }.0.is_connected()
    }))
    .unwrap_or(false)
}

#[unsafe(no_mangle)]
pub unsafe extern "system" fn Java_ca_pd_lib_internal_PdlibNative_pipelineNew(
    env: *mut JNIEnv,
    _cls: jclass,
    target: jstring,
    name: jstring,
) -> jlong {
    catch_unwind(AssertUnwindSafe(|| {
        // SAFETY: Valid JVM strings.
        let Some(t) = (unsafe { jstring_to_string(env, target) }) else {
            return 0;
        };
        // SAFETY: Valid JVM string.
        let Some(n) = (unsafe { jstring_to_string(env, name) }) else {
            return 0;
        };
        Box::into_raw(Box::new(PdPipeline(Pipeline::new(t, n)))) as jlong
    }))
    .unwrap_or(0)
}

#[unsafe(no_mangle)]
pub unsafe extern "system" fn Java_ca_pd_lib_internal_PdlibNative_pipelineFree(
    _env: *mut JNIEnv,
    _cls: jclass,
    handle: jlong,
) {
    if handle != 0 {
        // SAFETY: Valid `PdPipeline` handle.
        let _ = catch_unwind(AssertUnwindSafe(|| unsafe {
            drop(Box::from_raw(handle as *mut PdPipeline));
        }));
    }
}

#[unsafe(no_mangle)]
pub unsafe extern "system" fn Java_ca_pd_lib_internal_PdlibNative_pipelinePose(
    env: *mut JNIEnv,
    _cls: jclass,
    handle: jlong,
    out_doubles: jdoubleArray,
    out_longs: jlongArray,
) -> jint {
    jni_guard_i32(|| {
        if handle == 0 {
            return PDLIB_E_ARGUMENT;
        }
        // SAFETY: Valid `PdPipeline` handle.
        let (doubles, longs) = unsafe { &*(handle as *const PdPipeline) }
            .0
            .with_pose_latest(pose_snapshot_buffers);
        // SAFETY: Output arrays validated inside helpers.
        if unsafe {
            write_jdouble_array(env, out_doubles, &doubles)
                && write_jlong_array(env, out_longs, &longs)
        } {
            PDLIB_OK
        } else {
            PDLIB_E_ARGUMENT
        }
    })
}

#[unsafe(no_mangle)]
pub unsafe extern "system" fn Java_ca_pd_lib_internal_PdlibNative_pipelinePoseDirect(
    env: *mut JNIEnv,
    _cls: jclass,
    handle: jlong,
    out_buf: jobject,
) -> jint {
    jni_guard_i32(|| {
        if handle == 0 {
            return PDLIB_E_ARGUMENT;
        }
        // SAFETY: Valid JNIEnv and direct ByteBuffer checked for 176 bytes.
        let Some(dst) = (unsafe { direct_buf_ptr_mut(env, out_buf, (18 + 4) * 8) }) else {
            return PDLIB_E_ARGUMENT;
        };
        // SAFETY: Valid `PdPipeline` handle.
        let (doubles, longs) = unsafe { &*(handle as *const PdPipeline) }
            .0
            .with_pose_latest(pose_snapshot_buffers);
        // SAFETY: Capacity >= 176 bytes verified above.
        unsafe { write_direct_doubles_longs(dst, &doubles, &longs) };
        PDLIB_OK
    })
}

#[unsafe(no_mangle)]
pub unsafe extern "system" fn Java_ca_pd_lib_internal_PdlibNative_pipelinePoseOn(
    env: *mut JNIEnv,
    _cls: jclass,
    handle: jlong,
    port: jstring,
    out_doubles: jdoubleArray,
    out_longs: jlongArray,
) -> jint {
    jni_guard_i32(|| {
        if handle == 0 {
            return PDLIB_E_ARGUMENT;
        }
        // SAFETY: Valid JVM string & `PdPipeline` handle.
        let Some((doubles, longs)) = (unsafe {
            with_jstring_str(env, port, |p| {
                (&*(handle as *const PdPipeline))
                    .0
                    .with_pose_on_latest(p, pose_snapshot_buffers)
            })
        }) else {
            return PDLIB_E_ARGUMENT;
        };
        // SAFETY: Output arrays validated inside helpers.
        if unsafe {
            write_jdouble_array(env, out_doubles, &doubles)
                && write_jlong_array(env, out_longs, &longs)
        } {
            PDLIB_OK
        } else {
            PDLIB_E_ARGUMENT
        }
    })
}

#[unsafe(no_mangle)]
pub unsafe extern "system" fn Java_ca_pd_lib_internal_PdlibNative_pipelinePoseOnDirect(
    env: *mut JNIEnv,
    _cls: jclass,
    handle: jlong,
    port_utf8: jobject,
    out_buf: jobject,
) -> jint {
    jni_guard_i32(|| {
        if handle == 0 {
            return PDLIB_E_ARGUMENT;
        }
        // SAFETY: Valid direct ByteBuffers verified for UTF-8 and 176 bytes.
        let (Some(p), Some(dst)) = (unsafe { direct_buf_str(env, port_utf8) }, unsafe {
            direct_buf_ptr_mut(env, out_buf, (18 + 4) * 8)
        }) else {
            return PDLIB_E_ARGUMENT;
        };
        // SAFETY: Valid `PdPipeline` handle.
        let (doubles, longs) = unsafe { &*(handle as *const PdPipeline) }
            .0
            .with_pose_on_latest(p, pose_snapshot_buffers);
        // SAFETY: Capacity >= 176 bytes verified above.
        unsafe { write_direct_doubles_longs(dst, &doubles, &longs) };
        PDLIB_OK
    })
}

#[unsafe(no_mangle)]
pub unsafe extern "system" fn Java_ca_pd_lib_internal_PdlibNative_pipelineOutputJson(
    env: *mut JNIEnv,
    _cls: jclass,
    handle: jlong,
    port: jstring,
    out_doubles: jdoubleArray,
    out_longs: jlongArray,
) -> jstring {
    catch_unwind(AssertUnwindSafe(|| {
        if handle == 0 {
            return std::ptr::null_mut();
        }
        // SAFETY: Valid JVM string & `PdPipeline` handle.
        unsafe {
            with_jstring_str(env, port, |p| {
                (&*(handle as *const PdPipeline)).0.with_output_latest(
                    p,
                    |sample, age_s, status| {
                        let doubles = [age_s];
                        let (vt, ts, seq, val_ref) = match sample {
                            Some(s) => (
                                value_type_to_c(s.value.value_type()),
                                s.timestamp_ns,
                                s.generation,
                                &s.value,
                            ),
                            None => (PDLIB_VAL_NULL, 0, 0, &Value::Null),
                        };
                        let longs = [
                            i64::from(vt),
                            i64::from(status_to_c(status)),
                            ts as i64,
                            seq as i64,
                        ];
                        let _ = write_jdouble_array(env, out_doubles, &doubles);
                        let _ = write_jlong_array(env, out_longs, &longs);
                        value_to_jstring(env, val_ref)
                    },
                )
            })
        }
        .unwrap_or(std::ptr::null_mut())
    }))
    .unwrap_or(std::ptr::null_mut())
}

/// Zero-alloc direct-buffer port reader: writes `[age_s, float_val]` (doubles) and
/// `[value_type, status, timestamp_ns, sequence, int_val, bool_val]` (longs) into
/// a 64-byte direct ByteBuffer, returning `null` for primitive scalar types (`Null`,
/// `Bool`, `Int`, `Float`) and a JSON `jstring` ONLY for `String`/`FloatArray`/`Bytes`/`Json`.
#[unsafe(no_mangle)]
pub unsafe extern "system" fn Java_ca_pd_lib_internal_PdlibNative_pipelineOutputDirect(
    env: *mut JNIEnv,
    _cls: jclass,
    handle: jlong,
    port_utf8: jobject,
    out_buf: jobject,
) -> jstring {
    catch_unwind(AssertUnwindSafe(|| {
        if handle == 0 {
            return std::ptr::null_mut();
        }
        // SAFETY: Valid direct ByteBuffers verified for UTF-8 and 64 bytes.
        let (Some(p), Some(dst)) = (unsafe { direct_buf_str(env, port_utf8) }, unsafe {
            direct_buf_ptr_mut(env, out_buf, (2 + 6) * 8)
        }) else {
            return std::ptr::null_mut();
        };
        // SAFETY: Valid `PdPipeline` handle.
        unsafe { &*(handle as *const PdPipeline) }
            .0
            .with_output_latest(p, |sample, age_s, status| {
                let (vt, ts, seq, fval, ival, bval, need_jstr, val_ref) = match sample {
                    Some(s) => {
                        let v = &s.value;
                        let need = !matches!(
                            v,
                            Value::Null | Value::Bool(_) | Value::Int(_) | Value::Float(_)
                        );
                        (
                            value_type_to_c(v.value_type()),
                            s.timestamp_ns,
                            s.generation,
                            v.as_f64().unwrap_or(0.0),
                            v.as_i64().unwrap_or(0),
                            i64::from(v.as_bool().unwrap_or(false)),
                            need,
                            v,
                        )
                    }
                    None => (PDLIB_VAL_NULL, 0, 0, 0.0, 0, 0, false, &Value::Null),
                };
                let doubles = [age_s, fval];
                let longs = [
                    i64::from(vt),
                    i64::from(status_to_c(status)),
                    ts as i64,
                    seq as i64,
                    ival,
                    bval,
                ];
                // SAFETY: Capacity >= 64 bytes verified above.
                unsafe { write_direct_doubles_longs(dst, &doubles, &longs) };
                if need_jstr {
                    // SAFETY: Valid JNIEnv.
                    unsafe { value_to_jstring(env, val_ref) }
                } else {
                    std::ptr::null_mut()
                }
            })
    }))
    .unwrap_or(std::ptr::null_mut())
}

#[unsafe(no_mangle)]
pub unsafe extern "system" fn Java_ca_pd_lib_internal_PdlibNative_pipelinePortsJson(
    env: *mut JNIEnv,
    _cls: jclass,
    handle: jlong,
) -> jstring {
    catch_unwind(AssertUnwindSafe(|| {
        if handle == 0 {
            return std::ptr::null_mut();
        }
        // SAFETY: Valid `PdPipeline` handle.
        let ports = unsafe { &*(handle as *const PdPipeline) }.0.ports();
        let json = serde_json::to_string(&ports).unwrap_or_else(|_| "[]".to_owned());
        // SAFETY: Valid JNIEnv.
        unsafe { string_to_jstring(env, &json) }
    }))
    .unwrap_or(std::ptr::null_mut())
}

#[unsafe(no_mangle)]
pub unsafe extern "system" fn Java_ca_pd_lib_internal_PdlibNative_pipelineSetParamJson(
    env: *mut JNIEnv,
    _cls: jclass,
    handle: jlong,
    key: jstring,
    value_json: jstring,
) -> jint {
    jni_guard_i32(|| {
        if handle == 0 {
            return PDLIB_E_ARGUMENT;
        }
        // SAFETY: Valid JVM strings.
        let (Some(k), Some(vj)) = (unsafe { jstring_to_string(env, key) }, unsafe {
            jstring_to_string(env, value_json)
        }) else {
            return PDLIB_E_ARGUMENT;
        };
        let Ok(parsed) = serde_json::from_slice::<serde_json::Value>(vj.as_bytes()) else {
            return PDLIB_E_ARGUMENT;
        };
        // SAFETY: Valid `PdPipeline` handle.
        match unsafe { &*(handle as *const PdPipeline) }
            .0
            .set_param(&k, Value::from_json(parsed))
        {
            Ok(()) => PDLIB_OK,
            Err(_) => PDLIB_E_INTERNAL,
        }
    })
}

#[unsafe(no_mangle)]
pub unsafe extern "system" fn Java_ca_pd_lib_internal_PdlibNative_pipelineActivate(
    _env: *mut JNIEnv,
    _cls: jclass,
    handle: jlong,
) -> jint {
    jni_guard_i32(|| {
        if handle == 0 {
            return PDLIB_E_ARGUMENT;
        }
        // SAFETY: Valid `PdPipeline` handle.
        match unsafe { &*(handle as *const PdPipeline) }.0.activate() {
            Ok(()) => PDLIB_OK,
            Err(_) => PDLIB_E_INTERNAL,
        }
    })
}

#[unsafe(no_mangle)]
pub unsafe extern "system" fn Java_ca_pd_lib_internal_PdlibNative_pipelineTags(
    env: *mut JNIEnv,
    _cls: jclass,
    handle: jlong,
) -> jdoubleArray {
    catch_unwind(AssertUnwindSafe(|| {
        if handle == 0 {
            return std::ptr::null_mut();
        }
        // SAFETY: Valid `PdPipeline` handle & JNIEnv.
        unsafe { &*(handle as *const PdPipeline) }
            .0
            .with_tags_latest(|sample, _, _| {
                let tags = sample.map_or(&[][..], |s| s.value.as_slice());
                unsafe { tags_to_jdouble_array(env, tags) }
            })
    }))
    .unwrap_or(std::ptr::null_mut())
}

#[unsafe(no_mangle)]
pub unsafe extern "system" fn Java_ca_pd_lib_internal_PdlibNative_pipelineTagsOn(
    env: *mut JNIEnv,
    _cls: jclass,
    handle: jlong,
    port: jstring,
) -> jdoubleArray {
    catch_unwind(AssertUnwindSafe(|| {
        if handle == 0 {
            return std::ptr::null_mut();
        }
        // SAFETY: Valid JVM string & `PdPipeline` handle.
        unsafe {
            with_jstring_str(env, port, |p| {
                (&*(handle as *const PdPipeline))
                    .0
                    .with_tags_on_latest(p, |sample, _, _| {
                        let tags = sample.map_or(&[][..], |s| s.value.as_slice());
                        tags_to_jdouble_array(env, tags)
                    })
            })
        }
        .unwrap_or(std::ptr::null_mut())
    }))
    .unwrap_or(std::ptr::null_mut())
}

#[unsafe(no_mangle)]
pub unsafe extern "system" fn Java_ca_pd_lib_internal_PdlibNative_pipelineHasTag(
    _env: *mut JNIEnv,
    _cls: jclass,
    handle: jlong,
    tag_id: jint,
) -> jboolean {
    if handle == 0 {
        return false;
    }
    // SAFETY: Valid `PdPipeline` handle.
    catch_unwind(AssertUnwindSafe(|| {
        unsafe { &*(handle as *const PdPipeline) }.0.has_tag(tag_id)
    }))
    .unwrap_or(false)
}

#[unsafe(no_mangle)]
pub unsafe extern "system" fn Java_ca_pd_lib_internal_PdlibNative_pipelineTriggerJson(
    env: *mut JNIEnv,
    _cls: jclass,
    handle: jlong,
    topic: jstring,
    value_json: jstring,
) -> jint {
    jni_guard_i32(|| {
        if handle == 0 {
            return PDLIB_E_ARGUMENT;
        }
        // SAFETY: Valid JVM strings.
        let Some(t) = (unsafe { jstring_to_string(env, topic) }) else {
            return PDLIB_E_ARGUMENT;
        };
        // SAFETY: Valid JVM string or null.
        let val = match unsafe { jstring_to_string(env, value_json) } {
            Some(vj) if !vj.trim().is_empty() => match serde_json::from_str(&vj) {
                Ok(parsed) => Value::from_json(parsed),
                Err(_) => return PDLIB_E_ARGUMENT,
            },
            _ => Value::Bool(true),
        };
        // SAFETY: Valid `PdPipeline` handle.
        match unsafe { &*(handle as *const PdPipeline) }
            .0
            .trigger(&t, val)
        {
            Ok(()) => PDLIB_OK,
            Err(_) => PDLIB_E_INTERNAL,
        }
    })
}

#[unsafe(no_mangle)]
pub unsafe extern "system" fn Java_ca_pd_lib_internal_PdlibNative_imuNew(
    env: *mut JNIEnv,
    _cls: jclass,
    target: jstring,
) -> jlong {
    catch_unwind(AssertUnwindSafe(|| {
        // SAFETY: Valid JVM string.
        let Some(t) = (unsafe { jstring_to_string(env, target) }) else {
            return 0;
        };
        Box::into_raw(Box::new(PdImu(Imu::new(t)))) as jlong
    }))
    .unwrap_or(0)
}

#[unsafe(no_mangle)]
pub unsafe extern "system" fn Java_ca_pd_lib_internal_PdlibNative_imuFree(
    _env: *mut JNIEnv,
    _cls: jclass,
    handle: jlong,
) {
    if handle != 0 {
        // SAFETY: Valid `PdImu` handle.
        let _ = catch_unwind(AssertUnwindSafe(|| unsafe {
            drop(Box::from_raw(handle as *mut PdImu));
        }));
    }
}

#[unsafe(no_mangle)]
pub unsafe extern "system" fn Java_ca_pd_lib_internal_PdlibNative_imuSample(
    env: *mut JNIEnv,
    _cls: jclass,
    handle: jlong,
    out_doubles: jdoubleArray,
    out_longs: jlongArray,
) -> jint {
    jni_guard_i32(|| {
        if handle == 0 {
            return PDLIB_E_ARGUMENT;
        }
        // SAFETY: Valid `PdImu` handle.
        let (doubles, longs) = unsafe { &*(handle as *const PdImu) }
            .0
            .with_sample_latest(imu_snapshot_buffers);
        // SAFETY: Output arrays validated inside helpers.
        if unsafe {
            write_jdouble_array(env, out_doubles, &doubles)
                && write_jlong_array(env, out_longs, &longs)
        } {
            PDLIB_OK
        } else {
            PDLIB_E_ARGUMENT
        }
    })
}

#[unsafe(no_mangle)]
pub unsafe extern "system" fn Java_ca_pd_lib_internal_PdlibNative_imuSampleDirect(
    env: *mut JNIEnv,
    _cls: jclass,
    handle: jlong,
    out_buf: jobject,
) -> jint {
    jni_guard_i32(|| {
        if handle == 0 {
            return PDLIB_E_ARGUMENT;
        }
        // SAFETY: Valid JNIEnv and direct ByteBuffer checked for 176 bytes.
        let Some(dst) = (unsafe { direct_buf_ptr_mut(env, out_buf, (19 + 3) * 8) }) else {
            return PDLIB_E_ARGUMENT;
        };
        // SAFETY: Valid `PdImu` handle.
        let (doubles, longs) = unsafe { &*(handle as *const PdImu) }
            .0
            .with_sample_latest(imu_snapshot_buffers);
        // SAFETY: Capacity >= 176 bytes verified above.
        unsafe { write_direct_doubles_longs(dst, &doubles, &longs) };
        PDLIB_OK
    })
}

#[unsafe(no_mangle)]
pub unsafe extern "system" fn Java_ca_pd_lib_internal_PdlibNative_imuZeroYaw(
    _env: *mut JNIEnv,
    _cls: jclass,
    handle: jlong,
) -> jint {
    jni_guard_i32(|| {
        if handle == 0 {
            return PDLIB_E_ARGUMENT;
        }
        // SAFETY: Valid `PdImu` handle.
        let _ = unsafe { &*(handle as *const PdImu) }.0.zero_yaw();
        PDLIB_OK
    })
}

#[unsafe(no_mangle)]
pub unsafe extern "system" fn Java_ca_pd_lib_internal_PdlibNative_ledNew(
    env: *mut JNIEnv,
    _cls: jclass,
    target: jstring,
) -> jlong {
    catch_unwind(AssertUnwindSafe(|| {
        // SAFETY: Valid JVM string.
        let Some(t) = (unsafe { jstring_to_string(env, target) }) else {
            return 0;
        };
        Box::into_raw(Box::new(PdLedRing(LedRing::new(t)))) as jlong
    }))
    .unwrap_or(0)
}

#[unsafe(no_mangle)]
pub unsafe extern "system" fn Java_ca_pd_lib_internal_PdlibNative_ledFree(
    _env: *mut JNIEnv,
    _cls: jclass,
    handle: jlong,
) {
    if handle != 0 {
        // SAFETY: Valid `PdLedRing` handle.
        let _ = catch_unwind(AssertUnwindSafe(|| unsafe {
            drop(Box::from_raw(handle as *mut PdLedRing));
        }));
    }
}

#[unsafe(no_mangle)]
pub unsafe extern "system" fn Java_ca_pd_lib_internal_PdlibNative_ledSet(
    _env: *mut JNIEnv,
    _cls: jclass,
    handle: jlong,
    mode: jint,
    r: jint,
    g: jint,
    b: jint,
    param: jdouble,
) -> jint {
    jni_guard_i32(|| {
        if handle == 0 {
            return PDLIB_E_ARGUMENT;
        }
        let pat = PdLedPattern {
            mode: mode as u32,
            r: r.clamp(0, 255) as u8,
            g: g.clamp(0, 255) as u8,
            b: b.clamp(0, 255) as u8,
            reserved: 0,
            param,
        };
        // SAFETY: Valid `PdLedRing` handle.
        match unsafe { &*(handle as *const PdLedRing) }
            .0
            .set(pat.to_core())
        {
            Ok(()) => PDLIB_OK,
            Err(_) => PDLIB_E_INTERNAL,
        }
    })
}

#[unsafe(no_mangle)]
pub unsafe extern "system" fn Java_ca_pd_lib_internal_PdlibNative_ledPlayAnimation(
    env: *mut JNIEnv,
    _cls: jclass,
    handle: jlong,
    animation: jstring,
    mode: jstring,
    priority: jint,
    duration_ms: jint,
) -> jint {
    jni_guard_i32(|| {
        if handle == 0 {
            return PDLIB_E_ARGUMENT;
        }
        // SAFETY: Valid JVM strings or null.
        let anim = unsafe { jstring_to_string(env, animation) }.unwrap_or_default();
        // SAFETY: Valid JVM strings or null.
        let m = unsafe { jstring_to_string(env, mode) }.unwrap_or_else(|| "queue".to_owned());
        let prio = priority.clamp(0, 100) as u8;
        let dur = duration_ms.max(0) as u32;
        // SAFETY: Valid `PdLedRing` handle.
        match unsafe { &*(handle as *const PdLedRing) }
            .0
            .play_animation(&anim, &m, prio, dur)
        {
            Ok(()) => PDLIB_OK,
            Err(_) => PDLIB_E_INTERNAL,
        }
    })
}

#[unsafe(no_mangle)]
pub unsafe extern "system" fn Java_ca_pd_lib_internal_PdlibNative_ledRelease(
    _env: *mut JNIEnv,
    _cls: jclass,
    handle: jlong,
) -> jint {
    jni_guard_i32(|| {
        if handle == 0 {
            return PDLIB_E_ARGUMENT;
        }
        // SAFETY: Valid `PdLedRing` handle.
        match unsafe { &*(handle as *const PdLedRing) }.0.release() {
            Ok(()) => PDLIB_OK,
            Err(_) => PDLIB_E_INTERNAL,
        }
    })
}

#[unsafe(no_mangle)]
pub unsafe extern "system" fn Java_ca_pd_lib_internal_PdlibNative_ledAnimationsJson(
    env: *mut JNIEnv,
    _cls: jclass,
    handle: jlong,
) -> jstring {
    catch_unwind(AssertUnwindSafe(|| {
        if handle == 0 {
            return std::ptr::null_mut();
        }
        // SAFETY: Valid `PdLedRing` handle.
        let Ok(names) = unsafe { &*(handle as *const PdLedRing) }.0.animations() else {
            return std::ptr::null_mut();
        };
        let Ok(json) = serde_json::to_string(&names) else {
            return std::ptr::null_mut();
        };
        // SAFETY: Valid JNIEnv.
        unsafe { string_to_jstring(env, &json) }
    }))
    .unwrap_or(std::ptr::null_mut())
}

#[unsafe(no_mangle)]
pub unsafe extern "system" fn Java_ca_pd_lib_internal_PdlibNative_sensorNew(
    env: *mut JNIEnv,
    _cls: jclass,
    target: jstring,
) -> jlong {
    catch_unwind(AssertUnwindSafe(|| {
        // SAFETY: Valid JVM string.
        let Some(t) = (unsafe { jstring_to_string(env, target) }) else {
            return 0;
        };
        Box::into_raw(Box::new(PdSensor(Sensor::new(t)))) as jlong
    }))
    .unwrap_or(0)
}

#[unsafe(no_mangle)]
pub unsafe extern "system" fn Java_ca_pd_lib_internal_PdlibNative_sensorFree(
    _env: *mut JNIEnv,
    _cls: jclass,
    handle: jlong,
) {
    if handle != 0 {
        // SAFETY: Valid `PdSensor` handle.
        let _ = catch_unwind(AssertUnwindSafe(|| unsafe {
            drop(Box::from_raw(handle as *mut PdSensor));
        }));
    }
}

#[unsafe(no_mangle)]
pub unsafe extern "system" fn Java_ca_pd_lib_internal_PdlibNative_sensorScalar(
    env: *mut JNIEnv,
    _cls: jclass,
    handle: jlong,
    field: jstring,
    out_val: jdoubleArray,
    out_longs: jlongArray,
) -> jint {
    jni_guard_i32(|| {
        if handle == 0 {
            return PDLIB_E_ARGUMENT;
        }
        // SAFETY: Valid JVM string & `PdSensor` handle.
        let Some((vals, longs)) = (unsafe {
            with_jstring_str(env, field, |f| {
                (&*(handle as *const PdSensor))
                    .0
                    .with_scalar_latest(f, |s, age_s, status| {
                        if let Some(s) = s {
                            (
                                [s.value, age_s],
                                [
                                    s.timestamp_ns as i64,
                                    i64::from(status_to_c(status)),
                                    s.generation as i64,
                                ],
                            )
                        } else {
                            ([0.0, age_s], [0, i64::from(status_to_c(status)), 0])
                        }
                    })
            })
        }) else {
            return PDLIB_E_ARGUMENT;
        };
        // SAFETY: Output arrays validated inside helpers.
        if unsafe {
            write_jdouble_array(env, out_val, &vals) && write_jlong_array(env, out_longs, &longs)
        } {
            PDLIB_OK
        } else {
            PDLIB_E_ARGUMENT
        }
    })
}

#[unsafe(no_mangle)]
pub unsafe extern "system" fn Java_ca_pd_lib_internal_PdlibNative_sensorScalarDirect(
    env: *mut JNIEnv,
    _cls: jclass,
    handle: jlong,
    field_utf8: jobject,
    out_buf: jobject,
) -> jint {
    jni_guard_i32(|| {
        if handle == 0 {
            return PDLIB_E_ARGUMENT;
        }
        // SAFETY: Valid direct ByteBuffers verified for UTF-8 and 40 bytes.
        let (Some(f), Some(dst)) = (unsafe { direct_buf_str(env, field_utf8) }, unsafe {
            direct_buf_ptr_mut(env, out_buf, (2 + 3) * 8)
        }) else {
            return PDLIB_E_ARGUMENT;
        };
        // SAFETY: Valid `PdSensor` handle.
        let (vals, longs) = unsafe { &*(handle as *const PdSensor) }
            .0
            .with_scalar_latest(f, |s, age_s, status| {
                if let Some(s) = s {
                    (
                        [s.value, age_s],
                        [
                            s.timestamp_ns as i64,
                            i64::from(status_to_c(status)),
                            s.generation as i64,
                        ],
                    )
                } else {
                    ([0.0, age_s], [0, i64::from(status_to_c(status)), 0])
                }
            });
        // SAFETY: Capacity >= 40 bytes verified above.
        unsafe { write_direct_doubles_longs(dst, &vals, &longs) };
        PDLIB_OK
    })
}

#[unsafe(no_mangle)]
pub unsafe extern "system" fn Java_ca_pd_lib_internal_PdlibNative_simInjectPose(
    env: *mut JNIEnv,
    _cls: jclass,
    target: jstring,
    pipeline: jstring,
    x: jdouble,
    y: jdouble,
    z: jdouble,
    qw: jdouble,
    qx: jdouble,
    qy: jdouble,
    qz: jdouble,
    ts_ns: jlong,
    tag_count: jint,
    avg_dist: jdouble,
    ambiguity: jdouble,
) -> jint {
    jni_guard_i32(|| {
        // SAFETY: Valid JVM strings.
        let (Some(t), Some(p)) = (unsafe { jstring_to_string(env, target) }, unsafe {
            jstring_to_string(env, pipeline)
        }) else {
            return PDLIB_E_ARGUMENT;
        };
        let est = PoseEstimate {
            pose: Pose3d::new(Vec3::new(x, y, z), Quaternion::new(qw, qx, qy, qz)),
            timestamp_ns: ts_ns as u64,
            tag_count: tag_count as u32,
            avg_tag_dist_m: avg_dist,
            ambiguity,
            ..PoseEstimate::default()
        };
        crate::sim_handle().inject_pose(&t, &p, est);
        PDLIB_OK
    })
}

#[unsafe(no_mangle)]
pub unsafe extern "system" fn Java_ca_pd_lib_internal_PdlibNative_simInjectTags(
    env: *mut JNIEnv,
    _cls: jclass,
    target: jstring,
    pipeline: jstring,
    packed: jdoubleArray,
    ts_ns: jlong,
) -> jint {
    jni_guard_i32(|| {
        const STRIDE: usize = 28;
        // SAFETY: Valid JVM strings.
        let (Some(t), Some(p)) = (unsafe { jstring_to_string(env, target) }, unsafe {
            jstring_to_string(env, pipeline)
        }) else {
            return PDLIB_E_ARGUMENT;
        };
        let mut tags = Vec::new();
        if !packed.is_null() {
            // SAFETY: Valid JNIEnv and jdoubleArray.
            let vtable = unsafe { (**env).v1_1 };
            // SAFETY: Valid JNI array.
            let len = unsafe { (vtable.GetArrayLength)(env, packed) };
            if len < 0 || !(len as usize).is_multiple_of(STRIDE) {
                return PDLIB_E_ARGUMENT;
            }
            if len > 0 {
                let mut raw = vec![0.0_f64; len as usize];
                // SAFETY: Valid buffer matching array length.
                unsafe { (vtable.GetDoubleArrayRegion)(env, packed, 0, len, raw.as_mut_ptr()) };
                let (chunks, _) = raw.as_chunks::<STRIDE>();
                tags.reserve(chunks.len());
                for c in chunks {
                    let flags = c[27].round() as i64;
                    tags.push(TagDetection {
                        camera_to_tag: Pose3d::new(
                            Vec3::new(c[0], c[1], c[2]),
                            Quaternion::new(c[3], c[4], c[5], c[6]),
                        ),
                        robot_to_tag: Pose3d::new(
                            Vec3::new(c[7], c[8], c[9]),
                            Quaternion::new(c[10], c[11], c[12], c[13]),
                        ),
                        center: Point2d { x: c[14], y: c[15] },
                        corners: [
                            Point2d { x: c[16], y: c[17] },
                            Point2d { x: c[18], y: c[19] },
                            Point2d { x: c[20], y: c[21] },
                            Point2d { x: c[22], y: c[23] },
                        ],
                        decision_margin: c[24],
                        ambiguity: c[25],
                        id: c[26].round() as i32,
                        hamming: (flags & 0xff) as u8,
                        has_pose: (flags & 256) != 0,
                    });
                }
            }
        }
        crate::sim_handle().inject_tags(&t, &p, tags, ts_ns as u64);
        PDLIB_OK
    })
}

#[unsafe(no_mangle)]
pub unsafe extern "system" fn Java_ca_pd_lib_internal_PdlibNative_simInjectPortJson(
    env: *mut JNIEnv,
    _cls: jclass,
    target: jstring,
    pipeline: jstring,
    port: jstring,
    value_json: jstring,
    ts_ns: jlong,
) -> jint {
    jni_guard_i32(|| {
        // SAFETY: Valid JVM strings.
        let (Some(t), Some(p), Some(port_name), Some(vj)) = (
            unsafe { jstring_to_string(env, target) },
            unsafe { jstring_to_string(env, pipeline) },
            unsafe { jstring_to_string(env, port) },
            unsafe { jstring_to_string(env, value_json) },
        ) else {
            return PDLIB_E_ARGUMENT;
        };
        let Ok(parsed) = serde_json::from_slice::<serde_json::Value>(vj.as_bytes()) else {
            return PDLIB_E_ARGUMENT;
        };
        crate::sim_handle().inject_port(&t, &p, &port_name, Value::from_json(parsed), ts_ns as u64);
        PDLIB_OK
    })
}

#[unsafe(no_mangle)]
pub unsafe extern "system" fn Java_ca_pd_lib_internal_PdlibNative_simInjectImu(
    env: *mut JNIEnv,
    _cls: jclass,
    target: jstring,
    qw: jdouble,
    qx: jdouble,
    qy: jdouble,
    qz: jdouble,
    roll: jdouble,
    pitch: jdouble,
    yaw: jdouble,
    ax: jdouble,
    ay: jdouble,
    az: jdouble,
    gx: jdouble,
    gy: jdouble,
    gz: jdouble,
    rate_hz: jdouble,
    ts_ns: jlong,
) -> jint {
    jni_guard_i32(|| {
        // SAFETY: Valid JVM string.
        let Some(t) = (unsafe { jstring_to_string(env, target) }) else {
            return PDLIB_E_ARGUMENT;
        };
        let sample = ImuSample {
            orientation: Quaternion::new(qw, qx, qy, qz),
            roll_rad: roll,
            pitch_rad: pitch,
            yaw_rad: yaw,
            accel_mps2: Vec3::new(ax, ay, az),
            gyro_radps: Vec3::new(gx, gy, gz),
            rate_hz,
            ..ImuSample::default()
        };
        crate::sim_handle().inject_imu(&t, sample, ts_ns as u64);
        PDLIB_OK
    })
}

#[unsafe(no_mangle)]
pub unsafe extern "system" fn Java_ca_pd_lib_internal_PdlibNative_simInjectScalar(
    env: *mut JNIEnv,
    _cls: jclass,
    target: jstring,
    field: jstring,
    value: jdouble,
    ts_ns: jlong,
) -> jint {
    jni_guard_i32(|| {
        // SAFETY: Valid JVM strings.
        let (Some(t), Some(f)) = (unsafe { jstring_to_string(env, target) }, unsafe {
            jstring_to_string(env, field)
        }) else {
            return PDLIB_E_ARGUMENT;
        };
        crate::sim_handle().inject_scalar(&t, &f, value, ts_ns as u64);
        PDLIB_OK
    })
}

#[unsafe(no_mangle)]
pub unsafe extern "system" fn Java_ca_pd_lib_internal_PdlibNative_simCameraNew(
    env: *mut JNIEnv,
    _cls: jclass,
    target: jstring,
) -> jlong {
    catch_unwind(AssertUnwindSafe(|| {
        // SAFETY: Valid JVM string.
        let Some(t) = (unsafe { jstring_to_string(env, target) }) else {
            return 0;
        };
        Box::into_raw(Box::new(PdSimCamera(SimCamera::new(t)))) as jlong
    }))
    .unwrap_or(0)
}

#[unsafe(no_mangle)]
pub unsafe extern "system" fn Java_ca_pd_lib_internal_PdlibNative_simCameraFree(
    _env: *mut JNIEnv,
    _cls: jclass,
    handle: jlong,
) {
    if handle != 0 {
        // SAFETY: Valid `PdSimCamera` handle.
        let _ = catch_unwind(AssertUnwindSafe(|| unsafe {
            drop(Box::from_raw(handle as *mut PdSimCamera));
        }));
    }
}

#[unsafe(no_mangle)]
pub unsafe extern "system" fn Java_ca_pd_lib_internal_PdlibNative_simCameraSetRobotPose(
    _env: *mut JNIEnv,
    _cls: jclass,
    handle: jlong,
    x: jdouble,
    y: jdouble,
    z: jdouble,
    qw: jdouble,
    qx: jdouble,
    qy: jdouble,
    qz: jdouble,
) -> jint {
    jni_guard_i32(|| {
        if handle == 0 {
            return PDLIB_E_ARGUMENT;
        }
        // SAFETY: Valid `PdSimCamera` handle.
        match unsafe { &*(handle as *const PdSimCamera) }
            .0
            .set_robot_pose(x, y, z, qw, qx, qy, qz)
        {
            Ok(()) => PDLIB_OK,
            Err(_) => PDLIB_E_INTERNAL,
        }
    })
}

#[unsafe(no_mangle)]
pub unsafe extern "system" fn Java_ca_pd_lib_internal_PdlibNative_simCameraSetCameraPose(
    _env: *mut JNIEnv,
    _cls: jclass,
    handle: jlong,
    x: jdouble,
    y: jdouble,
    z: jdouble,
    qw: jdouble,
    qx: jdouble,
    qy: jdouble,
    qz: jdouble,
) -> jint {
    jni_guard_i32(|| {
        if handle == 0 {
            return PDLIB_E_ARGUMENT;
        }
        // SAFETY: Valid `PdSimCamera` handle.
        match unsafe { &*(handle as *const PdSimCamera) }
            .0
            .set_camera_pose(x, y, z, qw, qx, qy, qz)
        {
            Ok(()) => PDLIB_OK,
            Err(_) => PDLIB_E_INTERNAL,
        }
    })
}

#[unsafe(no_mangle)]
pub unsafe extern "system" fn Java_ca_pd_lib_internal_PdlibNative_simCameraSetSensorConfig(
    env: *mut JNIEnv,
    _cls: jclass,
    handle: jlong,
    width: jint,
    height: jint,
    fps: jdouble,
    hfov_deg: jdouble,
    lens_model: jstring,
    exposure_us: jdouble,
    gain_db: jdouble,
    scene: jstring,
) -> jint {
    jni_guard_i32(|| {
        if handle == 0 || width <= 0 || height <= 0 {
            return PDLIB_E_ARGUMENT;
        }
        // SAFETY: Valid JVM strings or null.
        let lens = unsafe { jstring_to_string(env, lens_model) }
            .filter(|s| !s.is_empty())
            .unwrap_or_else(|| "pinhole".to_owned());
        // SAFETY: Valid JVM strings or null.
        let scene_str = unsafe { jstring_to_string(env, scene) }
            .filter(|s| !s.is_empty())
            .unwrap_or_else(|| "frc2026_rebuilt".to_owned());
        let cfg = SimSensorConfig {
            width: width as u32,
            height: height as u32,
            fps,
            hfov_deg,
            lens_model: lens,
            exposure_us,
            gain_db,
            scene: scene_str,
        };
        // SAFETY: Valid `PdSimCamera` handle.
        match unsafe { &*(handle as *const PdSimCamera) }
            .0
            .set_sensor_config(&cfg)
        {
            Ok(()) => PDLIB_OK,
            Err(_) => PDLIB_E_INTERNAL,
        }
    })
}

#[unsafe(no_mangle)]
pub unsafe extern "system" fn Java_ca_pd_lib_internal_PdlibNative_simCameraIsConnected(
    _env: *mut JNIEnv,
    _cls: jclass,
    handle: jlong,
) -> jboolean {
    if handle == 0 {
        return false;
    }
    // SAFETY: Valid `PdSimCamera` handle.
    catch_unwind(AssertUnwindSafe(|| {
        unsafe { &*(handle as *const PdSimCamera) }.0.is_connected()
    }))
    .unwrap_or(false)
}

#[unsafe(no_mangle)]
pub unsafe extern "system" fn Java_ca_pd_lib_internal_PdlibNative_simCameraWaitConnected(
    _env: *mut JNIEnv,
    _cls: jclass,
    handle: jlong,
    timeout_ms: jint,
) -> jboolean {
    if handle == 0 {
        return false;
    }
    // SAFETY: Valid `PdSimCamera` handle.
    catch_unwind(AssertUnwindSafe(|| {
        unsafe { &*(handle as *const PdSimCamera) }
            .0
            .wait_connected(Duration::from_millis(timeout_ms.max(0) as u64))
    }))
    .unwrap_or(false)
}

#[unsafe(no_mangle)]
pub unsafe extern "system" fn Java_ca_pd_lib_internal_PdlibNative_simLocateBundle(
    env: *mut JNIEnv,
    _cls: jclass,
    explicit_path: jstring,
) -> jstring {
    catch_unwind(AssertUnwindSafe(|| {
        // SAFETY: Valid JVM string or null.
        let explicit = unsafe { jstring_to_string(env, explicit_path) }
            .filter(|s| !s.is_empty())
            .map(PathBuf::from);
        match SimBundle::locate(explicit.as_deref()) {
            Ok(p) => {
                // SAFETY: Valid JNIEnv.
                unsafe { string_to_jstring(env, &p.to_string_lossy()) }
            }
            Err(e) => {
                remember(&e.to_string());
                std::ptr::null_mut()
            }
        }
    }))
    .unwrap_or(std::ptr::null_mut())
}

#[unsafe(no_mangle)]
pub unsafe extern "system" fn Java_ca_pd_lib_internal_PdlibNative_simDownloadReleaseBundle(
    env: *mut JNIEnv,
    _cls: jclass,
    version: jstring,
    dest_dir: jstring,
) -> jstring {
    catch_unwind(AssertUnwindSafe(|| {
        // SAFETY: Valid JVM strings or null.
        let Some(ver) = (unsafe { jstring_to_string(env, version) }) else {
            return std::ptr::null_mut();
        };
        let dest = unsafe { jstring_to_string(env, dest_dir) }
            .filter(|s| !s.is_empty())
            .map(PathBuf::from);
        match SimBundle::download_release_bundle(&ver, dest.as_deref()) {
            Ok(p) => {
                // SAFETY: Valid JNIEnv.
                unsafe { string_to_jstring(env, &p.to_string_lossy()) }
            }
            Err(e) => {
                remember(&e.to_string());
                std::ptr::null_mut()
            }
        }
    }))
    .unwrap_or(std::ptr::null_mut())
}

#[unsafe(no_mangle)]
pub unsafe extern "system" fn Java_ca_pd_lib_internal_PdlibNative_simLaunch(
    env: *mut JNIEnv,
    _cls: jclass,
    name: jstring,
    bundle_path: jstring,
    scene: jstring,
    width: jint,
    height: jint,
    fps: jdouble,
    hfov_deg: jdouble,
    lens_model: jstring,
    ready_timeout_ms: jint,
) -> jlong {
    catch_unwind(AssertUnwindSafe(|| {
        let mut opts = SimLaunchOptions::default();
        // SAFETY: Valid JVM strings or null.
        if let Some(n) = unsafe { jstring_to_string(env, name) }.filter(|s| !s.is_empty()) {
            opts.name = n;
        }
        if let Some(bp) = unsafe { jstring_to_string(env, bundle_path) }.filter(|s| !s.is_empty()) {
            opts.bundle_path = Some(PathBuf::from(bp));
        }
        if let Some(sc) = unsafe { jstring_to_string(env, scene) }.filter(|s| !s.is_empty()) {
            opts.scene = sc.clone();
            opts.sensor.scene = sc;
        }
        if width > 0 {
            opts.sensor.width = width as u32;
        }
        if height > 0 {
            opts.sensor.height = height as u32;
        }
        if fps > 0.0 && fps.is_finite() {
            opts.sensor.fps = fps;
        }
        if hfov_deg > 0.0 && hfov_deg.is_finite() {
            opts.sensor.hfov_deg = hfov_deg;
        }
        if let Some(lm) = unsafe { jstring_to_string(env, lens_model) }.filter(|s| !s.is_empty()) {
            opts.sensor.lens_model = lm;
        }
        if ready_timeout_ms > 0 {
            opts.ready_timeout = Duration::from_millis(ready_timeout_ms as u64);
        }
        match SimCamera::launch(opts) {
            Ok(managed) => Box::into_raw(Box::new(PdManagedSimCamera(managed))) as jlong,
            Err(e) => {
                remember(&e.to_string());
                0
            }
        }
    }))
    .unwrap_or(0)
}

#[unsafe(no_mangle)]
pub unsafe extern "system" fn Java_ca_pd_lib_internal_PdlibNative_simManagedFree(
    _env: *mut JNIEnv,
    _cls: jclass,
    handle: jlong,
) {
    if handle != 0 {
        // SAFETY: Valid `PdManagedSimCamera` handle.
        let _ = catch_unwind(AssertUnwindSafe(|| unsafe {
            drop(Box::from_raw(handle as *mut PdManagedSimCamera));
        }));
    }
}

#[unsafe(no_mangle)]
pub unsafe extern "system" fn Java_ca_pd_lib_internal_PdlibNative_simManagedStop(
    _env: *mut JNIEnv,
    _cls: jclass,
    handle: jlong,
) -> jint {
    jni_guard_i32(|| {
        if handle == 0 {
            return PDLIB_E_ARGUMENT;
        }
        // SAFETY: Valid `PdManagedSimCamera` handle.
        unsafe { &*(handle as *const PdManagedSimCamera) }.0.stop();
        PDLIB_OK
    })
}

#[unsafe(no_mangle)]
pub unsafe extern "system" fn Java_ca_pd_lib_internal_PdlibNative_simManagedCamera(
    _env: *mut JNIEnv,
    _cls: jclass,
    handle: jlong,
) -> jlong {
    if handle == 0 {
        return 0;
    }
    catch_unwind(AssertUnwindSafe(|| {
        // SAFETY: Valid `PdManagedSimCamera` handle.
        let cam = unsafe { &*(handle as *const PdManagedSimCamera) }
            .0
            .camera()
            .clone();
        Box::into_raw(Box::new(PdSimCamera(cam))) as jlong
    }))
    .unwrap_or(0)
}

#[unsafe(no_mangle)]
pub unsafe extern "system" fn Java_ca_pd_lib_internal_PdlibNative_simManagedRaze(
    _env: *mut JNIEnv,
    _cls: jclass,
    handle: jlong,
) -> jlong {
    if handle == 0 {
        return 0;
    }
    catch_unwind(AssertUnwindSafe(|| {
        // SAFETY: Valid `PdManagedSimCamera` handle.
        let raze = unsafe { &*(handle as *const PdManagedSimCamera) }.0.raze();
        Box::into_raw(Box::new(PdRaze(raze))) as jlong
    }))
    .unwrap_or(0)
}

#[unsafe(no_mangle)]
pub unsafe extern "system" fn Java_ca_pd_lib_internal_PdlibNative_simManagedOrionAddr(
    env: *mut JNIEnv,
    _cls: jclass,
    handle: jlong,
) -> jstring {
    if handle == 0 {
        return std::ptr::null_mut();
    }
    catch_unwind(AssertUnwindSafe(|| {
        // SAFETY: Valid `PdManagedSimCamera` handle & JNIEnv.
        let addr = unsafe { &*(handle as *const PdManagedSimCamera) }
            .0
            .orion_addr();
        unsafe { string_to_jstring(env, addr) }
    }))
    .unwrap_or(std::ptr::null_mut())
}

#[unsafe(no_mangle)]
pub unsafe extern "system" fn Java_ca_pd_lib_internal_PdlibNative_simManagedHttpUrl(
    env: *mut JNIEnv,
    _cls: jclass,
    handle: jlong,
) -> jstring {
    if handle == 0 {
        return std::ptr::null_mut();
    }
    catch_unwind(AssertUnwindSafe(|| {
        // SAFETY: Valid `PdManagedSimCamera` handle & JNIEnv.
        let url = unsafe { &*(handle as *const PdManagedSimCamera) }
            .0
            .http_url();
        unsafe { string_to_jstring(env, url) }
    }))
    .unwrap_or(std::ptr::null_mut())
}

#[unsafe(no_mangle)]
pub unsafe extern "system" fn Java_ca_pd_lib_internal_PdlibNative_simManagedSimUrl(
    env: *mut JNIEnv,
    _cls: jclass,
    handle: jlong,
) -> jstring {
    if handle == 0 {
        return std::ptr::null_mut();
    }
    catch_unwind(AssertUnwindSafe(|| {
        // SAFETY: Valid `PdManagedSimCamera` handle & JNIEnv.
        let url = unsafe { &*(handle as *const PdManagedSimCamera) }
            .0
            .sim_url();
        unsafe { string_to_jstring(env, url) }
    }))
    .unwrap_or(std::ptr::null_mut())
}
