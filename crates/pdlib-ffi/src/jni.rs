//! Embedded JNI entrypoints (`ca.pd.lib.internal.PdlibNative`) compiled directly into
//! `libpdlib.so` so Java (SystemCore ARM64, roboRIO, desktop) loads one single native library
//! with zero target JDK header dependencies during cross-compilation.
//!
//! # Safety
//! Every exported `Java_ca_pd_lib_internal_PdlibNative_*` function is invoked by the JVM
//! according to the JNI 1.6 calling convention with valid `JNIEnv*` and reference arguments.
#![allow(clippy::missing_safety_doc, clippy::too_many_arguments)]

use crate::types::{
    PDLIB_ABI_MAJOR, PDLIB_ABI_MINOR, PDLIB_E_ARGUMENT, PDLIB_E_INTERNAL, PDLIB_OK, PdLedPattern,
    status_to_c, value_type_to_c,
};
use crate::{PdImu, PdLedRing, PdPipeline, PdRaze, PdSensor, remember};
use jni_sys::{
    JNIEnv, jboolean, jclass, jdouble, jdoubleArray, jint, jlong, jlongArray, jsize, jstring,
};
use pdlib::{
    Config, Imu, ImuSample, LedRing, Pipeline, Pose3d, PoseEstimate, Quaternion, Raze, Sensor,
    SignalStatus, Transform3d, Value, Vec3,
};
use std::ffi::{CStr, CString};
use std::mem::DropGuard;
use std::panic::{AssertUnwindSafe, catch_unwind};
use std::path::PathBuf;
use std::time::Duration;

/// # Safety
/// `env` must be a valid `JNIEnv*`; `s` must be null or a valid `jstring`.
unsafe fn jstring_to_string(env: *mut JNIEnv, s: jstring) -> Option<String> {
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
    // Guarantee `ReleaseStringUTFChars` runs even if allocating/converting `String` unwinds.
    let chars = DropGuard::new(chars, |ptr| {
        // SAFETY: Matches `GetStringUTFChars` on the same valid `JNIEnv` and `jstring`.
        unsafe { (vtable.ReleaseStringUTFChars)(env, s, ptr) };
    });
    // SAFETY: JVM guarantees NUL-terminated modified UTF-8 until `chars` drops.
    let out = unsafe { CStr::from_ptr(*chars) }
        .to_string_lossy()
        .into_owned();
    Some(out)
}

/// # Safety
/// `env` must be a valid `JNIEnv*`.
unsafe fn string_to_jstring(env: *mut JNIEnv, text: &str) -> jstring {
    if env.is_null() {
        return std::ptr::null_mut();
    }
    let clean = CString::new(text.replace('\0', " ")).unwrap_or_default();
    // SAFETY: Valid JNIEnv.
    let vtable = unsafe { (**env).v1_1 };
    // SAFETY: Valid NUL-terminated C string.
    unsafe { (vtable.NewStringUTF)(env, clean.as_ptr()) }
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

fn jni_guard_i32(f: impl FnOnce() -> jint) -> jint {
    match catch_unwind(AssertUnwindSafe(f)) {
        Ok(v) => v,
        Err(_) => {
            remember("JNI entrypoint panicked");
            PDLIB_E_INTERNAL
        }
    }
}

fn fill_pose_arrays(
    env: *mut JNIEnv,
    est: &PoseEstimate,
    age_s: f64,
    sequence: u64,
    status: SignalStatus,
    out_doubles: jdoubleArray,
    out_longs: jlongArray,
) -> jint {
    let doubles = [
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
    ];
    let longs = [
        est.timestamp_ns as i64,
        i64::from(est.tag_count),
        i64::from(status_to_c(status)),
        sequence as i64,
    ];
    // SAFETY: Output arrays are validated inside helpers.
    if unsafe {
        write_jdouble_array(env, out_doubles, &doubles) && write_jlong_array(env, out_longs, &longs)
    } {
        PDLIB_OK
    } else {
        PDLIB_E_ARGUMENT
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
        let sig = unsafe { &*(handle as *const PdRaze) }.0.robot_pose();
        fill_pose_arrays(
            env,
            &sig.get(),
            sig.age_seconds(),
            sig.sequence(),
            sig.status(),
            out_doubles,
            out_longs,
        )
    })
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
        let sig = unsafe { &*(handle as *const PdPipeline) }.0.pose();
        fill_pose_arrays(
            env,
            &sig.get(),
            sig.age_seconds(),
            sig.sequence(),
            sig.status(),
            out_doubles,
            out_longs,
        )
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
        // SAFETY: Valid JVM string.
        let Some(p) = (unsafe { jstring_to_string(env, port) }) else {
            return PDLIB_E_ARGUMENT;
        };
        // SAFETY: Valid `PdPipeline` handle.
        let sig = unsafe { &*(handle as *const PdPipeline) }.0.pose_on(&p);
        fill_pose_arrays(
            env,
            &sig.get(),
            sig.age_seconds(),
            sig.sequence(),
            sig.status(),
            out_doubles,
            out_longs,
        )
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
        // SAFETY: Valid JVM string.
        let Some(p) = (unsafe { jstring_to_string(env, port) }) else {
            return std::ptr::null_mut();
        };
        // SAFETY: Valid `PdPipeline` handle.
        let sig = unsafe { &*(handle as *const PdPipeline) }.0.output(&p);
        let val = sig.get();
        let doubles = [sig.age_seconds()];
        let longs = [
            i64::from(value_type_to_c(val.value_type())),
            i64::from(status_to_c(sig.status())),
            sig.timestamp_ns() as i64,
            sig.sequence() as i64,
        ];
        // SAFETY: Valid JVM arrays.
        let _ = unsafe { write_jdouble_array(env, out_doubles, &doubles) };
        let _ = unsafe { write_jlong_array(env, out_longs, &longs) };
        let json = val.as_json().to_string();
        // SAFETY: Valid JNIEnv.
        unsafe { string_to_jstring(env, &json) }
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
        let Ok(parsed) = serde_json::from_str::<serde_json::Value>(&vj) else {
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
        let sig = unsafe { &*(handle as *const PdImu) }.0.sample();
        let s = sig.get();
        let doubles = [
            s.orientation.w,
            s.orientation.x,
            s.orientation.y,
            s.orientation.z,
            s.roll_rad,
            s.pitch_rad,
            s.yaw_rad,
            s.accel_mps2.x,
            s.accel_mps2.y,
            s.accel_mps2.z,
            s.gyro_radps.x,
            s.gyro_radps.y,
            s.gyro_radps.z,
            s.mag_ut.x,
            s.mag_ut.y,
            s.mag_ut.z,
            s.temperature_c,
            s.rate_hz,
            sig.age_seconds(),
        ];
        let longs = [
            sig.timestamp_ns() as i64,
            i64::from(status_to_c(sig.status())),
            sig.sequence() as i64,
        ];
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
        // SAFETY: Valid JVM string.
        let Some(f) = (unsafe { jstring_to_string(env, field) }) else {
            return PDLIB_E_ARGUMENT;
        };
        // SAFETY: Valid `PdSensor` handle.
        let sig = unsafe { &*(handle as *const PdSensor) }.0.scalar(&f);
        let vals = [sig.get(), sig.age_seconds()];
        let longs = [
            sig.timestamp_ns() as i64,
            i64::from(status_to_c(sig.status())),
            sig.sequence() as i64,
        ];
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
        let Ok(parsed) = serde_json::from_str::<serde_json::Value>(&vj) else {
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
