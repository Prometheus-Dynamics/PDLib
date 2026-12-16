//! Versioned flat `#[repr(C)]` C ABI for PDLib (`libpdlib.so` / `libpdlib.a`).
//!
//! Every exported function checks pointers, catches Rust panics with `catch_unwind`
//! so a panic never crosses into C, and stores failure text in thread-local
//! `pdlib_last_error()`.

#[cfg(feature = "jni")]
pub mod jni;
#[cfg(all(test, feature = "bench-alloc"))]
mod perf_bench;
pub mod types;

pub use types::*;

use pdlib::{
    Config, Error, Imu, ImuSample, LedRing, ManagedSimCamera, Pipeline, PoseEstimate, Raze,
    Refreshable, Sample, Sensor, SignalStatus, SimBundle, SimCamera, SimLaunchOptions,
    SimSensorConfig, TagDetection, Value,
};
use std::cell::RefCell;
use std::ffi::{CStr, c_char};
use std::fmt::NumBuffer;
use std::io::Write;
use std::panic::{AssertUnwindSafe, catch_unwind};
use std::path::PathBuf;
use std::time::Duration;

thread_local! {
    static LAST_ERROR: RefCell<Vec<u8>> = RefCell::new(vec![0]);
    static SCRATCH_JSON: RefCell<Vec<u8>> = RefCell::new(Vec::with_capacity(256));
}

#[cold]
#[inline(never)]
fn remember(msg: &str) {
    LAST_ERROR.with(|slot| {
        let mut buf = slot.borrow_mut();
        buf.clear();
        buf.reserve(msg.len() + 1);
        for &b in msg.as_bytes() {
            buf.push(if b == 0 { b' ' } else { b });
        }
        buf.push(0);
    });
}

struct Failed(i32, String);

impl From<Error> for Failed {
    #[cold]
    #[inline(never)]
    fn from(err: Error) -> Self {
        let code = match err {
            Error::InvalidArgument(_) => PDLIB_E_ARGUMENT,
            Error::Disconnected(_) => PDLIB_E_DISCONNECTED,
            Error::Orion(_) => PDLIB_E_ORION,
            Error::Timeout(_) => PDLIB_E_TIMEOUT,
            Error::NotFound(_) => PDLIB_E_NOT_FOUND,
            Error::Decode(_) | Error::Internal(_) => PDLIB_E_INTERNAL,
        };
        Self(code, err.to_string())
    }
}

#[cold]
#[inline(never)]
fn arg_err(msg: &str) -> Failed {
    Failed(PDLIB_E_ARGUMENT, msg.to_owned())
}

#[cold]
#[inline(never)]
fn record_failed(Failed(code, msg): Failed) -> i32 {
    remember(&msg);
    code
}

#[cold]
#[inline(never)]
fn record_panic() -> i32 {
    remember("pdlib panicked across FFI boundary");
    PDLIB_E_INTERNAL
}

#[inline]
fn guarded(body: impl FnOnce() -> Result<i32, Failed>) -> i32 {
    match catch_unwind(AssertUnwindSafe(body)) {
        Ok(Ok(code)) => code,
        Ok(Err(f)) => record_failed(f),
        Err(_) => record_panic(),
    }
}

/// Fixed-capacity stack `io::Write` buffer for zero-alloc float/scalar JSON formatting.
struct StackBuf<const N: usize> {
    buf: [u8; N],
    len: usize,
}

impl<const N: usize> StackBuf<N> {
    #[inline]
    fn new() -> Self {
        Self {
            buf: [0; N],
            len: 0,
        }
    }

    #[inline]
    fn as_bytes(&self) -> &[u8] {
        &self.buf[..self.len]
    }
}

impl<const N: usize> Write for StackBuf<N> {
    #[inline]
    fn write(&mut self, data: &[u8]) -> std::io::Result<usize> {
        let avail = N - self.len;
        if data.len() > avail {
            return Err(std::io::Error::new(
                std::io::ErrorKind::WriteZero,
                "stack buffer overflow",
            ));
        }
        self.buf[self.len..self.len + data.len()].copy_from_slice(data);
        self.len += data.len();
        Ok(data.len())
    }

    #[inline]
    fn flush(&mut self) -> std::io::Result<()> {
        Ok(())
    }
}

/// # Safety
/// If `buf` is non-null, it must be writable for `cap` bytes. If `out_len` is non-null, it must be writable.
#[inline]
unsafe fn write_bytes_nul(
    bytes: &[u8],
    buf: *mut c_char,
    cap: usize,
    out_len: *mut usize,
) -> Result<i32, Failed> {
    if !out_len.is_null() {
        // SAFETY: Caller guarantees `out_len` is writable.
        unsafe { *out_len = bytes.len() };
    }
    if buf.is_null() || cap == 0 {
        return Ok(PDLIB_OK);
    }
    if cap <= bytes.len() {
        return Err(Failed(
            PDLIB_E_BUFFER,
            format!(
                "buffer capacity {cap} too small for {} bytes + NUL",
                bytes.len()
            ),
        ));
    }
    // SAFETY: Caller guarantees `buf` is writable for `cap > bytes.len()` bytes.
    unsafe {
        std::ptr::copy_nonoverlapping(bytes.as_ptr(), buf.cast::<u8>(), bytes.len());
        *buf.add(bytes.len()) = 0;
    }
    Ok(PDLIB_OK)
}

/// # Safety
/// Output buffer contract identical to [`write_bytes_nul`].
unsafe fn write_value_json_buf(
    val: &Value,
    buf: *mut c_char,
    cap: usize,
    out_len: *mut usize,
) -> Result<i32, Failed> {
    match val {
        Value::Null => {
            // SAFETY: Forwarding caller output buffer contract.
            unsafe { write_bytes_nul(b"null", buf, cap, out_len) }
        }
        Value::Bool(b) => {
            let s: &[u8] = if *b { b"true" } else { b"false" };
            // SAFETY: Forwarding caller output buffer contract.
            unsafe { write_bytes_nul(s, buf, cap, out_len) }
        }
        Value::Int(i) => {
            let mut nb = NumBuffer::new();
            let s = i.format_into(&mut nb);
            // SAFETY: Forwarding caller output buffer contract.
            unsafe { write_bytes_nul(s.as_bytes(), buf, cap, out_len) }
        }
        Value::Float(f) => {
            if !f.is_finite() {
                // SAFETY: Forwarding caller output buffer contract.
                return unsafe { write_bytes_nul(b"null", buf, cap, out_len) };
            }
            let mut sb = StackBuf::<64>::new();
            if serde_json::to_writer(&mut sb, f).is_ok() {
                // SAFETY: Forwarding caller output buffer contract.
                return unsafe { write_bytes_nul(sb.as_bytes(), buf, cap, out_len) };
            }
            // SAFETY: Forwarding caller output buffer contract.
            unsafe { write_bytes_nul(b"null", buf, cap, out_len) }
        }
        Value::String(s) => SCRATCH_JSON.with(|cell| {
            let mut tmp = cell.borrow_mut();
            tmp.clear();
            let _ = serde_json::to_writer(&mut *tmp, s);
            // SAFETY: Forwarding caller output buffer contract.
            unsafe { write_bytes_nul(&tmp, buf, cap, out_len) }
        }),
        Value::FloatArray(arr) => SCRATCH_JSON.with(|cell| {
            let mut tmp = cell.borrow_mut();
            tmp.clear();
            let _ = serde_json::to_writer(&mut *tmp, arr);
            // SAFETY: Forwarding caller output buffer contract.
            unsafe { write_bytes_nul(&tmp, buf, cap, out_len) }
        }),
        Value::Bytes(bytes) => SCRATCH_JSON.with(|cell| {
            let mut tmp = cell.borrow_mut();
            tmp.clear();
            let _ = serde_json::to_writer(&mut *tmp, bytes);
            // SAFETY: Forwarding caller output buffer contract.
            unsafe { write_bytes_nul(&tmp, buf, cap, out_len) }
        }),
        Value::Json(j) => SCRATCH_JSON.with(|cell| {
            let mut tmp = cell.borrow_mut();
            tmp.clear();
            let _ = serde_json::to_writer(&mut *tmp, j);
            // SAFETY: Forwarding caller output buffer contract.
            unsafe { write_bytes_nul(&tmp, buf, cap, out_len) }
        }),
    }
}

#[inline]
fn pose_from_snapshot(
    sample: Option<&Sample<PoseEstimate>>,
    age_s: f64,
    status: SignalStatus,
) -> PdPoseEstimate {
    if let Some(s) = sample {
        PdPoseEstimate::from_core(&s.value, age_s, s.generation, status)
    } else {
        PdPoseEstimate {
            pose: PdPose3d {
                translation: PdVec3::default(),
                rotation: PdQuaternion::default(),
            },
            age_s,
            status: status_to_c(status),
            ..PdPoseEstimate::default()
        }
    }
}

#[inline]
fn imu_from_snapshot(
    sample: Option<&Sample<ImuSample>>,
    age_s: f64,
    status: SignalStatus,
) -> PdImuSample {
    if let Some(s) = sample {
        PdImuSample::from_core(&s.value, s.timestamp_ns, age_s, s.generation, status)
    } else {
        PdImuSample {
            orientation: PdQuaternion::default(),
            age_s,
            status: status_to_c(status),
            ..PdImuSample::default()
        }
    }
}

#[inline]
fn meta_from_snapshot(
    sample: Option<&Sample<Value>>,
    age_s: f64,
    status: SignalStatus,
) -> PdPortMeta {
    if let Some(s) = sample {
        let val = &s.value;
        PdPortMeta {
            value_type: value_type_to_c(val.value_type()),
            status: status_to_c(status),
            timestamp_ns: s.timestamp_ns,
            age_s,
            sequence: s.generation,
            int_val: val.as_i64().unwrap_or(0),
            float_val: val.as_f64().unwrap_or(0.0),
            bool_val: u8::from(val.as_bool().unwrap_or(false)),
            reserved: [0; 7],
        }
    } else {
        PdPortMeta {
            value_type: PDLIB_VAL_NULL,
            status: status_to_c(status),
            timestamp_ns: 0,
            age_s,
            sequence: 0,
            int_val: 0,
            float_val: 0.0,
            bool_val: 0,
            reserved: [0; 7],
        }
    }
}

#[cold]
#[inline(never)]
fn null_arg_err(what: &str) -> Failed {
    Failed(PDLIB_E_ARGUMENT, format!("{what} is null"))
}

#[cold]
#[inline(never)]
fn utf8_arg_err(what: &str) -> Failed {
    Failed(PDLIB_E_ARGUMENT, format!("{what} is not valid UTF-8"))
}

/// # Safety
/// `ptr` must be null or a valid NUL-terminated UTF-8 string outliving `'a`.
unsafe fn read_cstr<'a>(ptr: *const c_char, what: &str) -> Result<&'a str, Failed> {
    if ptr.is_null() {
        return Err(null_arg_err(what));
    }
    // SAFETY: Caller guarantees non-null valid NUL-terminated string.
    unsafe { CStr::from_ptr(ptr) }
        .to_str()
        .map_err(|_| utf8_arg_err(what))
}

/// # Safety
/// `ptr` must be null or a valid NUL-terminated UTF-8 string outliving `'a`.
unsafe fn read_opt_cstr<'a>(ptr: *const c_char, what: &str) -> Result<Option<&'a str>, Failed> {
    if ptr.is_null() {
        return Ok(None);
    }
    // SAFETY: Caller guarantees valid NUL-terminated string when non-null.
    let s = unsafe { read_cstr(ptr, what)? };
    if s.is_empty() { Ok(None) } else { Ok(Some(s)) }
}

/// # Safety
/// If `buf` is non-null, it must be writable for `cap` bytes. If `out_len` is non-null, it must be writable.
unsafe fn write_utf8_buf(
    text: &str,
    buf: *mut c_char,
    cap: usize,
    out_len: *mut usize,
) -> Result<i32, Failed> {
    let bytes = text.as_bytes();
    if !out_len.is_null() {
        // SAFETY: Caller guarantees `out_len` is writable.
        unsafe { *out_len = bytes.len() };
    }
    if buf.is_null() || cap == 0 {
        return Ok(PDLIB_OK);
    }
    if cap <= bytes.len() {
        return Err(Failed(
            PDLIB_E_BUFFER,
            format!(
                "buffer capacity {cap} too small for {} bytes + NUL",
                bytes.len()
            ),
        ));
    }
    // SAFETY: Caller guarantees `buf` is writable for `cap > bytes.len()` bytes.
    unsafe {
        std::ptr::copy_nonoverlapping(bytes.as_ptr(), buf.cast::<u8>(), bytes.len());
        *buf.add(bytes.len()) = 0;
    }
    Ok(PDLIB_OK)
}

/// Opaque handle wrapping [`pdlib::Raze`].
pub struct PdRaze(Raze);

/// Opaque handle wrapping [`pdlib::Pipeline`].
pub struct PdPipeline(Pipeline);

/// Opaque handle wrapping [`pdlib::Imu`].
pub struct PdImu(Imu);

/// Opaque handle wrapping [`pdlib::LedRing`].
pub struct PdLedRing(LedRing);

/// Opaque handle wrapping [`pdlib::Sensor`].
pub struct PdSensor(Sensor);

/// Opaque handle wrapping [`pdlib::SimCamera`] (live `helios-sim` Orion simulation bridge).
pub struct PdSimCamera(SimCamera);

/// Opaque handle wrapping [`pdlib::ManagedSimCamera`] (managed local `helios-sim` process).
pub struct PdManagedSimCamera(ManagedSimCamera);

/// Opaque type-erased refreshable signal handle for [`pdlib_refresh_all`].
pub struct PdSignal(Box<dyn Refreshable + Send + Sync>);

/// Query compiled ABI version.
///
/// # Safety
/// `major_out` and `minor_out` may be null or point to writable `u32`s.
#[unsafe(no_mangle)]
pub unsafe extern "C" fn pdlib_abi_version(major_out: *mut u32, minor_out: *mut u32) {
    if !major_out.is_null() {
        // SAFETY: Non-null pointer guaranteed writable by caller.
        unsafe { *major_out = PDLIB_ABI_MAJOR };
    }
    if !minor_out.is_null() {
        // SAFETY: Non-null pointer guaranteed writable by caller.
        unsafe { *minor_out = PDLIB_ABI_MINOR };
    }
}

/// Verify caller ABI compatibility against this library build.
#[unsafe(no_mangle)]
pub extern "C" fn pdlib_check_version(major: u32, minor: u32) -> i32 {
    guarded(|| {
        #[allow(clippy::absurd_extreme_comparisons)]
        let ok = major == PDLIB_ABI_MAJOR && minor <= PDLIB_ABI_MINOR;
        if ok {
            Ok(PDLIB_OK)
        } else {
            Err(Failed(
                PDLIB_E_VERSION,
                format!(
                    "caller ABI {major}.{minor} incompatible with library {PDLIB_ABI_MAJOR}.{PDLIB_ABI_MINOR}"
                ),
            ))
        }
    })
}

/// Thread-local last error string (NUL-terminated UTF-8; empty string when no error).
#[unsafe(no_mangle)]
pub extern "C" fn pdlib_last_error() -> *const c_char {
    LAST_ERROR.with(|slot| slot.borrow().as_ptr().cast::<c_char>())
}

/// Optional runtime configuration helper.
///
/// # Safety
/// `default_address` and `operator_key_path` may be null or NUL-terminated UTF-8 strings.
#[unsafe(no_mangle)]
pub unsafe extern "C" fn pdlib_configure(
    default_address: *const c_char,
    operator_key_path: *const c_char,
    stale_timeout_ms: u32,
) -> i32 {
    guarded(|| {
        // SAFETY: Caller guarantees valid NUL-terminated strings when non-null.
        let addr = unsafe { read_opt_cstr(default_address, "default_address")? }.map(str::to_owned);
        // SAFETY: Caller guarantees valid NUL-terminated strings when non-null.
        let key =
            unsafe { read_opt_cstr(operator_key_path, "operator_key_path")? }.map(PathBuf::from);
        let cfg = Config {
            default_address: addr,
            operator_key_path: key,
            stale_timeout: if stale_timeout_ms > 0 {
                Duration::from_millis(u64::from(stale_timeout_ms))
            } else {
                Config::default().stale_timeout
            },
            ..Config::default()
        };
        pdlib::configure(cfg);
        Ok(PDLIB_OK)
    })
}

/// Switch the lazy global runtime into deterministic offline simulation mode (for tests/sim).
#[unsafe(no_mangle)]
pub extern "C" fn pdlib_use_simulated() -> i32 {
    guarded(|| {
        let _ = pdlib::use_simulated();
        Ok(PDLIB_OK)
    })
}

/// Switch the lazy global runtime back to live Orion mode.
#[unsafe(no_mangle)]
pub extern "C" fn pdlib_use_live() -> i32 {
    guarded(|| {
        pdlib::use_live();
        Ok(PDLIB_OK)
    })
}

/// Write discovered Orion devices as a JSON array into `buf`.
///
/// # Safety
/// `buf` must be null or writable for `cap` bytes; `out_len` null or writable.
#[unsafe(no_mangle)]
pub unsafe extern "C" fn pdlib_devices_json(
    buf: *mut c_char,
    cap: usize,
    out_len: *mut usize,
) -> i32 {
    guarded(|| {
        let list = pdlib::devices();
        let json =
            serde_json::to_string(&list).map_err(|e| Failed(PDLIB_E_INTERNAL, e.to_string()))?;
        // SAFETY: Caller guarantees output buffer contract.
        unsafe { write_utf8_buf(&json, buf, cap, out_len) }
    })
}

// ============================================================================
// Raze / VisionCamera
// ============================================================================

/// Construct a [`PdRaze`] bound to any IP, hostname, board ID, or friendly name.
///
/// # Safety
/// `target` must be a valid NUL-terminated UTF-8 string.
#[unsafe(no_mangle)]
pub unsafe extern "C" fn pdlib_raze_new(target: *const c_char) -> *mut PdRaze {
    match catch_unwind(AssertUnwindSafe(|| {
        // SAFETY: Caller guarantees valid string.
        let t = unsafe { read_cstr(target, "target")? };
        Ok::<*mut PdRaze, Failed>(Box::into_raw(Box::new(PdRaze(Raze::new(t)))))
    })) {
        Ok(Ok(ptr)) => ptr,
        Ok(Err(Failed(_, msg))) => {
            remember(&msg);
            std::ptr::null_mut()
        }
        Err(_) => {
            remember("pdlib_raze_new panicked");
            std::ptr::null_mut()
        }
    }
}

/// Free a [`PdRaze`] handle.
///
/// # Safety
/// `raze` must be null or a pointer returned by `pdlib_raze_new` not yet freed.
#[unsafe(no_mangle)]
pub unsafe extern "C" fn pdlib_raze_free(raze: *mut PdRaze) {
    if !raze.is_null() {
        // SAFETY: Pointer came from `Box::into_raw` in `pdlib_raze_new`.
        let _ = catch_unwind(AssertUnwindSafe(|| unsafe { drop(Box::from_raw(raze)) }));
    }
}

/// Bind an explicit named [`PdPipeline`] on `raze`.
///
/// # Safety
/// `raze` must be valid; `name` must be a valid NUL-terminated UTF-8 string.
#[unsafe(no_mangle)]
pub unsafe extern "C" fn pdlib_raze_pipeline(
    raze: *const PdRaze,
    name: *const c_char,
) -> *mut PdPipeline {
    match catch_unwind(AssertUnwindSafe(|| {
        if raze.is_null() {
            return Err(arg_err("raze is null"));
        }
        // SAFETY: Validated non-null handle and string.
        let pipe_name = unsafe { read_cstr(name, "name")? };
        // SAFETY: Non-null valid `PdRaze` pointer.
        let r = unsafe { &*raze };
        Ok(Box::into_raw(Box::new(PdPipeline(r.0.pipeline(pipe_name)))))
    })) {
        Ok(Ok(ptr)) => ptr,
        Ok(Err(Failed(_, msg))) => {
            remember(&msg);
            std::ptr::null_mut()
        }
        Err(_) => {
            remember("pdlib_raze_pipeline panicked");
            std::ptr::null_mut()
        }
    }
}

/// Read the latest default robot pose estimate from `raze`.
///
/// # Safety
/// `raze` and `out` must be valid non-null pointers.
#[unsafe(no_mangle)]
pub unsafe extern "C" fn pdlib_raze_pose(raze: *const PdRaze, out: *mut PdPoseEstimate) -> i32 {
    guarded(|| {
        if raze.is_null() || out.is_null() {
            return Err(arg_err("raze or out is null"));
        }
        // SAFETY: Validated non-null pointer.
        let r = unsafe { &*raze };
        let val = r.0.with_pose_latest(pose_from_snapshot);
        // SAFETY: Validated non-null writable pointer.
        unsafe { *out = val };
        Ok(PDLIB_OK)
    })
}

/// Copy latest AprilTag detections from `raze` into `out_buf`.
///
/// # Safety
/// `raze` must be valid; `out_buf` must be writable for `capacity` elements when non-null.
#[unsafe(no_mangle)]
pub unsafe extern "C" fn pdlib_raze_tags(
    raze: *const PdRaze,
    out_buf: *mut PdTagDetection,
    capacity: usize,
    out_len: *mut usize,
    out_timestamp_ns: *mut u64,
    out_status: *mut i32,
) -> i32 {
    guarded(|| {
        if raze.is_null() {
            return Err(arg_err("raze is null"));
        }
        // SAFETY: Validated non-null pointer.
        let r = unsafe { &*raze };
        r.0.with_tags_latest(|sample, _, status| {
            // SAFETY: Forwarding validated output pointers.
            unsafe {
                write_tags_snapshot(
                    sample,
                    status,
                    out_buf,
                    capacity,
                    out_len,
                    out_timestamp_ns,
                    out_status,
                )
            }
        })
    })
}

/// Returns `1` if `raze` currently sees fiducial `tag_id`, `0` otherwise, or negative on error.
///
/// # Safety
/// `raze` must be a valid non-null pointer.
#[unsafe(no_mangle)]
pub unsafe extern "C" fn pdlib_raze_has_tag(raze: *const PdRaze, tag_id: i32) -> i32 {
    guarded(|| {
        if raze.is_null() {
            return Err(arg_err("raze is null"));
        }
        // SAFETY: Validated non-null pointer.
        let r = unsafe { &*raze };
        Ok(i32::from(r.0.has_tag(tag_id)))
    })
}

/// Switch the active pipeline on `raze`.
///
/// # Safety
/// `raze` and `name` must be valid non-null pointers.
#[unsafe(no_mangle)]
pub unsafe extern "C" fn pdlib_raze_switch_pipeline(
    raze: *const PdRaze,
    name: *const c_char,
) -> i32 {
    guarded(|| {
        if raze.is_null() {
            return Err(arg_err("raze is null"));
        }
        // SAFETY: Validated non-null pointers.
        let n = unsafe { read_cstr(name, "name")? };
        // SAFETY: Validated non-null pointer.
        let r = unsafe { &*raze };
        r.0.switch_pipeline(n)?;
        Ok(PDLIB_OK)
    })
}

/// Set the robot-to-camera mount transform on `raze`.
///
/// # Safety
/// `raze` and `mount` must be valid non-null pointers.
#[unsafe(no_mangle)]
pub unsafe extern "C" fn pdlib_raze_set_mount(
    raze: *const PdRaze,
    mount: *const PdTransform3d,
) -> i32 {
    guarded(|| {
        if raze.is_null() || mount.is_null() {
            return Err(arg_err("raze or mount is null"));
        }
        // SAFETY: Validated non-null pointers.
        let r = unsafe { &*raze };
        // SAFETY: Validated non-null pointer.
        let m = unsafe { *mount };
        r.0.set_mount(m.into())?;
        Ok(PDLIB_OK)
    })
}

/// Read the robot-to-camera mount transform on `raze`.
///
/// # Safety
/// `raze` and `out` must be valid non-null pointers.
#[unsafe(no_mangle)]
pub unsafe extern "C" fn pdlib_raze_get_mount(raze: *const PdRaze, out: *mut PdTransform3d) -> i32 {
    guarded(|| {
        if raze.is_null() || out.is_null() {
            return Err(arg_err("raze or out is null"));
        }
        // SAFETY: Validated non-null pointers.
        let r = unsafe { &*raze };
        let m: PdTransform3d = r.0.mount().into();
        // SAFETY: Validated non-null writable pointer.
        unsafe { *out = m };
        Ok(PDLIB_OK)
    })
}

/// Returns `1` if `raze`'s endpoint is connected, `0` otherwise.
///
/// # Safety
/// `raze` must be a valid non-null pointer.
#[unsafe(no_mangle)]
pub unsafe extern "C" fn pdlib_raze_is_connected(raze: *const PdRaze) -> i32 {
    guarded(|| {
        if raze.is_null() {
            return Err(arg_err("raze is null"));
        }
        // SAFETY: Validated non-null pointer.
        Ok(i32::from(unsafe { &*raze }.0.is_connected()))
    })
}

/// Wait up to `timeout_ms` for `raze`'s endpoint to connect. Returns `1` if connected, `0` otherwise.
///
/// # Safety
/// `raze` must be a valid non-null pointer.
#[unsafe(no_mangle)]
pub unsafe extern "C" fn pdlib_raze_wait_connected(raze: *const PdRaze, timeout_ms: u32) -> i32 {
    guarded(|| {
        if raze.is_null() {
            return Err(arg_err("raze is null"));
        }
        // SAFETY: Validated non-null pointer.
        let ok = unsafe { &*raze }
            .0
            .wait_connected(Duration::from_millis(u64::from(timeout_ms)));
        Ok(i32::from(ok))
    })
}

/// List pipeline names on `raze` as a JSON array of strings.
///
/// # Safety
/// `raze` must be valid; `buf` null or writable for `cap` bytes.
#[unsafe(no_mangle)]
pub unsafe extern "C" fn pdlib_raze_pipelines_json(
    raze: *const PdRaze,
    buf: *mut c_char,
    cap: usize,
    out_len: *mut usize,
) -> i32 {
    guarded(|| {
        if raze.is_null() {
            return Err(arg_err("raze is null"));
        }
        // SAFETY: Validated non-null pointer.
        let names = unsafe { &*raze }.0.pipelines();
        let json =
            serde_json::to_string(&names).map_err(|e| Failed(PDLIB_E_INTERNAL, e.to_string()))?;
        // SAFETY: Caller guarantees buffer contract.
        unsafe { write_utf8_buf(&json, buf, cap, out_len) }
    })
}

// ============================================================================
// Pipeline (first-class arbitrary & multiple pipelines)
// ============================================================================

/// Construct a [`PdPipeline`] directly by `(target, pipeline_name)`.
///
/// # Safety
/// `target` and `pipeline_name` must be valid NUL-terminated UTF-8 strings.
#[unsafe(no_mangle)]
pub unsafe extern "C" fn pdlib_pipeline_new(
    target: *const c_char,
    pipeline_name: *const c_char,
) -> *mut PdPipeline {
    match catch_unwind(AssertUnwindSafe(|| {
        // SAFETY: Validated caller contract.
        let t = unsafe { read_cstr(target, "target")? };
        // SAFETY: Validated caller contract.
        let p = unsafe { read_cstr(pipeline_name, "pipeline_name")? };
        Ok::<*mut PdPipeline, Failed>(Box::into_raw(Box::new(PdPipeline(Pipeline::new(t, p)))))
    })) {
        Ok(Ok(ptr)) => ptr,
        Ok(Err(Failed(_, msg))) => {
            remember(&msg);
            std::ptr::null_mut()
        }
        Err(_) => {
            remember("pdlib_pipeline_new panicked");
            std::ptr::null_mut()
        }
    }
}

/// Free a [`PdPipeline`] handle.
///
/// # Safety
/// `pipeline` must be null or returned by `pdlib_pipeline_new` / `pdlib_raze_pipeline`.
#[unsafe(no_mangle)]
pub unsafe extern "C" fn pdlib_pipeline_free(pipeline: *mut PdPipeline) {
    if !pipeline.is_null() {
        // SAFETY: Pointer came from `Box::into_raw`.
        let _ = catch_unwind(AssertUnwindSafe(|| unsafe {
            drop(Box::from_raw(pipeline))
        }));
    }
}

/// Read default pose estimate for this pipeline.
///
/// # Safety
/// `pipeline` and `out` must be valid non-null pointers.
#[unsafe(no_mangle)]
pub unsafe extern "C" fn pdlib_pipeline_pose(
    pipeline: *const PdPipeline,
    out: *mut PdPoseEstimate,
) -> i32 {
    guarded(|| {
        if pipeline.is_null() || out.is_null() {
            return Err(arg_err("pipeline or out is null"));
        }
        // SAFETY: Non-null handle.
        let val = unsafe { &*pipeline }.0.with_pose_latest(pose_from_snapshot);
        // SAFETY: Non-null writable pointer.
        unsafe { *out = val };
        Ok(PDLIB_OK)
    })
}

/// Read typed pose estimate from a custom output port on this pipeline.
///
/// # Safety
/// `pipeline`, `port`, and `out` must be valid non-null pointers.
#[unsafe(no_mangle)]
pub unsafe extern "C" fn pdlib_pipeline_pose_on(
    pipeline: *const PdPipeline,
    port: *const c_char,
    out: *mut PdPoseEstimate,
) -> i32 {
    guarded(|| {
        if pipeline.is_null() || out.is_null() {
            return Err(arg_err("pipeline or out is null"));
        }
        // SAFETY: Valid NUL-terminated port name.
        let p = unsafe { read_cstr(port, "port")? };
        // SAFETY: Non-null handle.
        let val = unsafe { &*pipeline }
            .0
            .with_pose_on_latest(p, pose_from_snapshot);
        // SAFETY: Non-null writable pointer.
        unsafe { *out = val };
        Ok(PDLIB_OK)
    })
}

/// Read AprilTag detections for this pipeline.
///
/// # Safety
/// `pipeline` must be valid; `out_buf` writable for `capacity` items when non-null.
#[unsafe(no_mangle)]
pub unsafe extern "C" fn pdlib_pipeline_tags(
    pipeline: *const PdPipeline,
    out_buf: *mut PdTagDetection,
    capacity: usize,
    out_len: *mut usize,
    out_timestamp_ns: *mut u64,
    out_status: *mut i32,
) -> i32 {
    guarded(|| {
        if pipeline.is_null() {
            return Err(arg_err("pipeline is null"));
        }
        // SAFETY: Validated non-null pointer.
        unsafe { &*pipeline }
            .0
            .with_tags_latest(|sample, _, status| {
                // SAFETY: Forwarding validated pointers.
                unsafe {
                    write_tags_snapshot(
                        sample,
                        status,
                        out_buf,
                        capacity,
                        out_len,
                        out_timestamp_ns,
                        out_status,
                    )
                }
            })
    })
}

/// Read AprilTag detections from a custom output port on this pipeline.
///
/// # Safety
/// `pipeline` and `port` must be valid; `out_buf` writable for `capacity` items when non-null.
#[unsafe(no_mangle)]
pub unsafe extern "C" fn pdlib_pipeline_tags_on(
    pipeline: *const PdPipeline,
    port: *const c_char,
    out_buf: *mut PdTagDetection,
    capacity: usize,
    out_len: *mut usize,
    out_timestamp_ns: *mut u64,
    out_status: *mut i32,
) -> i32 {
    guarded(|| {
        if pipeline.is_null() {
            return Err(arg_err("pipeline is null"));
        }
        // SAFETY: Validated NUL-terminated string.
        let p = unsafe { read_cstr(port, "port")? };
        // SAFETY: Validated non-null pointer.
        unsafe { &*pipeline }
            .0
            .with_tags_on_latest(p, |sample, _, status| {
                // SAFETY: Forwarding validated pointers.
                unsafe {
                    write_tags_snapshot(
                        sample,
                        status,
                        out_buf,
                        capacity,
                        out_len,
                        out_timestamp_ns,
                        out_status,
                    )
                }
            })
    })
}

/// Returns `1` if this pipeline currently sees `tag_id`, `0` otherwise.
///
/// # Safety
/// `pipeline` must be a valid non-null pointer.
#[unsafe(no_mangle)]
pub unsafe extern "C" fn pdlib_pipeline_has_tag(pipeline: *const PdPipeline, tag_id: i32) -> i32 {
    guarded(|| {
        if pipeline.is_null() {
            return Err(arg_err("pipeline is null"));
        }
        // SAFETY: Validated non-null pointer.
        Ok(i32::from(unsafe { &*pipeline }.0.has_tag(tag_id)))
    })
}

/// Read a generic Daedalus output port value: populates `out_meta` (scalar/type/status/ts)
/// and optionally writes its JSON representation into `json_buf`.
///
/// # Safety
/// `pipeline`, `port`, and `out_meta` must be valid; `json_buf` may be null or writable for `json_cap`.
#[unsafe(no_mangle)]
pub unsafe extern "C" fn pdlib_pipeline_output(
    pipeline: *const PdPipeline,
    port: *const c_char,
    out_meta: *mut PdPortMeta,
    json_buf: *mut c_char,
    json_cap: usize,
    out_json_len: *mut usize,
) -> i32 {
    guarded(|| {
        if pipeline.is_null() || out_meta.is_null() {
            return Err(arg_err("pipeline or out_meta is null"));
        }
        // SAFETY: Valid NUL-terminated string.
        let port_name = unsafe { read_cstr(port, "port")? };
        let want_json = !json_buf.is_null() || !out_json_len.is_null();
        // SAFETY: Validated non-null pointer.
        unsafe { &*pipeline }
            .0
            .with_output_latest(port_name, |sample, age_s, status| {
                let meta = meta_from_snapshot(sample, age_s, status);
                // SAFETY: Validated non-null writable pointer.
                unsafe { *out_meta = meta };
                if want_json {
                    let val_ref = sample.map_or(&Value::Null, |s| &s.value);
                    // SAFETY: Caller guarantees buffer contract.
                    unsafe { write_value_json_buf(val_ref, json_buf, json_cap, out_json_len)? };
                }
                Ok(PDLIB_OK)
            })
    })
}

/// Read a numeric float array port directly into `out_buf`.
///
/// # Safety
/// `pipeline` and `port` must be valid; `out_buf` writable for `capacity` `f64`s when non-null.
#[unsafe(no_mangle)]
pub unsafe extern "C" fn pdlib_pipeline_output_f64_vec(
    pipeline: *const PdPipeline,
    port: *const c_char,
    out_buf: *mut f64,
    capacity: usize,
    out_len: *mut usize,
    out_status: *mut i32,
) -> i32 {
    guarded(|| {
        if pipeline.is_null() {
            return Err(arg_err("pipeline is null"));
        }
        // SAFETY: Valid NUL-terminated string.
        let port_name = unsafe { read_cstr(port, "port")? };
        // SAFETY: Validated non-null pointer.
        unsafe { &*pipeline }
            .0
            .with_output_latest(port_name, |sample, _, status| {
                if !out_status.is_null() {
                    // SAFETY: Non-null writable pointer.
                    unsafe { *out_status = status_to_c(status) };
                }
                match sample.map(|s| &s.value) {
                    Some(Value::FloatArray(slice)) => {
                        if !out_len.is_null() {
                            // SAFETY: Non-null writable pointer.
                            unsafe { *out_len = slice.len() };
                        }
                        if !out_buf.is_null() && capacity > 0 {
                            let n = slice.len().min(capacity);
                            // SAFETY: Caller guarantees `out_buf` writable for `capacity` elements.
                            unsafe { std::ptr::copy_nonoverlapping(slice.as_ptr(), out_buf, n) };
                        }
                    }
                    Some(val) => {
                        let vec = val.as_f64_vec().unwrap_or_default();
                        if !out_len.is_null() {
                            // SAFETY: Non-null writable pointer.
                            unsafe { *out_len = vec.len() };
                        }
                        if !out_buf.is_null() && capacity > 0 {
                            let n = vec.len().min(capacity);
                            // SAFETY: Caller guarantees `out_buf` writable for `capacity` elements.
                            unsafe { std::ptr::copy_nonoverlapping(vec.as_ptr(), out_buf, n) };
                        }
                    }
                    None => {
                        if !out_len.is_null() {
                            // SAFETY: Non-null writable pointer.
                            unsafe { *out_len = 0 };
                        }
                    }
                }
                Ok(PDLIB_OK)
            })
    })
}

/// Introspect discovered output ports on this pipeline as JSON `[{"name":"...","value_type":"..."}]`.
///
/// # Safety
/// `pipeline` must be valid; `buf` null or writable for `cap` bytes.
#[unsafe(no_mangle)]
pub unsafe extern "C" fn pdlib_pipeline_ports_json(
    pipeline: *const PdPipeline,
    buf: *mut c_char,
    cap: usize,
    out_len: *mut usize,
) -> i32 {
    guarded(|| {
        if pipeline.is_null() {
            return Err(arg_err("pipeline is null"));
        }
        // SAFETY: Non-null handle.
        let ports = unsafe { &*pipeline }.0.ports();
        let json =
            serde_json::to_string(&ports).map_err(|e| Failed(PDLIB_E_INTERNAL, e.to_string()))?;
        // SAFETY: Caller guarantees buffer contract.
        unsafe { write_utf8_buf(&json, buf, cap, out_len) }
    })
}

/// Set a parameter on this pipeline using a JSON-encoded value string.
///
/// # Safety
/// `pipeline`, `key`, and `value_json` must be valid non-null pointers.
#[unsafe(no_mangle)]
pub unsafe extern "C" fn pdlib_pipeline_set_param_json(
    pipeline: *const PdPipeline,
    key: *const c_char,
    value_json: *const c_char,
) -> i32 {
    guarded(|| {
        if pipeline.is_null() {
            return Err(arg_err("pipeline is null"));
        }
        // SAFETY: Validated non-null strings.
        let k = unsafe { read_cstr(key, "key")? };
        // SAFETY: Validated non-null string.
        let vj = unsafe { read_cstr(value_json, "value_json")? };
        let parsed: serde_json::Value = serde_json::from_slice(vj.as_bytes())
            .map_err(|e| arg_err(&format!("invalid value_json: {e}")))?;
        // SAFETY: Non-null handle.
        unsafe { &*pipeline }
            .0
            .set_param(k, Value::from_json(parsed))?;
        Ok(PDLIB_OK)
    })
}

/// Activate this pipeline on its board.
///
/// # Safety
/// `pipeline` must be a valid non-null pointer.
#[unsafe(no_mangle)]
pub unsafe extern "C" fn pdlib_pipeline_activate(pipeline: *const PdPipeline) -> i32 {
    guarded(|| {
        if pipeline.is_null() {
            return Err(arg_err("pipeline is null"));
        }
        // SAFETY: Non-null handle.
        unsafe { &*pipeline }.0.activate()?;
        Ok(PDLIB_OK)
    })
}

/// Fire a trigger topic/value onto the board's Orion/Daedalus graph bus (`board.pipeline.trigger`).
///
/// # Safety
/// `pipeline` and `topic` must be valid non-null pointers; `value_json` may be null (defaults to `true`).
#[unsafe(no_mangle)]
pub unsafe extern "C" fn pdlib_pipeline_trigger_json(
    pipeline: *const PdPipeline,
    topic: *const c_char,
    value_json: *const c_char,
) -> i32 {
    guarded(|| {
        if pipeline.is_null() {
            return Err(arg_err("pipeline is null"));
        }
        // SAFETY: Validated non-null string.
        let t = unsafe { read_cstr(topic, "topic")? };
        // SAFETY: Caller guarantees null or valid NUL-terminated string.
        let val = match unsafe { read_opt_cstr(value_json, "value_json")? } {
            Some(vj) => {
                let parsed: serde_json::Value = serde_json::from_slice(vj.as_bytes())
                    .map_err(|e| arg_err(&format!("invalid value_json: {e}")))?;
                Value::from_json(parsed)
            }
            None => Value::Bool(true),
        };
        // SAFETY: Non-null handle.
        unsafe { &*pipeline }.0.trigger(t, val)?;
        Ok(PDLIB_OK)
    })
}

/// Returns `1` if `pipeline`'s target is connected, `0` otherwise.
///
/// # Safety
/// `pipeline` must be a valid non-null pointer.
#[unsafe(no_mangle)]
pub unsafe extern "C" fn pdlib_pipeline_is_connected(pipeline: *const PdPipeline) -> i32 {
    guarded(|| {
        if pipeline.is_null() {
            return Err(arg_err("pipeline is null"));
        }
        // SAFETY: Non-null handle.
        Ok(i32::from(unsafe { &*pipeline }.0.is_connected()))
    })
}

// ============================================================================
// IMU
// ============================================================================

/// Construct a [`PdImu`] bound to `target`.
///
/// # Safety
/// `target` must be a valid NUL-terminated UTF-8 string.
#[unsafe(no_mangle)]
pub unsafe extern "C" fn pdlib_imu_new(target: *const c_char) -> *mut PdImu {
    match catch_unwind(AssertUnwindSafe(|| {
        // SAFETY: Caller guarantees valid string.
        let t = unsafe { read_cstr(target, "target")? };
        Ok::<*mut PdImu, Failed>(Box::into_raw(Box::new(PdImu(Imu::new(t)))))
    })) {
        Ok(Ok(ptr)) => ptr,
        Ok(Err(Failed(_, msg))) => {
            remember(&msg);
            std::ptr::null_mut()
        }
        Err(_) => {
            remember("pdlib_imu_new panicked");
            std::ptr::null_mut()
        }
    }
}

/// Free a [`PdImu`] handle.
///
/// # Safety
/// `imu` must be null or returned by `pdlib_imu_new`.
#[unsafe(no_mangle)]
pub unsafe extern "C" fn pdlib_imu_free(imu: *mut PdImu) {
    if !imu.is_null() {
        // SAFETY: Pointer came from `Box::into_raw`.
        let _ = catch_unwind(AssertUnwindSafe(|| unsafe { drop(Box::from_raw(imu)) }));
    }
}

/// Read the latest IMU sample.
///
/// # Safety
/// `imu` and `out` must be valid non-null pointers.
#[unsafe(no_mangle)]
pub unsafe extern "C" fn pdlib_imu_sample(imu: *const PdImu, out: *mut PdImuSample) -> i32 {
    guarded(|| {
        if imu.is_null() || out.is_null() {
            return Err(arg_err("imu or out is null"));
        }
        // SAFETY: Validated non-null handle.
        let cval = unsafe { &*imu }.0.with_sample_latest(imu_from_snapshot);
        // SAFETY: Validated non-null writable pointer.
        unsafe { *out = cval };
        Ok(PDLIB_OK)
    })
}

/// Zero the yaw reference on `imu`.
///
/// # Safety
/// `imu` must be a valid non-null pointer.
#[unsafe(no_mangle)]
pub unsafe extern "C" fn pdlib_imu_zero_yaw(imu: *const PdImu) -> i32 {
    guarded(|| {
        if imu.is_null() {
            return Err(arg_err("imu is null"));
        }
        // SAFETY: Non-null handle.
        unsafe { &*imu }.0.zero_yaw()?;
        Ok(PDLIB_OK)
    })
}

/// Returns `1` if `imu` is connected, `0` otherwise.
///
/// # Safety
/// `imu` must be a valid non-null pointer.
#[unsafe(no_mangle)]
pub unsafe extern "C" fn pdlib_imu_is_connected(imu: *const PdImu) -> i32 {
    guarded(|| {
        if imu.is_null() {
            return Err(arg_err("imu is null"));
        }
        // SAFETY: Non-null handle.
        Ok(i32::from(unsafe { &*imu }.0.is_connected()))
    })
}

// ============================================================================
// LED Ring
// ============================================================================

/// Construct a [`PdLedRing`] bound to `target`.
///
/// # Safety
/// `target` must be a valid NUL-terminated UTF-8 string.
#[unsafe(no_mangle)]
pub unsafe extern "C" fn pdlib_led_new(target: *const c_char) -> *mut PdLedRing {
    match catch_unwind(AssertUnwindSafe(|| {
        // SAFETY: Caller guarantees valid string.
        let t = unsafe { read_cstr(target, "target")? };
        Ok::<*mut PdLedRing, Failed>(Box::into_raw(Box::new(PdLedRing(LedRing::new(t)))))
    })) {
        Ok(Ok(ptr)) => ptr,
        Ok(Err(Failed(_, msg))) => {
            remember(&msg);
            std::ptr::null_mut()
        }
        Err(_) => {
            remember("pdlib_led_new panicked");
            std::ptr::null_mut()
        }
    }
}

/// Free a [`PdLedRing`] handle.
///
/// # Safety
/// `led` must be null or returned by `pdlib_led_new`.
#[unsafe(no_mangle)]
pub unsafe extern "C" fn pdlib_led_free(led: *mut PdLedRing) {
    if !led.is_null() {
        // SAFETY: Pointer came from `Box::into_raw`.
        let _ = catch_unwind(AssertUnwindSafe(|| unsafe { drop(Box::from_raw(led)) }));
    }
}

/// Set LED ring pattern.
///
/// # Safety
/// `led` and `pattern` must be valid non-null pointers.
#[unsafe(no_mangle)]
pub unsafe extern "C" fn pdlib_led_set(led: *const PdLedRing, pattern: *const PdLedPattern) -> i32 {
    guarded(|| {
        if led.is_null() || pattern.is_null() {
            return Err(arg_err("led or pattern is null"));
        }
        // SAFETY: Validated non-null pointers.
        let pat = unsafe { *pattern }.to_core();
        // SAFETY: Validated non-null handle.
        unsafe { &*led }.0.set(pat)?;
        Ok(PDLIB_OK)
    })
}

/// Turn LED ring off.
///
/// # Safety
/// `led` must be a valid non-null pointer.
#[unsafe(no_mangle)]
pub unsafe extern "C" fn pdlib_led_off(led: *const PdLedRing) -> i32 {
    guarded(|| {
        if led.is_null() {
            return Err(arg_err("led is null"));
        }
        // SAFETY: Validated non-null handle.
        unsafe { &*led }.0.off()?;
        Ok(PDLIB_OK)
    })
}

/// Set LED brightness (`0.0..=1.0`).
///
/// # Safety
/// `led` must be a valid non-null pointer.
#[unsafe(no_mangle)]
pub unsafe extern "C" fn pdlib_led_set_brightness(led: *const PdLedRing, brightness: f64) -> i32 {
    guarded(|| {
        if led.is_null() {
            return Err(arg_err("led is null"));
        }
        // SAFETY: Validated non-null handle.
        unsafe { &*led }.0.set_brightness(brightness)?;
        Ok(PDLIB_OK)
    })
}

/// Read current LED brightness (`0.0..=1.0`, or `-1.0` on null handle).
///
/// # Safety
/// `led` must be a valid non-null pointer.
#[unsafe(no_mangle)]
pub unsafe extern "C" fn pdlib_led_brightness(led: *const PdLedRing) -> f64 {
    if led.is_null() {
        return -1.0;
    }
    // SAFETY: Non-null handle.
    catch_unwind(AssertUnwindSafe(|| unsafe { &*led }.0.brightness())).unwrap_or(-1.0)
}

/// Play, queue, interrupt, or clear a named on-device LED animation (`led.queue`).
///
/// # Safety
/// `led` must be valid; `animation` and `mode` may be null or valid NUL-terminated strings.
#[unsafe(no_mangle)]
pub unsafe extern "C" fn pdlib_led_play_animation(
    led: *const PdLedRing,
    animation: *const c_char,
    mode: *const c_char,
    priority: u8,
    duration_ms: u32,
) -> i32 {
    guarded(|| {
        if led.is_null() {
            return Err(arg_err("led is null"));
        }
        // SAFETY: Caller guarantees null or valid NUL-terminated strings.
        let anim = unsafe { read_opt_cstr(animation, "animation")? }.unwrap_or("");
        // SAFETY: Caller guarantees null or valid NUL-terminated strings.
        let m = unsafe { read_opt_cstr(mode, "mode")? }.unwrap_or("queue");
        // SAFETY: Validated non-null handle.
        unsafe { &*led }
            .0
            .play_animation(anim, m, priority, duration_ms)?;
        Ok(PDLIB_OK)
    })
}

/// Release PDLib's LED override back to board/graph animations (`led.release`).
///
/// # Safety
/// `led` must be a valid non-null pointer.
#[unsafe(no_mangle)]
pub unsafe extern "C" fn pdlib_led_release(led: *const PdLedRing) -> i32 {
    guarded(|| {
        if led.is_null() {
            return Err(arg_err("led is null"));
        }
        // SAFETY: Validated non-null handle.
        unsafe { &*led }.0.release()?;
        Ok(PDLIB_OK)
    })
}

/// Write available named LED animations as a JSON string array into `buf` (`led.animations`).
///
/// # Safety
/// `led` must be valid; `buf` null or writable for `cap` bytes; `out_len` null or writable.
#[unsafe(no_mangle)]
pub unsafe extern "C" fn pdlib_led_animations_json(
    led: *const PdLedRing,
    buf: *mut c_char,
    cap: usize,
    out_len: *mut usize,
) -> i32 {
    guarded(|| {
        if led.is_null() {
            return Err(arg_err("led is null"));
        }
        // SAFETY: Validated non-null handle.
        let names = unsafe { &*led }.0.animations()?;
        let json =
            serde_json::to_string(&names).map_err(|e| Failed(PDLIB_E_INTERNAL, e.to_string()))?;
        // SAFETY: Caller guarantees buffer contract.
        unsafe { write_utf8_buf(&json, buf, cap, out_len) }
    })
}

// ============================================================================
// Generic Lemnos Sensor
// ============================================================================

/// Construct a dynamic [`PdSensor`] for any `lemnos.*` device or scalar telemetry source.
///
/// # Safety
/// `target` must be a valid NUL-terminated UTF-8 string.
#[unsafe(no_mangle)]
pub unsafe extern "C" fn pdlib_sensor_new(target: *const c_char) -> *mut PdSensor {
    match catch_unwind(AssertUnwindSafe(|| {
        // SAFETY: Caller guarantees valid string.
        let t = unsafe { read_cstr(target, "target")? };
        Ok::<*mut PdSensor, Failed>(Box::into_raw(Box::new(PdSensor(Sensor::new(t)))))
    })) {
        Ok(Ok(ptr)) => ptr,
        Ok(Err(Failed(_, msg))) => {
            remember(&msg);
            std::ptr::null_mut()
        }
        Err(_) => {
            remember("pdlib_sensor_new panicked");
            std::ptr::null_mut()
        }
    }
}

/// Free a [`PdSensor`] handle.
///
/// # Safety
/// `sensor` must be null or returned by `pdlib_sensor_new`.
#[unsafe(no_mangle)]
pub unsafe extern "C" fn pdlib_sensor_free(sensor: *mut PdSensor) {
    if !sensor.is_null() {
        // SAFETY: Pointer came from `Box::into_raw`.
        let _ = catch_unwind(AssertUnwindSafe(|| unsafe { drop(Box::from_raw(sensor)) }));
    }
}

/// Read a numeric scalar field from `sensor`.
///
/// # Safety
/// `sensor`, `field`, and `out` must be valid non-null pointers.
#[unsafe(no_mangle)]
pub unsafe extern "C" fn pdlib_sensor_scalar(
    sensor: *const PdSensor,
    field: *const c_char,
    out: *mut PdScalarSample,
) -> i32 {
    guarded(|| {
        if sensor.is_null() || out.is_null() {
            return Err(arg_err("sensor or out is null"));
        }
        // SAFETY: Valid NUL-terminated string.
        let f = unsafe { read_cstr(field, "field")? };
        // SAFETY: Validated non-null handle.
        let sample = unsafe { &*sensor }
            .0
            .with_scalar_latest(f, |s, age_s, status| {
                if let Some(s) = s {
                    PdScalarSample {
                        value: s.value,
                        timestamp_ns: s.timestamp_ns,
                        age_s,
                        sequence: s.generation,
                        status: status_to_c(status),
                        reserved: 0,
                    }
                } else {
                    PdScalarSample {
                        value: 0.0,
                        timestamp_ns: 0,
                        age_s,
                        sequence: 0,
                        status: status_to_c(status),
                        reserved: 0,
                    }
                }
            });
        // SAFETY: Validated non-null writable pointer.
        unsafe { *out = sample };
        Ok(PDLIB_OK)
    })
}

/// List observed field names on `sensor` as a JSON array of strings.
///
/// # Safety
/// `sensor` must be valid; `buf` null or writable for `cap` bytes.
#[unsafe(no_mangle)]
pub unsafe extern "C" fn pdlib_sensor_fields_json(
    sensor: *const PdSensor,
    buf: *mut c_char,
    cap: usize,
    out_len: *mut usize,
) -> i32 {
    guarded(|| {
        if sensor.is_null() {
            return Err(arg_err("sensor is null"));
        }
        // SAFETY: Non-null handle.
        let fields = unsafe { &*sensor }.0.fields();
        let json =
            serde_json::to_string(&fields).map_err(|e| Failed(PDLIB_E_INTERNAL, e.to_string()))?;
        // SAFETY: Caller guarantees buffer contract.
        unsafe { write_utf8_buf(&json, buf, cap, out_len) }
    })
}

/// Write a control field on a Lemnos sensor using a JSON value.
///
/// # Safety
/// `sensor`, `field`, and `value_json` must be valid non-null pointers.
#[unsafe(no_mangle)]
pub unsafe extern "C" fn pdlib_sensor_set_json(
    sensor: *const PdSensor,
    field: *const c_char,
    value_json: *const c_char,
) -> i32 {
    guarded(|| {
        if sensor.is_null() {
            return Err(arg_err("sensor is null"));
        }
        // SAFETY: Valid NUL-terminated strings.
        let f = unsafe { read_cstr(field, "field")? };
        // SAFETY: Valid NUL-terminated string.
        let vj = unsafe { read_cstr(value_json, "value_json")? };
        let parsed: serde_json::Value = serde_json::from_slice(vj.as_bytes())
            .map_err(|e| arg_err(&format!("invalid value_json: {e}")))?;
        // SAFETY: Non-null handle.
        unsafe { &*sensor }.0.set(f, Value::from_json(parsed))?;
        Ok(PDLIB_OK)
    })
}

// ============================================================================
// Batched Signal Refresh (`pdlib_refresh_all`)
// ============================================================================

/// Create a refreshable signal handle for a pipeline's pose output.
///
/// # Safety
/// `pipeline` must be a valid non-null pointer.
#[unsafe(no_mangle)]
pub unsafe extern "C" fn pdlib_signal_from_pipeline_pose(
    pipeline: *const PdPipeline,
) -> *mut PdSignal {
    if pipeline.is_null() {
        remember("pipeline is null");
        return std::ptr::null_mut();
    }
    // SAFETY: Non-null handle.
    match catch_unwind(AssertUnwindSafe(|| {
        let sig = unsafe { &*pipeline }.0.pose();
        Box::into_raw(Box::new(PdSignal(Box::new(sig))))
    })) {
        Ok(ptr) => ptr,
        Err(_) => {
            remember("pdlib_signal_from_pipeline_pose panicked");
            std::ptr::null_mut()
        }
    }
}

/// Create a refreshable signal handle for a custom pipeline output port.
///
/// # Safety
/// `pipeline` and `port` must be valid non-null pointers.
#[unsafe(no_mangle)]
pub unsafe extern "C" fn pdlib_signal_from_pipeline_output(
    pipeline: *const PdPipeline,
    port: *const c_char,
) -> *mut PdSignal {
    match catch_unwind(AssertUnwindSafe(|| {
        if pipeline.is_null() {
            return Err(arg_err("pipeline is null"));
        }
        // SAFETY: Validated NUL-terminated string.
        let p = unsafe { read_cstr(port, "port")? };
        // SAFETY: Non-null handle.
        let sig = unsafe { &*pipeline }.0.output(p);
        Ok(Box::into_raw(Box::new(PdSignal(Box::new(sig)))))
    })) {
        Ok(Ok(ptr)) => ptr,
        Ok(Err(Failed(_, msg))) => {
            remember(&msg);
            std::ptr::null_mut()
        }
        Err(_) => {
            remember("pdlib_signal_from_pipeline_output panicked");
            std::ptr::null_mut()
        }
    }
}

/// Create a refreshable signal handle for an IMU sample.
///
/// # Safety
/// `imu` must be a valid non-null pointer.
#[unsafe(no_mangle)]
pub unsafe extern "C" fn pdlib_signal_from_imu(imu: *const PdImu) -> *mut PdSignal {
    if imu.is_null() {
        remember("imu is null");
        return std::ptr::null_mut();
    }
    // SAFETY: Non-null handle.
    match catch_unwind(AssertUnwindSafe(|| {
        let sig = unsafe { &*imu }.0.sample();
        Box::into_raw(Box::new(PdSignal(Box::new(sig))))
    })) {
        Ok(ptr) => ptr,
        Err(_) => {
            remember("pdlib_signal_from_imu panicked");
            std::ptr::null_mut()
        }
    }
}

/// Create a refreshable signal handle for a sensor scalar field.
///
/// # Safety
/// `sensor` and `field` must be valid non-null pointers.
#[unsafe(no_mangle)]
pub unsafe extern "C" fn pdlib_signal_from_sensor_scalar(
    sensor: *const PdSensor,
    field: *const c_char,
) -> *mut PdSignal {
    match catch_unwind(AssertUnwindSafe(|| {
        if sensor.is_null() {
            return Err(arg_err("sensor is null"));
        }
        // SAFETY: Validated NUL-terminated string.
        let f = unsafe { read_cstr(field, "field")? };
        // SAFETY: Non-null handle.
        let sig = unsafe { &*sensor }.0.scalar(f);
        Ok(Box::into_raw(Box::new(PdSignal(Box::new(sig)))))
    })) {
        Ok(Ok(ptr)) => ptr,
        Ok(Err(Failed(_, msg))) => {
            remember(&msg);
            std::ptr::null_mut()
        }
        Err(_) => {
            remember("pdlib_signal_from_sensor_scalar panicked");
            std::ptr::null_mut()
        }
    }
}

/// Free a [`PdSignal`] handle.
///
/// # Safety
/// `sig` must be null or returned by `pdlib_signal_from_*`.
#[unsafe(no_mangle)]
pub unsafe extern "C" fn pdlib_signal_free(sig: *mut PdSignal) {
    if !sig.is_null() {
        // SAFETY: Pointer came from `Box::into_raw`.
        let _ = catch_unwind(AssertUnwindSafe(|| unsafe { drop(Box::from_raw(sig)) }));
    }
}

/// Refresh a single signal inline and return its [`SignalStatus`] code (or negative on error).
///
/// # Safety
/// `sig` must be a valid non-null pointer.
#[unsafe(no_mangle)]
pub unsafe extern "C" fn pdlib_signal_refresh(sig: *const PdSignal) -> i32 {
    guarded(|| {
        if sig.is_null() {
            return Err(arg_err("sig is null"));
        }
        // SAFETY: Validated non-null pointer.
        Ok(status_to_c(unsafe { &*sig }.0.refresh_status()))
    })
}

/// Returns `1` if the signal received a NEW sample since its previous refresh, `0` otherwise.
///
/// # Safety
/// `sig` must be a valid non-null pointer.
#[unsafe(no_mangle)]
pub unsafe extern "C" fn pdlib_signal_has_updated(sig: *const PdSignal) -> i32 {
    guarded(|| {
        if sig.is_null() {
            return Err(arg_err("sig is null"));
        }
        // SAFETY: Validated non-null pointer.
        Ok(i32::from(unsafe { &*sig }.0.has_updated()))
    })
}

/// Returns the monotonic sample sequence number (`0` if never updated).
///
/// # Safety
/// `sig` must be a valid non-null pointer.
#[unsafe(no_mangle)]
pub unsafe extern "C" fn pdlib_signal_sequence(sig: *const PdSignal) -> u64 {
    if sig.is_null() {
        return 0;
    }
    // SAFETY: Non-null handle.
    catch_unwind(AssertUnwindSafe(|| unsafe { &*sig }.0.sequence())).unwrap_or(0)
}

/// Returns seconds elapsed since the signal last updated (`INFINITY` if never updated).
///
/// # Safety
/// `sig` must be a valid non-null pointer.
#[unsafe(no_mangle)]
pub unsafe extern "C" fn pdlib_signal_age_s(sig: *const PdSignal) -> f64 {
    if sig.is_null() {
        return f64::INFINITY;
    }
    // SAFETY: Non-null handle.
    catch_unwind(AssertUnwindSafe(|| unsafe { &*sig }.0.age_seconds())).unwrap_or(f64::INFINITY)
}

/// Refresh `count` signals in one batched FFI call for 200+ Hz robot loops.
///
/// # Safety
/// `signals` must point to `count` valid non-null `*mut PdSignal` pointers;
/// `out_statuses` may be null or writable for `count` `i32`s.
#[unsafe(no_mangle)]
pub unsafe extern "C" fn pdlib_refresh_all(
    signals: *const *mut PdSignal,
    count: usize,
    out_statuses: *mut i32,
) -> i32 {
    guarded(|| {
        if count == 0 {
            return Ok(PDLIB_OK);
        }
        if signals.is_null() {
            return Err(arg_err("signals array is null"));
        }
        // SAFETY: Caller guarantees `signals` has `count` elements.
        let slice = unsafe { std::slice::from_raw_parts(signals, count) };
        let now = pdlib::signal::monotonic_now_ns();
        for (i, &ptr) in slice.iter().enumerate() {
            if ptr.is_null() {
                return Err(arg_err(&format!("signals[{i}] is null")));
            }
            // SAFETY: Non-null valid `PdSignal` pointer.
            let st = unsafe { &*ptr }.0.refresh_status_at(now);
            if !out_statuses.is_null() {
                // SAFETY: Caller guarantees `out_statuses` has `count` writable elements.
                unsafe { *out_statuses.add(i) = status_to_c(st) };
            }
        }
        Ok(PDLIB_OK)
    })
}

// ============================================================================
// Simulation Injection FFI Helpers
// ============================================================================

/// Inject a simulated pose estimate.
///
/// # Safety
/// `target`, `pipeline`, and `estimate` must be valid non-null pointers.
#[unsafe(no_mangle)]
pub unsafe extern "C" fn pdlib_sim_inject_pose(
    target: *const c_char,
    pipeline: *const c_char,
    estimate: *const PdPoseEstimate,
) -> i32 {
    guarded(|| {
        if estimate.is_null() {
            return Err(arg_err("estimate is null"));
        }
        // SAFETY: Validated strings and struct pointer.
        let t = unsafe { read_cstr(target, "target")? };
        // SAFETY: Validated string.
        let p = unsafe { read_cstr(pipeline, "pipeline")? };
        // SAFETY: Non-null valid `PdPoseEstimate`.
        let est = unsafe { *estimate }.to_core();
        let sim = sim_handle();
        sim.inject_pose(t, p, est);
        Ok(PDLIB_OK)
    })
}

/// Inject simulated AprilTag detections.
///
/// # Safety
/// `target` and `pipeline` must be valid strings; `tags` valid for `count` items when `count > 0`.
#[unsafe(no_mangle)]
pub unsafe extern "C" fn pdlib_sim_inject_tags(
    target: *const c_char,
    pipeline: *const c_char,
    tags: *const PdTagDetection,
    count: usize,
    timestamp_ns: u64,
) -> i32 {
    guarded(|| {
        // SAFETY: Validated strings.
        let t = unsafe { read_cstr(target, "target")? };
        // SAFETY: Validated string.
        let p = unsafe { read_cstr(pipeline, "pipeline")? };
        let list = if count == 0 {
            Vec::new()
        } else {
            if tags.is_null() {
                return Err(arg_err("tags is null with count > 0"));
            }
            // SAFETY: Caller guarantees `tags` has `count` elements.
            let slice = unsafe { std::slice::from_raw_parts(tags, count) };
            slice.iter().map(Into::into).collect()
        };
        sim_handle().inject_tags(t, p, list, timestamp_ns);
        Ok(PDLIB_OK)
    })
}

/// Inject a simulated custom Daedalus port value (JSON-encoded).
///
/// # Safety
/// `target`, `pipeline`, `port`, and `value_json` must be valid NUL-terminated UTF-8 strings.
#[unsafe(no_mangle)]
pub unsafe extern "C" fn pdlib_sim_inject_port_json(
    target: *const c_char,
    pipeline: *const c_char,
    port: *const c_char,
    value_json: *const c_char,
    timestamp_ns: u64,
) -> i32 {
    guarded(|| {
        // SAFETY: Validated strings.
        let t = unsafe { read_cstr(target, "target")? };
        // SAFETY: Validated string.
        let p = unsafe { read_cstr(pipeline, "pipeline")? };
        // SAFETY: Validated string.
        let port_name = unsafe { read_cstr(port, "port")? };
        // SAFETY: Validated string.
        let vj = unsafe { read_cstr(value_json, "value_json")? };
        let parsed: serde_json::Value = serde_json::from_slice(vj.as_bytes())
            .map_err(|e| arg_err(&format!("invalid value_json: {e}")))?;
        sim_handle().inject_port(t, p, port_name, Value::from_json(parsed), timestamp_ns);
        Ok(PDLIB_OK)
    })
}

/// Inject a simulated IMU sample.
///
/// # Safety
/// `target` and `sample` must be valid non-null pointers.
#[unsafe(no_mangle)]
pub unsafe extern "C" fn pdlib_sim_inject_imu(
    target: *const c_char,
    sample: *const PdImuSample,
) -> i32 {
    guarded(|| {
        if sample.is_null() {
            return Err(arg_err("sample is null"));
        }
        // SAFETY: Validated string and pointer.
        let t = unsafe { read_cstr(target, "target")? };
        // SAFETY: Non-null valid `PdImuSample`.
        let s = unsafe { *sample };
        sim_handle().inject_imu(t, s.to_core(), s.timestamp_ns);
        Ok(PDLIB_OK)
    })
}

/// Inject a simulated generic sensor scalar value.
///
/// # Safety
/// `target` and `field` must be valid NUL-terminated UTF-8 strings.
#[unsafe(no_mangle)]
pub unsafe extern "C" fn pdlib_sim_inject_scalar(
    target: *const c_char,
    field: *const c_char,
    value: f64,
    timestamp_ns: u64,
) -> i32 {
    guarded(|| {
        // SAFETY: Validated strings.
        let t = unsafe { read_cstr(target, "target")? };
        // SAFETY: Validated string.
        let f = unsafe { read_cstr(field, "field")? };
        sim_handle().inject_scalar(t, f, value, timestamp_ns);
        Ok(PDLIB_OK)
    })
}

/// Toggle simulated connection state for `target`.
///
/// # Safety
/// `target` must be a valid NUL-terminated UTF-8 string.
#[unsafe(no_mangle)]
pub unsafe extern "C" fn pdlib_sim_set_connected(target: *const c_char, connected: i32) -> i32 {
    guarded(|| {
        // SAFETY: Validated string.
        let t = unsafe { read_cstr(target, "target")? };
        sim_handle().set_connected(t, connected != 0);
        Ok(PDLIB_OK)
    })
}

fn sim_handle() -> SimFacade {
    // Preserve existing sim state without resetting on each inject call.
    if !pdlib::is_simulated() {
        let _ = pdlib::use_simulated();
    }
    SimFacade
}

struct SimFacade;

impl SimFacade {
    fn inject_pose(&self, target: &str, pipeline: &str, mut estimate: pdlib::PoseEstimate) {
        let rt = pdlib::runtime::global();
        let ts = if estimate.timestamp_ns == 0 {
            let now = pdlib::signal::monotonic_now_ns();
            estimate.timestamp_ns = now;
            now
        } else {
            estimate.timestamp_ns
        };
        let spec = pdlib::TargetSpec::parse(target);
        let state = rt.get_or_create_pipeline(&spec, pipeline);
        state.pose.publish(estimate.clone(), ts);
        if !pipeline.is_empty() {
            rt.get_or_create_pipeline(&spec, "")
                .pose
                .publish(estimate, ts);
        }
    }

    fn inject_tags(
        &self,
        target: &str,
        pipeline: &str,
        tags: Vec<pdlib::TagDetection>,
        timestamp_ns: u64,
    ) {
        let rt = pdlib::runtime::global();
        let ts = if timestamp_ns == 0 {
            pdlib::signal::monotonic_now_ns()
        } else {
            timestamp_ns
        };
        let spec = pdlib::TargetSpec::parse(target);
        let state = rt.get_or_create_pipeline(&spec, pipeline);
        state.tags.publish(tags.clone(), ts);
        if !pipeline.is_empty() {
            rt.get_or_create_pipeline(&spec, "").tags.publish(tags, ts);
        }
    }

    fn inject_port(
        &self,
        target: &str,
        pipeline: &str,
        port: &str,
        value: Value,
        timestamp_ns: u64,
    ) {
        let rt = pdlib::runtime::global();
        let ts = if timestamp_ns == 0 {
            pdlib::signal::monotonic_now_ns()
        } else {
            timestamp_ns
        };
        let spec = pdlib::TargetSpec::parse(target);
        let state = rt.get_or_create_pipeline(&spec, pipeline);
        let mount = rt.mount_for(&spec.canonical_key());
        state.publish_port(port, value, ts, mount, rt.stale_timeout());
    }

    fn inject_imu(&self, target: &str, sample: pdlib::ImuSample, timestamp_ns: u64) {
        let rt = pdlib::runtime::global();
        let ts = if timestamp_ns == 0 {
            pdlib::signal::monotonic_now_ns()
        } else {
            timestamp_ns
        };
        let spec = pdlib::TargetSpec::parse(target);
        rt.get_or_create_imu(&spec).publish_sample(sample, ts);
    }

    fn inject_scalar(&self, target: &str, field: &str, value: f64, timestamp_ns: u64) {
        let rt = pdlib::runtime::global();
        let ts = if timestamp_ns == 0 {
            pdlib::signal::monotonic_now_ns()
        } else {
            timestamp_ns
        };
        let spec = pdlib::TargetSpec::parse(target);
        rt.get_or_create_sensor(&spec).publish_value(
            field,
            Value::Float(value),
            ts,
            rt.stale_timeout(),
        );
    }

    fn set_connected(&self, target: &str, connected: bool) {
        let rt = pdlib::runtime::global();
        let spec = pdlib::TargetSpec::parse(target);
        let key = spec.canonical_key();
        if let Ok(mut g) = rt.sim_connected.write() {
            g.insert(key.clone(), connected);
        }
        if let Ok(g) = rt.pipelines.read() {
            for ((k, _), state) in g.iter() {
                if k == &key {
                    state.set_connected(connected);
                }
            }
        }
        if let Ok(g) = rt.imus.read()
            && let Some(imu) = g.get(&key)
        {
            imu.set_connected(connected);
        }
        if let Ok(g) = rt.sensors.read()
            && let Some(sensor) = g.get(&key)
        {
            sensor.set_connected(connected);
        }
    }
}

// ============================================================================
// Live Simulated Camera Bridge (`SimCamera` -> real `helios-sim` Orion node)
// ============================================================================

/// Construct a [`PdSimCamera`] handle targeting a live `helios-sim` Orion node (e.g.
/// `"sim-cam-1"`, `"127.0.0.1:9210"`, `"orion+tcp://127.0.0.1:9210"`).
///
/// # Safety
/// `target` must be a valid NUL-terminated UTF-8 string.
#[unsafe(no_mangle)]
pub unsafe extern "C" fn pdlib_sim_camera_new(target: *const c_char) -> *mut PdSimCamera {
    match catch_unwind(AssertUnwindSafe(|| {
        // SAFETY: Caller guarantees valid NUL-terminated UTF-8 string.
        let t = unsafe { read_cstr(target, "target")? };
        Ok::<*mut PdSimCamera, Failed>(Box::into_raw(Box::new(PdSimCamera(SimCamera::new(t)))))
    })) {
        Ok(Ok(ptr)) => ptr,
        Ok(Err(Failed(_, msg))) => {
            remember(&msg);
            std::ptr::null_mut()
        }
        Err(_) => {
            remember("pdlib_sim_camera_new panicked");
            std::ptr::null_mut()
        }
    }
}

/// Free a [`PdSimCamera`] handle.
///
/// # Safety
/// `cam` must be null or returned by `pdlib_sim_camera_new` not yet freed.
#[unsafe(no_mangle)]
pub unsafe extern "C" fn pdlib_sim_camera_free(cam: *mut PdSimCamera) {
    if !cam.is_null() {
        // SAFETY: Pointer came from `Box::into_raw` in `pdlib_sim_camera_new`.
        let _ = catch_unwind(AssertUnwindSafe(|| unsafe {
            drop(Box::from_raw(cam));
        }));
    }
}

/// Publish the simulated robot's 3D field pose (SI meters + FLU quaternion) to `sim.robot_pose`.
///
/// # Safety
/// `cam` must be a valid non-null pointer.
#[unsafe(no_mangle)]
#[allow(clippy::too_many_arguments)]
pub unsafe extern "C" fn pdlib_sim_camera_set_robot_pose(
    cam: *const PdSimCamera,
    x: f64,
    y: f64,
    z: f64,
    qw: f64,
    qx: f64,
    qy: f64,
    qz: f64,
) -> i32 {
    guarded(|| {
        if cam.is_null() {
            return Err(arg_err("sim_camera is null"));
        }
        // SAFETY: Validated non-null pointer.
        unsafe { &*cam }.0.set_robot_pose(x, y, z, qw, qx, qy, qz)?;
        Ok(PDLIB_OK)
    })
}

/// Publish the simulated camera's 3D mount/world pose (SI meters + FLU quaternion) to `sim.camera_pose`.
///
/// # Safety
/// `cam` must be a valid non-null pointer.
#[unsafe(no_mangle)]
#[allow(clippy::too_many_arguments)]
pub unsafe extern "C" fn pdlib_sim_camera_set_camera_pose(
    cam: *const PdSimCamera,
    x: f64,
    y: f64,
    z: f64,
    qw: f64,
    qx: f64,
    qy: f64,
    qz: f64,
) -> i32 {
    guarded(|| {
        if cam.is_null() {
            return Err(arg_err("sim_camera is null"));
        }
        // SAFETY: Validated non-null pointer.
        unsafe { &*cam }
            .0
            .set_camera_pose(x, y, z, qw, qx, qy, qz)?;
        Ok(PDLIB_OK)
    })
}

/// Publish live sensor, lens, and scene configuration to `sim.sensor_config`.
///
/// # Safety
/// `cam` must be valid; `lens_model` and `scene` may be null or valid NUL-terminated UTF-8 strings.
#[unsafe(no_mangle)]
#[allow(clippy::too_many_arguments)]
pub unsafe extern "C" fn pdlib_sim_camera_set_sensor_config(
    cam: *const PdSimCamera,
    width: u32,
    height: u32,
    fps: f64,
    hfov_deg: f64,
    lens_model: *const c_char,
    exposure_us: f64,
    gain_db: f64,
    scene: *const c_char,
) -> i32 {
    guarded(|| {
        if cam.is_null() {
            return Err(arg_err("sim_camera is null"));
        }
        // SAFETY: Validated caller contract for optional strings.
        let lens = unsafe { read_opt_cstr(lens_model, "lens_model")? }
            .unwrap_or("pinhole")
            .to_owned();
        // SAFETY: Validated caller contract for optional strings.
        let scene_str = unsafe { read_opt_cstr(scene, "scene")? }
            .unwrap_or("frc2026_rebuilt")
            .to_owned();
        let cfg = SimSensorConfig {
            width,
            height,
            fps,
            hfov_deg,
            lens_model: lens,
            exposure_us,
            gain_db,
            scene: scene_str,
        };
        // SAFETY: Validated non-null pointer.
        unsafe { &*cam }.0.set_sensor_config(&cfg)?;
        Ok(PDLIB_OK)
    })
}

/// Returns `1` if `cam`'s simulation bridge endpoint is connected, `0` otherwise.
///
/// # Safety
/// `cam` must be a valid non-null pointer.
#[unsafe(no_mangle)]
pub unsafe extern "C" fn pdlib_sim_camera_is_connected(cam: *const PdSimCamera) -> i32 {
    guarded(|| {
        if cam.is_null() {
            return Err(arg_err("sim_camera is null"));
        }
        // SAFETY: Validated non-null pointer.
        Ok(i32::from(unsafe { &*cam }.0.is_connected()))
    })
}

/// Wait up to `timeout_ms` for `cam`'s simulation bridge endpoint to connect.
/// Returns `1` if connected, `0` otherwise.
///
/// # Safety
/// `cam` must be a valid non-null pointer.
#[unsafe(no_mangle)]
pub unsafe extern "C" fn pdlib_sim_camera_wait_connected(
    cam: *const PdSimCamera,
    timeout_ms: u32,
) -> i32 {
    guarded(|| {
        if cam.is_null() {
            return Err(arg_err("sim_camera is null"));
        }
        // SAFETY: Validated non-null pointer.
        let ok = unsafe { &*cam }
            .0
            .wait_connected(Duration::from_millis(u64::from(timeout_ms)));
        Ok(i32::from(ok))
    })
}

/// Locate a `helios-sim` runtime directory or signed `.simbundle` archive using PDLib's
/// 4-tier discovery order (explicit/env -> WPILib GradleRIO -> Atlas -> PDLib cache).
///
/// # Safety
/// `explicit_path` may be null or a valid NUL-terminated UTF-8 string. `buf`/`out_len` follow standard buffer rules.
#[unsafe(no_mangle)]
pub unsafe extern "C" fn pdlib_sim_locate_bundle(
    explicit_path: *const c_char,
    buf: *mut c_char,
    cap: usize,
    out_len: *mut usize,
) -> i32 {
    guarded(|| {
        // SAFETY: Validated caller contract for optional string.
        let explicit = unsafe { read_opt_cstr(explicit_path, "explicit_path")? }.map(PathBuf::from);
        let found = SimBundle::locate(explicit.as_deref())?;
        let text = found.to_string_lossy();
        // SAFETY: Caller guarantees buffer contract.
        unsafe { write_utf8_buf(&text, buf, cap, out_len) }
    })
}

/// Download and verify a standalone `helios-sim-<version>-<arch>.simbundle` release asset.
///
/// # Safety
/// `version` must be a valid NUL-terminated UTF-8 string; `dest_dir` may be null or UTF-8; `buf`/`out_len` follow buffer rules.
#[unsafe(no_mangle)]
pub unsafe extern "C" fn pdlib_sim_download_release_bundle(
    version: *const c_char,
    dest_dir: *const c_char,
    buf: *mut c_char,
    cap: usize,
    out_len: *mut usize,
) -> i32 {
    guarded(|| {
        // SAFETY: Validated caller strings.
        let ver = unsafe { read_cstr(version, "version")? };
        // SAFETY: Optional destination dir.
        let dest = unsafe { read_opt_cstr(dest_dir, "dest_dir")? }.map(PathBuf::from);
        let path = SimBundle::download_release_bundle(ver, dest.as_deref())?;
        let text = path.to_string_lossy();
        // SAFETY: Caller guarantees buffer contract.
        unsafe { write_utf8_buf(&text, buf, cap, out_len) }
    })
}

/// Launch a managed local `helios-sim` process from a signed `.simbundle` or extracted runtime dir.
///
/// Passing `NULL`/empty for `bundle_path`, `scene`, or `lens_model`, or `0` for `width`/`height`/
/// `fps`/`hfov_deg`/`ready_timeout_ms`, uses PDLib defaults.
///
/// # Safety
/// String pointers may be null or valid NUL-terminated UTF-8 strings (`name` may also be null -> `"sim-cam-1"`).
#[unsafe(no_mangle)]
#[allow(clippy::too_many_arguments)]
pub unsafe extern "C" fn pdlib_sim_launch(
    name: *const c_char,
    bundle_path: *const c_char,
    scene: *const c_char,
    width: u32,
    height: u32,
    fps: f64,
    hfov_deg: f64,
    lens_model: *const c_char,
    ready_timeout_ms: u32,
) -> *mut PdManagedSimCamera {
    match catch_unwind(AssertUnwindSafe(|| {
        let mut opts = SimLaunchOptions::default();
        // SAFETY: Optional caller C strings.
        if let Some(n) = unsafe { read_opt_cstr(name, "name")? } {
            opts.name = n.to_owned();
        }
        // SAFETY: Optional caller C string.
        if let Some(bp) = unsafe { read_opt_cstr(bundle_path, "bundle_path")? } {
            opts.bundle_path = Some(PathBuf::from(bp));
        }
        // SAFETY: Optional caller C string.
        if let Some(sc) = unsafe { read_opt_cstr(scene, "scene")? } {
            opts.scene = sc.to_owned();
            opts.sensor.scene = sc.to_owned();
        }
        if width > 0 {
            opts.sensor.width = width;
        }
        if height > 0 {
            opts.sensor.height = height;
        }
        if fps > 0.0 && fps.is_finite() {
            opts.sensor.fps = fps;
        }
        if hfov_deg > 0.0 && hfov_deg.is_finite() {
            opts.sensor.hfov_deg = hfov_deg;
        }
        // SAFETY: Optional caller C string.
        if let Some(lens) = unsafe { read_opt_cstr(lens_model, "lens_model")? } {
            opts.sensor.lens_model = lens.to_owned();
        }
        if ready_timeout_ms > 0 {
            opts.ready_timeout = Duration::from_millis(u64::from(ready_timeout_ms));
        }
        let managed = SimCamera::launch(opts)?;
        Ok::<*mut PdManagedSimCamera, Failed>(Box::into_raw(Box::new(PdManagedSimCamera(managed))))
    })) {
        Ok(Ok(ptr)) => ptr,
        Ok(Err(Failed(_, msg))) => {
            remember(&msg);
            std::ptr::null_mut()
        }
        Err(_) => {
            remember("pdlib_sim_launch panicked");
            std::ptr::null_mut()
        }
    }
}

/// Stop and free a [`PdManagedSimCamera`] handle.
///
/// # Safety
/// `sim` must be null or returned by `pdlib_sim_launch` not yet freed.
#[unsafe(no_mangle)]
pub unsafe extern "C" fn pdlib_sim_managed_free(sim: *mut PdManagedSimCamera) {
    if !sim.is_null() {
        // SAFETY: Pointer came from `Box::into_raw` in `pdlib_sim_launch`.
        let _ = catch_unwind(AssertUnwindSafe(|| unsafe {
            drop(Box::from_raw(sim));
        }));
    }
}

/// Gracefully stop the spawned `helios-sim` child process without freeing the handle.
///
/// # Safety
/// `sim` must be a valid non-null pointer.
#[unsafe(no_mangle)]
pub unsafe extern "C" fn pdlib_sim_managed_stop(sim: *mut PdManagedSimCamera) -> i32 {
    guarded(|| {
        if sim.is_null() {
            return Err(arg_err("managed_sim is null"));
        }
        // SAFETY: Validated non-null pointer.
        unsafe { &*sim }.0.stop();
        Ok(PDLIB_OK)
    })
}

/// Obtain a cloned [`PdSimCamera`] control handle bound to this managed simulator's Orion address.
/// Caller must free the returned handle with `pdlib_sim_camera_free`.
///
/// # Safety
/// `sim` must be a valid non-null pointer.
#[unsafe(no_mangle)]
pub unsafe extern "C" fn pdlib_sim_managed_camera(
    sim: *const PdManagedSimCamera,
) -> *mut PdSimCamera {
    match catch_unwind(AssertUnwindSafe(|| {
        if sim.is_null() {
            return Err(arg_err("managed_sim is null"));
        }
        // SAFETY: Validated non-null pointer.
        let cam = unsafe { &*sim }.0.camera().clone();
        Ok(Box::into_raw(Box::new(PdSimCamera(cam))))
    })) {
        Ok(Ok(ptr)) => ptr,
        Ok(Err(Failed(_, msg))) => {
            remember(&msg);
            std::ptr::null_mut()
        }
        Err(_) => {
            remember("pdlib_sim_managed_camera panicked");
            std::ptr::null_mut()
        }
    }
}

/// Obtain a [`PdRaze`] vision handle connected to this managed simulator's Orion address.
/// Caller must free the returned handle with `pdlib_raze_free`.
///
/// # Safety
/// `sim` must be a valid non-null pointer.
#[unsafe(no_mangle)]
pub unsafe extern "C" fn pdlib_sim_managed_raze(sim: *const PdManagedSimCamera) -> *mut PdRaze {
    match catch_unwind(AssertUnwindSafe(|| {
        if sim.is_null() {
            return Err(arg_err("managed_sim is null"));
        }
        // SAFETY: Validated non-null pointer.
        let raze = unsafe { &*sim }.0.raze();
        Ok(Box::into_raw(Box::new(PdRaze(raze))))
    })) {
        Ok(Ok(ptr)) => ptr,
        Ok(Err(Failed(_, msg))) => {
            remember(&msg);
            std::ptr::null_mut()
        }
        Err(_) => {
            remember("pdlib_sim_managed_raze panicked");
            std::ptr::null_mut()
        }
    }
}

/// Write the managed simulator's Orion TCP address (`127.0.0.1:<port>`) into `buf`.
///
/// # Safety
/// `sim` must be valid; `buf`/`out_len` follow standard buffer rules.
#[unsafe(no_mangle)]
pub unsafe extern "C" fn pdlib_sim_managed_orion_addr(
    sim: *const PdManagedSimCamera,
    buf: *mut c_char,
    cap: usize,
    out_len: *mut usize,
) -> i32 {
    guarded(|| {
        if sim.is_null() {
            return Err(arg_err("managed_sim is null"));
        }
        // SAFETY: Validated non-null pointer and caller buffer contract.
        let addr = unsafe { &*sim }.0.orion_addr();
        unsafe { write_utf8_buf(addr, buf, cap, out_len) }
    })
}

/// Write the managed simulator's HeliOS Web UI HTTP URL into `buf`.
///
/// # Safety
/// `sim` must be valid; `buf`/`out_len` follow standard buffer rules.
#[unsafe(no_mangle)]
pub unsafe extern "C" fn pdlib_sim_managed_http_url(
    sim: *const PdManagedSimCamera,
    buf: *mut c_char,
    cap: usize,
    out_len: *mut usize,
) -> i32 {
    guarded(|| {
        if sim.is_null() {
            return Err(arg_err("managed_sim is null"));
        }
        // SAFETY: Validated non-null pointer and caller buffer contract.
        let url = unsafe { &*sim }.0.http_url();
        unsafe { write_utf8_buf(url, buf, cap, out_len) }
    })
}

/// Write the managed simulator's control HTTP URL into `buf`.
///
/// # Safety
/// `sim` must be valid; `buf`/`out_len` follow standard buffer rules.
#[unsafe(no_mangle)]
pub unsafe extern "C" fn pdlib_sim_managed_sim_url(
    sim: *const PdManagedSimCamera,
    buf: *mut c_char,
    cap: usize,
    out_len: *mut usize,
) -> i32 {
    guarded(|| {
        if sim.is_null() {
            return Err(arg_err("managed_sim is null"));
        }
        // SAFETY: Validated non-null pointer and caller buffer contract.
        let url = unsafe { &*sim }.0.sim_url();
        unsafe { write_utf8_buf(url, buf, cap, out_len) }
    })
}

/// # Safety
/// Output pointers must be null or writable according to capacity.
unsafe fn write_tags_snapshot(
    sample: Option<&Sample<Vec<TagDetection>>>,
    status: SignalStatus,
    out_buf: *mut PdTagDetection,
    capacity: usize,
    out_len: *mut usize,
    out_timestamp_ns: *mut u64,
    out_status: *mut i32,
) -> Result<i32, Failed> {
    let (tags, ts): (&[TagDetection], u64) = match sample {
        Some(s) => (s.value.as_slice(), s.timestamp_ns),
        None => (&[], 0),
    };
    if !out_len.is_null() {
        // SAFETY: Caller guarantees writable pointer.
        unsafe { *out_len = tags.len() };
    }
    if !out_timestamp_ns.is_null() {
        // SAFETY: Caller guarantees writable pointer.
        unsafe { *out_timestamp_ns = ts };
    }
    if !out_status.is_null() {
        // SAFETY: Caller guarantees writable pointer.
        unsafe { *out_status = status_to_c(status) };
    }
    if !out_buf.is_null() && capacity > 0 {
        let n = tags.len().min(capacity);
        for (i, tag) in tags[..n].iter().enumerate() {
            // SAFETY: Caller guarantees `out_buf` writable for `capacity` elements.
            unsafe { *out_buf.add(i) = PdTagDetection::from(tag) };
        }
    }
    Ok(PDLIB_OK)
}

#[cfg(test)]
mod tests {
    use super::*;
    use std::ffi::CString;

    #[test]
    fn ffi_abi_version_null_guards_and_sim_roundtrip() {
        let mut maj = 0_u32;
        let mut min = 0_u32;
        // SAFETY: Valid stack pointers.
        unsafe { pdlib_abi_version(&mut maj, &mut min) };
        assert_eq!((maj, min), (PDLIB_ABI_MAJOR, PDLIB_ABI_MINOR));
        assert_eq!(
            pdlib_check_version(PDLIB_ABI_MAJOR, PDLIB_ABI_MINOR),
            PDLIB_OK
        );
        assert_eq!(pdlib_check_version(PDLIB_ABI_MAJOR + 1, 0), PDLIB_E_VERSION);

        // Null pointer rejected cleanly without panicking.
        // SAFETY: Intentionally passing null to verify error handling.
        assert_eq!(
            unsafe { pdlib_raze_pose(std::ptr::null(), std::ptr::null_mut()) },
            PDLIB_E_ARGUMENT
        );

        assert_eq!(pdlib_use_simulated(), PDLIB_OK);

        let target = CString::new("raze-front").unwrap();
        let pipe_name = CString::new("reef-loc").unwrap();
        let port_name = CString::new("centroid_x").unwrap();
        let val_json = CString::new("412.25").unwrap();

        // SAFETY: Valid C strings.
        let raze = unsafe { pdlib_raze_new(target.as_ptr()) };
        assert!(!raze.is_null());
        // SAFETY: Valid handle and C string.
        let pipe = unsafe { pdlib_raze_pipeline(raze, pipe_name.as_ptr()) };
        assert!(!pipe.is_null());

        let mut inj = PdPoseEstimate::default();
        inj.pose.translation = PdVec3 {
            x: 4.2,
            y: 1.5,
            z: 0.0,
        };
        inj.pose.rotation = PdQuaternion::default();
        inj.timestamp_ns = 9_000_000_000;
        inj.tag_count = 2;

        // SAFETY: Valid C strings and stack struct.
        assert_eq!(
            unsafe { pdlib_sim_inject_pose(target.as_ptr(), pipe_name.as_ptr(), &inj) },
            PDLIB_OK
        );
        // SAFETY: Valid C strings.
        assert_eq!(
            unsafe {
                pdlib_sim_inject_port_json(
                    target.as_ptr(),
                    pipe_name.as_ptr(),
                    port_name.as_ptr(),
                    val_json.as_ptr(),
                    9_000_000_000,
                )
            },
            PDLIB_OK
        );

        let mut got = PdPoseEstimate::default();
        // SAFETY: Valid handle and stack struct.
        assert_eq!(unsafe { pdlib_pipeline_pose(pipe, &mut got) }, PDLIB_OK);
        assert_eq!(got.status, PDLIB_SIGNAL_OK);
        assert_eq!(got.sequence, 1);
        assert!(got.age_s.is_finite() && got.age_s < 1.0);
        assert!((got.pose.translation.x - 4.2).abs() < 1e-9);

        // Per-signal refresh + has_updated tracking
        // SAFETY: Valid handle.
        let sig = unsafe { pdlib_signal_from_pipeline_output(pipe, port_name.as_ptr()) };
        assert!(!sig.is_null());
        // SAFETY: Valid handle.
        assert_eq!(unsafe { pdlib_signal_refresh(sig) }, PDLIB_SIGNAL_OK);
        // SAFETY: Valid handle.
        assert_eq!(unsafe { pdlib_signal_has_updated(sig) }, 1);
        // Second refresh without new sample -> has_updated == 0
        // SAFETY: Valid handle.
        assert_eq!(unsafe { pdlib_signal_refresh(sig) }, PDLIB_SIGNAL_OK);
        // SAFETY: Valid handle.
        assert_eq!(unsafe { pdlib_signal_has_updated(sig) }, 0);

        // Live SimCamera C ABI controls (offline sim verification)
        let sim_target = CString::new("127.0.0.1:9210").unwrap();
        let lens = CString::new("pinhole").unwrap();
        let scene = CString::new("frc2026_rebuilt").unwrap();
        // SAFETY: Valid C strings.
        let sim_cam = unsafe { pdlib_sim_camera_new(sim_target.as_ptr()) };
        assert!(!sim_cam.is_null());
        // SAFETY: Valid handle.
        assert_eq!(unsafe { pdlib_sim_camera_is_connected(sim_cam) }, 1);
        // SAFETY: Valid handle.
        assert_eq!(
            unsafe { pdlib_sim_camera_set_robot_pose(sim_cam, 3.0, 2.0, 0.0, 1.0, 0.0, 0.0, 0.0) },
            PDLIB_OK
        );
        // SAFETY: Valid handle.
        assert_eq!(
            unsafe {
                pdlib_sim_camera_set_camera_pose(sim_cam, 0.25, 0.0, 0.5, 1.0, 0.0, 0.0, 0.0)
            },
            PDLIB_OK
        );
        // SAFETY: Valid handle and C strings.
        assert_eq!(
            unsafe {
                pdlib_sim_camera_set_sensor_config(
                    sim_cam,
                    1280,
                    800,
                    60.0,
                    75.0,
                    lens.as_ptr(),
                    1500.0,
                    2.0,
                    scene.as_ptr(),
                )
            },
            PDLIB_OK
        );

        // SAFETY: Valid handles allocated above.
        unsafe {
            pdlib_sim_camera_free(sim_cam);
            pdlib_signal_free(sig);
            pdlib_pipeline_free(pipe);
            pdlib_raze_free(raze);
        }
    }

    #[test]
    fn ffi_slice_raw_stride_and_vec_parts_match_c_abi() {
        let tags = vec![PdTagDetection::default(); 4];
        let (ptr, len, cap) = tags.into_raw_parts();
        let raw_slice: *const [PdTagDetection] = std::ptr::slice_from_raw_parts(ptr, len);
        // SAFETY: `raw_slice` points to `len` contiguous `PdTagDetection` items from `Vec`.
        let total_bytes = unsafe { std::mem::size_of_val_raw(raw_slice) };
        assert_eq!(total_bytes, 4 * 216);
        // SAFETY: Exact `(ptr, len, cap)` produced by `Vec::into_raw_parts` above.
        let rebuilt = unsafe { Vec::from_raw_parts(ptr, len, cap) };
        assert_eq!(rebuilt.len(), 4);
    }
}
