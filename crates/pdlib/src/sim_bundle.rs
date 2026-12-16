//! Managed `helios-sim` `.simbundle` discovery, cryptographic verification, extraction,
//! GitHub Releases download, and child-process lifecycle management.
//!
//! 100% safe Rust (`#![forbid(unsafe_code)]`):
//! - Verifies Gaia signed `.simbundle` archives (`sim-bundle.toml`, `SHA256SUMS`,
//!   108-byte `LMNSSIG1` Ed25519 signature over domain `"helios-sim\0"`, and
//!   optional `files.sha256` inside `payload.tar.zst`).
//! - Extracts `payload.tar.zst` via pure-Rust `ruzstd` + `tar` into a digest-keyed
//!   cache directory with path-traversal protection and atomic rename.
//! - Spawns `bin/helios-sim run ...` on free localhost Orion/HTTP/Sim ports, waits
//!   for live Orion readiness, and cleanly terminates the child process on `Drop`.

use crate::devices::Raze;
use crate::error::{Error, Result};
use crate::sim_live::{SimCamera, SimSensorConfig};
use ed25519_dalek::{Signature, VerifyingKey};
use ruzstd::decoding::StreamingDecoder;
use serde::{Deserialize, Serialize};
use sha2::{Digest as _, Sha256};
use std::collections::BTreeMap;
use std::fs::{self, File};
use std::io::{self, BufReader, Read};
use std::net::TcpListener;
use std::ops::Deref;
use std::path::{Component, Path, PathBuf};
use std::process::{Child, Command, Stdio};
use std::sync::{Arc, Mutex};
use std::thread;
use std::time::{Duration, Instant, SystemTime, UNIX_EPOCH};

/// Gaia signed-archive domain for `helios-sim` bundles (includes trailing NUL).
pub const SIM_BUNDLE_DOMAIN: &[u8] = b"helios-sim\0";
/// Size of a `LMNSSIG1` Ed25519 signature record in bytes.
pub const LMNSSIG1_LEN: usize = 108;
/// Default trusted bench Ed25519 public key (hex) for Gaia `.simbundle` archives.
/// Its SHA-256 `key_id` is `9af003d92992f9c2211a1f5b8d33a08f610c5bae45c61f9f9f6c3a10442fdd64`.
pub const TRUSTED_BENCH_PUBKEY_HEX: &str =
    "2dc0119c392164f6d52552e31673abfa321f46e739c16c097499168c534ed485";

/// Default GitHub Releases base URL for standalone `helios-sim-*.simbundle` downloads.
pub const DEFAULT_RELEASE_BASE_URL: &str =
    "https://github.com/Prometheus-Dynamics/HeliOS/releases/download";

const SMALL_MEMBER_MAX: u64 = 4 * 1024 * 1024;
const PAYLOAD_MEMBER_MAX: u64 = 512 * 1024 * 1024;
const MESSAGE_VERSION: u32 = 1;

/// Parsed `sim-bundle.toml` manifest embedded in a `.simbundle` archive.
#[derive(Clone, Debug, PartialEq, Eq, Serialize, Deserialize)]
pub struct SimBundleManifest {
    pub format: String,
    pub name: String,
    pub version: String,
    pub arch: String,
    pub summary: String,
    pub binary: String,
}

impl Default for SimBundleManifest {
    fn default() -> Self {
        Self {
            format: "helios-sim".to_owned(),
            name: "helios-sim".to_owned(),
            version: String::new(),
            arch: host_bundle_arch().to_owned(),
            summary: String::new(),
            binary: "bin/helios-sim".to_owned(),
        }
    }
}

/// Verified and unpacked `helios-sim` bundle ready to spawn.
#[derive(Clone, Debug)]
pub struct ExtractedSimBundle {
    /// Root directory of the extracted runtime (contains `bin/helios-sim`, `lib/`, `usr/`, etc.).
    pub root_dir: PathBuf,
    /// Path to the `helios-sim` executable inside `root_dir`.
    pub binary_path: PathBuf,
    /// Optional `lib/` directory inside `root_dir` for `LD_LIBRARY_PATH` / library search path.
    pub lib_dir: Option<PathBuf>,
    /// Parsed `sim-bundle.toml` manifest (if present).
    pub manifest: SimBundleManifest,
    /// Hex SHA-256 of `payload.tar.zst` (empty when launched from an already-extracted dir).
    pub payload_sha256: String,
}

/// Launch configuration for a managed local `helios-sim` process via [`SimCamera::launch`].
#[derive(Clone, Debug, PartialEq)]
pub struct SimLaunchOptions {
    /// Virtual camera instance name (`--name`, default `"sim-cam-1"`).
    pub name: String,
    /// Optional explicit path to a `.simbundle` archive or an already-extracted bundle directory.
    /// When `None`, [`SimBundle::locate`] searches env vars, WPILib GradleRIO vendordep dirs,
    /// Atlas user/system installs, and PDLib's download cache.
    pub bundle_path: Option<PathBuf>,
    /// Optional explicit per-instance runtime data directory (`--data-dir`).
    /// When `None`, a unique temporary directory is created and removed on drop.
    pub data_dir: Option<PathBuf>,
    /// Orion TCP port (`0` = allocate a free localhost port automatically).
    pub orion_port: u16,
    /// HeliOS Web UI HTTP port (`0` = allocate a free localhost port automatically).
    pub http_port: u16,
    /// `helios-sim` control HTTP port (`0` = allocate a free localhost port automatically).
    pub sim_port: u16,
    /// Initial virtual scene (`"frc2026"`, `"ftc2026"`, `"ftc2027"`, `"empty-frc"`,
    /// `"empty-ftc"`, `"open-world"`, `"charuco"`, `"macbeth"`, `"external"`).
    pub scene: String,
    /// Initial motion mode (defaults to `"pose-driven"` so `SimCamera::set_robot_pose` drives it).
    pub motion: String,
    /// Initial sensor/lens parameters passed on the CLI.
    pub sensor: SimSensorConfig,
    /// Maximum time to wait for the spawned `helios-sim` Orion node to accept connections.
    pub ready_timeout: Duration,
    /// Optional additional trusted Ed25519 verifying keys (64-char hex).
    pub extra_trusted_pubkeys: Vec<String>,
    /// Permit unsigned `.simbundle` archives (default `false`: `sim.sig` is verified).
    pub allow_unsigned: bool,
}

impl Default for SimLaunchOptions {
    fn default() -> Self {
        Self {
            name: "sim-cam-1".to_owned(),
            bundle_path: None,
            data_dir: None,
            orion_port: 0,
            http_port: 0,
            sim_port: 0,
            scene: "frc2026".to_owned(),
            motion: "pose-driven".to_owned(),
            sensor: SimSensorConfig::default(),
            ready_timeout: Duration::from_secs(15),
            extra_trusted_pubkeys: Vec::new(),
            allow_unsigned: false,
        }
    }
}

impl SimLaunchOptions {
    /// Construct launch options for a named virtual camera instance.
    #[must_use]
    pub fn new(name: impl Into<String>) -> Self {
        Self {
            name: name.into(),
            ..Self::default()
        }
    }

    /// Set an explicit `.simbundle` archive or extracted bundle directory path.
    #[must_use]
    pub fn with_bundle_path(mut self, path: impl Into<PathBuf>) -> Self {
        self.bundle_path = Some(path.into());
        self
    }

    /// Set the initial scene (e.g. `"frc2026"`, `"charuco"`, `"open-world"`).
    #[must_use]
    pub fn with_scene(mut self, scene: impl Into<String>) -> Self {
        self.scene = scene.into();
        self
    }

    /// Set initial sensor/lens configuration.
    #[must_use]
    pub fn with_sensor(mut self, sensor: SimSensorConfig) -> Self {
        self.sensor = sensor;
        self
    }

    /// Set the maximum startup readiness timeout.
    #[must_use]
    pub fn with_ready_timeout(mut self, timeout: Duration) -> Self {
        self.ready_timeout = timeout;
        self
    }
}

/// Discovery, signature verification, extraction, and release download helpers for
/// Gaia-bundled `helios-sim` `.simbundle` archives.
pub struct SimBundle;

impl SimBundle {
    /// Locate an extracted `helios-sim` runtime directory or signed `.simbundle` archive
    /// in strict priority order:
    /// 1. Explicit path (`explicit` argument, `PDLIB_SIM_BUNDLE`, `PDLIB_SIM_DIR`)
    /// 2. WPILib GradleRIO vendordep native extraction directories (beside loaded `libpdlib` /
    ///    `PDLIB_LIB_PATH`, `LD_LIBRARY_PATH` / `DYLD_LIBRARY_PATH` / `JAVA_LIBRARY_PATH`,
    ///    `build/jni/release`, `build/jni/debug`)
    /// 3. Atlas installed user bundle (`~/.local/share/atlas/sim-bundles/current` or
    ///    `%LOCALAPPDATA%/atlas/sim-bundles/current`) or system built-in
    ///    (`/usr/lib/atlas-hardware-manager/sim`)
    /// 4. Cached PDLib download (`~/.cache/pdlib/sim-bundles/<version>` / `current`).
    pub fn locate(explicit: Option<&Path>) -> Result<PathBuf> {
        let mut searched: Vec<PathBuf> = Vec::new();

        // 1. Explicit path & environment overrides
        if let Some(p) = explicit {
            if let Some(found) = resolve_candidate_path(p) {
                return Ok(found);
            }
            return Err(Error::NotFound(format!(
                "explicit helios-sim bundle or runtime path not found: {}",
                p.display()
            )));
        }
        for var in ["PDLIB_SIM_BUNDLE", "PDLIB_SIM_DIR"] {
            if let Ok(val) = std::env::var(var) {
                let trimmed = val.trim();
                if !trimmed.is_empty() {
                    let p = PathBuf::from(trimmed);
                    if let Some(found) = resolve_candidate_path(&p) {
                        return Ok(found);
                    }
                    searched.push(p);
                }
            }
        }

        // 2. WPILib GradleRIO vendordep native extraction dirs
        for dir in wpilib_native_candidate_dirs() {
            if let Some(found) = find_bundle_in_dir(&dir) {
                return Ok(found);
            }
            searched.push(dir);
        }

        // 3. Atlas user bundle & system built-in bundle
        for dir in atlas_bundle_candidate_dirs() {
            if let Some(found) = resolve_candidate_path(&dir) {
                return Ok(found);
            }
            searched.push(dir);
        }

        // 4. Cached PDLib release download
        let cache_root = default_pdlib_sim_cache_root();
        let current = cache_root.join("current");
        if let Some(found) = resolve_candidate_path(&current) {
            return Ok(found);
        }
        if let Some(found) = find_newest_cached_bundle(&cache_root) {
            return Ok(found);
        }
        searched.push(cache_root);

        Err(Error::NotFound(format!(
            "no helios-sim runtime or .simbundle found (searched: {}). \
             Set PDLIB_SIM_BUNDLE, add pdlib-sim-bundle vendordep, install via Atlas, \
             or call SimBundle::download_release_bundle(version, None).",
            searched
                .iter()
                .map(|p| p.display().to_string())
                .collect::<Vec<_>>()
                .join(", ")
        )))
    }

    /// Verify (manifest + `SHA256SUMS` + `LMNSSIG1` Ed25519 signature) and extract a
    /// `.simbundle` archive into a digest-keyed cache directory (or validate an already
    /// extracted directory directly).
    pub fn verify_and_extract(
        bundle_path: &Path,
        cache_root: Option<&Path>,
        extra_trusted_pubkeys: &[String],
        allow_unsigned: bool,
    ) -> Result<ExtractedSimBundle> {
        if bundle_path.is_dir() {
            return open_extracted_dir(bundle_path);
        }
        if !bundle_path.is_file() {
            return Err(Error::NotFound(format!(
                "sim bundle path does not exist: {}",
                bundle_path.display()
            )));
        }

        let trusted_keys = collect_trusted_keys(extra_trusted_pubkeys);
        let verified = inspect_and_verify_archive(bundle_path, &trusted_keys, allow_unsigned)?;

        let base_cache = cache_root
            .map(Path::to_path_buf)
            .unwrap_or_else(|| default_pdlib_sim_cache_root().join("unpacked"));
        let digest_short = &verified.payload_sha256[..16.min(verified.payload_sha256.len())];
        let dest_dir = base_cache.join(format!(
            "{}-{}-{}",
            sanitize_path_segment(&verified.manifest.name),
            sanitize_path_segment(&verified.manifest.version),
            digest_short
        ));

        let marker = dest_dir.join(".extracted.ok");
        let expected_bin = dest_dir.join(&verified.manifest.binary);
        if marker.is_file() && expected_bin.is_file() {
            let lib_dir = dest_dir.join("lib");
            return Ok(ExtractedSimBundle {
                lib_dir: lib_dir.is_dir().then_some(lib_dir),
                root_dir: dest_dir,
                binary_path: expected_bin,
                manifest: verified.manifest,
                payload_sha256: verified.payload_sha256,
            });
        }

        fs::create_dir_all(&base_cache).map_err(|e| {
            Error::Internal(format!(
                "failed to create sim cache dir {}: {e}",
                base_cache.display()
            ))
        })?;

        let unique_suffix = format!(
            ".staging-{}-{}",
            std::process::id(),
            SystemTime::now()
                .duration_since(UNIX_EPOCH)
                .unwrap_or_default()
                .as_nanos()
        );
        let staging_dir = base_cache.join(format!(
            "{}-{}-{}{}",
            sanitize_path_segment(&verified.manifest.name),
            sanitize_path_segment(&verified.manifest.version),
            digest_short,
            unique_suffix
        ));
        if staging_dir.exists() {
            let _ = fs::remove_dir_all(&staging_dir);
        }
        fs::create_dir_all(&staging_dir).map_err(|e| {
            Error::Internal(format!(
                "failed to create staging dir {}: {e}",
                staging_dir.display()
            ))
        })?;

        let extract_res =
            extract_payload_from_archive(bundle_path, &staging_dir, &verified.manifest_bytes);
        if let Err(err) = extract_res {
            let _ = fs::remove_dir_all(&staging_dir);
            return Err(err);
        }

        // Write completion marker before atomic publish.
        if let Err(e) = fs::write(
            staging_dir.join(".extracted.ok"),
            format!("{}\n", verified.payload_sha256),
        ) {
            let _ = fs::remove_dir_all(&staging_dir);
            return Err(Error::Internal(format!(
                "failed to write extraction marker: {e}"
            )));
        }

        if dest_dir.exists() {
            // Another process/thread raced and already finished extracting the same digest.
            let _ = fs::remove_dir_all(&staging_dir);
        } else if let Err(e) = fs::rename(&staging_dir, &dest_dir) {
            let _ = fs::remove_dir_all(&staging_dir);
            if !expected_bin.is_file() {
                return Err(Error::Internal(format!(
                    "failed to publish extracted sim bundle {}: {e}",
                    dest_dir.display()
                )));
            }
        }

        let bin_path = dest_dir.join(&verified.manifest.binary);
        if !bin_path.is_file() {
            return Err(Error::NotFound(format!(
                "extracted sim bundle missing binary {}",
                bin_path.display()
            )));
        }
        let lib_dir = dest_dir.join("lib");
        Ok(ExtractedSimBundle {
            lib_dir: lib_dir.is_dir().then_some(lib_dir),
            root_dir: dest_dir,
            binary_path: bin_path,
            manifest: verified.manifest,
            payload_sha256: verified.payload_sha256,
        })
    }

    /// Download a signed standalone `helios-sim-<version>-<arch>.simbundle` release asset
    /// from GitHub Releases (or a `PDLIB_SIM_RELEASE_BASE_URL` / `file://` mirror), verify
    /// `sim-bundle.toml`, `SHA256SUMS`, and the `LMNSSIG1` Ed25519 signature, and store it
    /// in `~/.cache/pdlib/sim-bundles/<version>/` (or `dest_dir`).
    pub fn download_release_bundle(version: &str, dest_dir: Option<&Path>) -> Result<PathBuf> {
        let ver = version.trim().trim_start_matches('v');
        if ver.is_empty()
            || !ver
                .chars()
                .all(|c| c.is_ascii_alphanumeric() || matches!(c, '.' | '-' | '_' | '+'))
        {
            return Err(Error::InvalidArgument(format!(
                "invalid release version {version:?}"
            )));
        }

        let arch = host_bundle_arch();
        let filename = format!("helios-sim-{ver}-{arch}.simbundle");
        let base_url = std::env::var("PDLIB_SIM_RELEASE_BASE_URL")
            .ok()
            .filter(|s| !s.trim().is_empty())
            .unwrap_or_else(|| DEFAULT_RELEASE_BASE_URL.to_owned());
        let url = format!("{}/v{ver}/{filename}", base_url.trim_end_matches('/'));

        let cache_root = default_pdlib_sim_cache_root();
        let target_dir = dest_dir
            .map(Path::to_path_buf)
            .unwrap_or_else(|| cache_root.join(ver));
        fs::create_dir_all(&target_dir).map_err(|e| {
            Error::Internal(format!(
                "failed to create sim download dir {}: {e}",
                target_dir.display()
            ))
        })?;

        let dest_path = target_dir.join(&filename);
        let trusted = collect_trusted_keys(&[]);
        if dest_path.is_file() && inspect_and_verify_archive(&dest_path, &trusted, false).is_ok() {
            return Ok(dest_path);
        }

        let tmp_path = target_dir.join(format!("{filename}.download-{}", std::process::id()));
        if tmp_path.exists() {
            let _ = fs::remove_file(&tmp_path);
        }

        if let Some(local_src) = url.strip_prefix("file://") {
            fs::copy(Path::new(local_src), &tmp_path).map_err(|e| {
                Error::Internal(format!(
                    "failed copying local release bundle {local_src}: {e}"
                ))
            })?;
        } else {
            let status = Command::new("curl")
                .args(["-fsSL", "--retry", "2", "--connect-timeout", "15", "-o"])
                .arg(&tmp_path)
                .arg(&url)
                .status()
                .map_err(|e| {
                    Error::Internal(format!("failed to invoke `curl` to download {url}: {e}"))
                })?;
            if !status.success() {
                let _ = fs::remove_file(&tmp_path);
                return Err(Error::Internal(format!(
                    "downloading {url} failed with exit status {status}"
                )));
            }
        }

        if let Err(err) = inspect_and_verify_archive(&tmp_path, &trusted, false) {
            let _ = fs::remove_file(&tmp_path);
            return Err(err);
        }

        fs::rename(&tmp_path, &dest_path).map_err(|e| {
            let _ = fs::remove_file(&tmp_path);
            Error::Internal(format!(
                "failed to move verified bundle to {}: {e}",
                dest_path.display()
            ))
        })?;

        // Update `<cache_root>/current` symlink on Unix (best effort).
        #[cfg(unix)]
        if dest_dir.is_none() {
            let current = cache_root.join("current");
            let _ = fs::remove_file(&current);
            let _ = std::os::unix::fs::symlink(&dest_path, &current);
        }

        Ok(dest_path)
    }
}

/// Managed local `helios-sim` simulator process paired with a live [`SimCamera`] control handle.
///
/// Implements [`Deref<Target = SimCamera>`] so `set_robot_pose`, `set_camera_pose`,
/// `set_sensor_config`, and `raze()` can be called directly. Automatically stops the
/// spawned `helios-sim` process (and its managed sub-daemons) when dropped.
pub struct ManagedSimCamera {
    camera: SimCamera,
    name: String,
    orion_addr: String,
    http_url: String,
    sim_url: String,
    bundle_dir: PathBuf,
    data_dir: PathBuf,
    cleanup_data_dir: bool,
    child: Arc<Mutex<Option<Child>>>,
}

impl Deref for ManagedSimCamera {
    type Target = SimCamera;

    #[inline]
    fn deref(&self) -> &Self::Target {
        &self.camera
    }
}

impl ManagedSimCamera {
    /// Launch a managed local `helios-sim` device using `options`.
    pub fn launch(options: SimLaunchOptions) -> Result<Self> {
        options.sensor.validate()?;
        if options.name.trim().is_empty() {
            return Err(Error::InvalidArgument(
                "simulator instance name is empty".into(),
            ));
        }

        // Launching a real simulator child process requires live Orion transport.
        crate::use_live();

        let bundle_source = SimBundle::locate(options.bundle_path.as_deref())?;
        let extracted = SimBundle::verify_and_extract(
            &bundle_source,
            None,
            &options.extra_trusted_pubkeys,
            options.allow_unsigned,
        )?;

        let orion_port = allocate_free_port(options.orion_port)?;
        let http_port = allocate_free_port(options.http_port)?;
        let sim_port = allocate_free_port(options.sim_port)?;

        let (data_dir, cleanup_data_dir) = match options.data_dir {
            Some(dir) => (dir, false),
            None => {
                let stamp = SystemTime::now()
                    .duration_since(UNIX_EPOCH)
                    .unwrap_or_default()
                    .as_nanos();
                let dir = std::env::temp_dir().join(format!(
                    "pdlib-helios-sim-{}-{}-{}",
                    sanitize_path_segment(&options.name),
                    std::process::id(),
                    stamp
                ));
                (dir, true)
            }
        };
        fs::create_dir_all(&data_dir).map_err(|e| {
            Error::Internal(format!(
                "failed to create sim data dir {}: {e}",
                data_dir.display()
            ))
        })?;

        let log_path = data_dir.join("helios-sim.log");
        let log_file = File::create(&log_path)
            .map_err(|e| Error::Internal(format!("failed to create sim log file: {e}")))?;
        let log_err = log_file
            .try_clone()
            .map_err(|e| Error::Internal(format!("failed to clone sim log handle: {e}")))?;

        let mut cmd = Command::new(&extracted.binary_path);
        cmd.arg("run")
            .arg("--name")
            .arg(&options.name)
            .arg("--bundle-dir")
            .arg(&extracted.root_dir)
            .arg("--data-dir")
            .arg(&data_dir)
            .arg("--orion-port")
            .arg(orion_port.to_string())
            .arg("--http-port")
            .arg(http_port.to_string())
            .arg("--sim-port")
            .arg(sim_port.to_string())
            .arg("--width")
            .arg(options.sensor.width.to_string())
            .arg("--height")
            .arg(options.sensor.height.to_string())
            .arg("--fps")
            .arg(options.sensor.fps.to_string())
            .arg("--hfov")
            .arg(options.sensor.hfov_deg.to_string())
            .arg("--lens")
            .arg(&options.sensor.lens_model)
            .arg("--scene")
            .arg(&options.scene)
            .arg("--motion")
            .arg(&options.motion)
            .arg("--exposure-us")
            .arg((options.sensor.exposure_us.round().max(20.0) as u32).to_string())
            .arg("--gain-db")
            .arg(options.sensor.gain_db.to_string())
            .stdin(Stdio::null())
            .stdout(Stdio::from(log_file))
            .stderr(Stdio::from(log_err));

        if let Some(ref lib_dir) = extracted.lib_dir {
            prepend_library_search_path(&mut cmd, lib_dir);
        }

        let mut child = cmd.spawn().map_err(|e| {
            if cleanup_data_dir {
                let _ = fs::remove_dir_all(&data_dir);
            }
            Error::Internal(format!(
                "failed to spawn {}: {e}",
                extracted.binary_path.display()
            ))
        })?;

        let orion_addr = format!("127.0.0.1:{orion_port}");
        let http_url = format!("http://127.0.0.1:{http_port}");
        let sim_url = format!("http://127.0.0.1:{sim_port}");

        let camera = SimCamera::new(&orion_addr);
        let deadline = Instant::now() + options.ready_timeout;
        let mut ready = false;
        while Instant::now() < deadline {
            if let Ok(Some(status)) = child.try_wait() {
                let log_tail = read_log_tail(&log_path);
                if cleanup_data_dir {
                    let _ = fs::remove_dir_all(&data_dir);
                }
                return Err(Error::Internal(format!(
                    "helios-sim exited early with {status} before Orion was ready on {orion_addr}. log:\n{log_tail}"
                )));
            }
            if camera.wait_connected(Duration::from_millis(150)) {
                ready = true;
                break;
            }
        }

        if !ready {
            terminate_child(&mut child);
            let log_tail = read_log_tail(&log_path);
            if cleanup_data_dir {
                let _ = fs::remove_dir_all(&data_dir);
            }
            return Err(Error::Timeout(format!(
                "timed out after {:?} waiting for helios-sim Orion readiness on {orion_addr}. log:\n{log_tail}",
                options.ready_timeout
            )));
        }

        Ok(Self {
            camera,
            name: options.name,
            orion_addr,
            http_url,
            sim_url,
            bundle_dir: extracted.root_dir,
            data_dir,
            cleanup_data_dir,
            child: Arc::new(Mutex::new(Some(child))),
        })
    }

    /// Borrow the underlying [`SimCamera`] live control handle.
    #[must_use]
    pub fn camera(&self) -> &SimCamera {
        &self.camera
    }

    /// Construct a [`Raze`] vision handle connected to this managed simulator's Orion address.
    #[must_use]
    pub fn raze(&self) -> Raze {
        self.camera.raze()
    }

    /// Virtual camera instance name.
    #[must_use]
    pub fn name(&self) -> &str {
        &self.name
    }

    /// Localhost Orion TCP address (e.g. `"127.0.0.1:41234"`).
    #[must_use]
    pub fn orion_addr(&self) -> &str {
        &self.orion_addr
    }

    /// Localhost HeliOS Web UI HTTP URL (e.g. `"http://127.0.0.1:41235"`).
    #[must_use]
    pub fn http_url(&self) -> &str {
        &self.http_url
    }

    /// Localhost `helios-sim` control HTTP URL (e.g. `"http://127.0.0.1:41236"`).
    #[must_use]
    pub fn sim_url(&self) -> &str {
        &self.sim_url
    }

    /// Extracted bundle root directory used to launch this instance.
    #[must_use]
    pub fn bundle_dir(&self) -> &Path {
        &self.bundle_dir
    }

    /// Process ID of the running `helios-sim` child (or `None` if already stopped).
    #[must_use]
    pub fn pid(&self) -> Option<u32> {
        self.child
            .lock()
            .ok()
            .and_then(|g| g.as_ref().map(Child::id))
    }

    /// Gracefully stop the spawned `helios-sim` process (idempotent).
    pub fn stop(&self) {
        if let Ok(mut guard) = self.child.lock()
            && let Some(mut child) = guard.take()
        {
            terminate_child(&mut child);
        }
        if self.cleanup_data_dir && self.data_dir.exists() {
            let _ = fs::remove_dir_all(&self.data_dir);
        }
    }
}

impl Drop for ManagedSimCamera {
    fn drop(&mut self) {
        self.stop();
    }
}

// ============================================================================
// Discovery, Verification, Extraction & Process Helpers
// ============================================================================

#[derive(Clone)]
struct TrustedKey {
    id: [u8; 32],
    public: [u8; 32],
}

impl TrustedKey {
    fn from_hex(hex_str: &str) -> Option<Self> {
        let public = decode_hex32(hex_str.trim())?;
        Some(Self {
            id: sha256_bytes(&public),
            public,
        })
    }
}

struct VerifiedArchive {
    manifest: SimBundleManifest,
    manifest_bytes: Vec<u8>,
    payload_sha256: String,
}

fn host_bundle_arch() -> &'static str {
    std::env::consts::ARCH
}

fn default_pdlib_sim_cache_root() -> PathBuf {
    if let Ok(xdg) = std::env::var("XDG_CACHE_HOME")
        && !xdg.trim().is_empty()
    {
        return PathBuf::from(xdg).join("pdlib").join("sim-bundles");
    }
    #[cfg(windows)]
    if let Ok(local) = std::env::var("LOCALAPPDATA")
        && !local.trim().is_empty()
    {
        return PathBuf::from(local).join("pdlib").join("sim-bundles");
    }
    if let Ok(home) = std::env::var("HOME")
        && !home.trim().is_empty()
    {
        return PathBuf::from(home)
            .join(".cache")
            .join("pdlib")
            .join("sim-bundles");
    }
    std::env::temp_dir().join("pdlib").join("sim-bundles")
}

fn atlas_bundle_candidate_dirs() -> Vec<PathBuf> {
    let mut dirs = Vec::new();
    if let Ok(xdg) = std::env::var("XDG_DATA_HOME")
        && !xdg.trim().is_empty()
    {
        dirs.push(
            PathBuf::from(xdg)
                .join("atlas")
                .join("sim-bundles")
                .join("current"),
        );
    }
    #[cfg(windows)]
    if let Ok(local) = std::env::var("LOCALAPPDATA")
        && !local.trim().is_empty()
    {
        dirs.push(
            PathBuf::from(local)
                .join("atlas")
                .join("sim-bundles")
                .join("current"),
        );
    }
    if let Ok(home) = std::env::var("HOME")
        && !home.trim().is_empty()
    {
        dirs.push(
            PathBuf::from(home)
                .join(".local")
                .join("share")
                .join("atlas")
                .join("sim-bundles")
                .join("current"),
        );
    }
    dirs.push(PathBuf::from("/usr/lib/atlas-hardware-manager/sim"));
    dirs
}

fn wpilib_native_candidate_dirs() -> Vec<PathBuf> {
    let mut dirs = Vec::new();
    if let Ok(lib_path) = std::env::var("PDLIB_LIB_PATH")
        && let Some(parent) = Path::new(lib_path.trim()).parent()
    {
        dirs.push(parent.to_path_buf());
    }
    if let Ok(exe) = std::env::current_exe()
        && let Some(parent) = exe.parent()
    {
        dirs.push(parent.to_path_buf());
    }
    for env_var in ["JAVA_LIBRARY_PATH", "LD_LIBRARY_PATH", "DYLD_LIBRARY_PATH"] {
        if let Ok(val) = std::env::var(env_var) {
            for p in std::env::split_paths(&val) {
                if !p.as_os_str().is_empty() {
                    dirs.push(p);
                }
            }
        }
    }
    if let Ok(cwd) = std::env::current_dir() {
        dirs.push(cwd.join("build").join("jni").join("release"));
        dirs.push(cwd.join("build").join("jni").join("debug"));
        dirs.push(cwd.join("build").join("sim"));
    }
    dirs
}

fn resolve_candidate_path(path: &Path) -> Option<PathBuf> {
    if path.is_file() {
        let is_bundle = path
            .extension()
            .and_then(|e| e.to_str())
            .is_some_and(|e| e.eq_ignore_ascii_case("simbundle"));
        if is_bundle {
            return Some(path.to_path_buf());
        }
        return None;
    }
    if path.is_dir() {
        if has_helios_sim_binary(path) {
            return Some(path.to_path_buf());
        }
        return find_bundle_in_dir(path);
    }
    None
}

fn has_helios_sim_binary(dir: &Path) -> bool {
    dir.join("bin").join("helios-sim").is_file()
        || dir.join("bin").join("helios-sim.exe").is_file()
        || dir.join("helios-sim").is_file()
}

fn find_bundle_in_dir(dir: &Path) -> Option<PathBuf> {
    if !dir.is_dir() {
        return None;
    }
    if has_helios_sim_binary(dir) {
        return Some(dir.to_path_buf());
    }
    let nested = dir.join("helios-sim");
    if nested.is_dir() && has_helios_sim_binary(&nested) {
        return Some(nested);
    }
    let mut bundles: Vec<PathBuf> = fs::read_dir(dir)
        .ok()?
        .flatten()
        .map(|e| e.path())
        .filter(|p| {
            p.is_file()
                && p.extension()
                    .and_then(|e| e.to_str())
                    .is_some_and(|e| e.eq_ignore_ascii_case("simbundle"))
        })
        .collect();
    bundles.sort();
    bundles.pop()
}

fn find_newest_cached_bundle(cache_root: &Path) -> Option<PathBuf> {
    if !cache_root.is_dir() {
        return None;
    }
    let mut candidates: Vec<PathBuf> = Vec::new();
    for entry in fs::read_dir(cache_root).ok()?.flatten() {
        let p = entry.path();
        if p.file_name().and_then(|n| n.to_str()) == Some("unpacked") {
            continue;
        }
        if let Some(found) = resolve_candidate_path(&p) {
            candidates.push(found);
        }
    }
    candidates.sort();
    candidates.pop()
}

fn open_extracted_dir(dir: &Path) -> Result<ExtractedSimBundle> {
    let manifest_path = dir.join("sim-bundle.toml");
    let manifest = if manifest_path.is_file() {
        let text = fs::read_to_string(&manifest_path)
            .map_err(|e| Error::Internal(format!("reading {}: {e}", manifest_path.display())))?;
        parse_sim_bundle_toml(&text)?
    } else {
        SimBundleManifest::default()
    };
    let mut bin_path = dir.join(&manifest.binary);
    if !bin_path.is_file() {
        let alt = dir.join("helios-sim");
        if alt.is_file() {
            bin_path = alt;
        }
    }
    if !bin_path.is_file() {
        return Err(Error::NotFound(format!(
            "extracted sim dir {} does not contain {}",
            dir.display(),
            manifest.binary
        )));
    }
    let lib_dir = dir.join("lib");
    Ok(ExtractedSimBundle {
        root_dir: dir.to_path_buf(),
        binary_path: bin_path,
        lib_dir: lib_dir.is_dir().then_some(lib_dir),
        manifest,
        payload_sha256: String::new(),
    })
}

fn collect_trusted_keys(extra_hex: &[String]) -> Vec<TrustedKey> {
    let mut keys = Vec::new();
    if let Some(k) = TrustedKey::from_hex(TRUSTED_BENCH_PUBKEY_HEX) {
        keys.push(k);
    }
    if let Ok(env_hex) = std::env::var("PDLIB_SIM_TRUSTED_PUBKEY")
        && let Some(k) = TrustedKey::from_hex(&env_hex)
    {
        keys.push(k);
    }
    if let Ok(path) = std::env::var("ATLAS_BENCH_PUBKEY_FILE")
        && let Ok(raw) = fs::read(path.trim())
    {
        if raw.len() == 32 {
            let mut pk = [0_u8; 32];
            pk.copy_from_slice(&raw);
            keys.push(TrustedKey {
                id: sha256_bytes(&pk),
                public: pk,
            });
        } else if let Ok(text) = std::str::from_utf8(&raw) {
            for line in text.lines() {
                if let Some(first) = line.split_whitespace().next()
                    && let Some(k) = TrustedKey::from_hex(first)
                {
                    keys.push(k);
                }
            }
        }
    }
    for hex_str in extra_hex {
        if let Some(k) = TrustedKey::from_hex(hex_str) {
            keys.push(k);
        }
    }
    keys
}

fn inspect_and_verify_archive(
    archive_path: &Path,
    trusted_keys: &[TrustedKey],
    allow_unsigned: bool,
) -> Result<VerifiedArchive> {
    let file = File::open(archive_path)
        .map_err(|e| Error::Internal(format!("open {}: {e}", archive_path.display())))?;
    let mut tar = tar::Archive::new(BufReader::new(file));

    let mut manifest_bytes: Option<Vec<u8>> = None;
    let mut sums_bytes: Option<Vec<u8>> = None;
    let mut sig_bytes: Option<Vec<u8>> = None;
    let mut member_hashes: BTreeMap<String, String> = BTreeMap::new();

    for entry in tar
        .entries()
        .map_err(|e| Error::Decode(format!("invalid .simbundle tar archive: {e}")))?
    {
        let mut entry = entry.map_err(|e| Error::Decode(format!("reading tar entry: {e}")))?;
        let name = entry
            .path()
            .map_err(|e| Error::Decode(format!("invalid tar member path: {e}")))?
            .to_string_lossy()
            .into_owned();
        let size = entry.size();
        match name.as_str() {
            "sim-bundle.toml" => {
                if size > SMALL_MEMBER_MAX {
                    return Err(Error::Decode("sim-bundle.toml exceeds maximum size".into()));
                }
                let mut buf = Vec::with_capacity(size as usize);
                entry
                    .read_to_end(&mut buf)
                    .map_err(|e| Error::Decode(format!("reading sim-bundle.toml: {e}")))?;
                member_hashes.insert(name, encode_hex(&sha256_bytes(&buf)));
                manifest_bytes = Some(buf);
            }
            "SHA256SUMS" => {
                if size > SMALL_MEMBER_MAX {
                    return Err(Error::Decode("SHA256SUMS exceeds maximum size".into()));
                }
                let mut buf = Vec::with_capacity(size as usize);
                entry
                    .read_to_end(&mut buf)
                    .map_err(|e| Error::Decode(format!("reading SHA256SUMS: {e}")))?;
                sums_bytes = Some(buf);
            }
            "sim.sig" => {
                if size != LMNSSIG1_LEN as u64 {
                    return Err(Error::Decode(format!(
                        "sim.sig must be {LMNSSIG1_LEN} bytes, got {size}"
                    )));
                }
                let mut buf = Vec::with_capacity(LMNSSIG1_LEN);
                entry
                    .read_to_end(&mut buf)
                    .map_err(|e| Error::Decode(format!("reading sim.sig: {e}")))?;
                sig_bytes = Some(buf);
            }
            "payload.tar.zst" => {
                if size > PAYLOAD_MEMBER_MAX {
                    return Err(Error::Decode("payload.tar.zst exceeds maximum size".into()));
                }
                let digest = sha256_reader(&mut entry)
                    .map_err(|e| Error::Decode(format!("hashing payload.tar.zst: {e}")))?;
                member_hashes.insert(name, encode_hex(&digest));
            }
            other => {
                if size > SMALL_MEMBER_MAX {
                    return Err(Error::Decode(format!(
                        "member {other:?} exceeds maximum size"
                    )));
                }
                let digest = sha256_reader(&mut entry)
                    .map_err(|e| Error::Decode(format!("hashing member {other:?}: {e}")))?;
                member_hashes.insert(other.to_owned(), encode_hex(&digest));
            }
        }
    }

    let manifest_bytes =
        manifest_bytes.ok_or_else(|| Error::Decode("missing sim-bundle.toml in archive".into()))?;
    let manifest_text = std::str::from_utf8(&manifest_bytes)
        .map_err(|_| Error::Decode("sim-bundle.toml is not valid UTF-8".into()))?;
    let manifest = parse_sim_bundle_toml(manifest_text)?;
    if manifest.format != "helios-sim" {
        return Err(Error::Decode(format!(
            "unexpected sim-bundle.toml format {:?} (expected \"helios-sim\")",
            manifest.format
        )));
    }
    validate_rel_path(Path::new(&manifest.binary))?;

    let payload_sha256 = member_hashes
        .get("payload.tar.zst")
        .cloned()
        .ok_or_else(|| Error::Decode("missing payload.tar.zst in archive".into()))?;

    // Verify SHA256SUMS against computed member digests.
    let sums_bytes =
        sums_bytes.ok_or_else(|| Error::Decode("missing SHA256SUMS in archive".into()))?;
    let sums_text = std::str::from_utf8(&sums_bytes)
        .map_err(|_| Error::Decode("SHA256SUMS is not valid UTF-8".into()))?;
    let mut listed = BTreeMap::new();
    for line in sums_text.lines() {
        let trimmed = line.trim();
        if trimmed.is_empty() {
            continue;
        }
        let Some((digest_hex, member_name)) = trimmed.split_once("  ") else {
            return Err(Error::Decode(format!(
                "malformed SHA256SUMS line: {line:?}"
            )));
        };
        let digest_hex = digest_hex.trim().to_ascii_lowercase();
        let member_name = member_name.trim();
        let Some(actual) = member_hashes.get(member_name) else {
            return Err(Error::Decode(format!(
                "SHA256SUMS references missing member {member_name:?}"
            )));
        };
        if actual != &digest_hex {
            return Err(Error::Decode(format!(
                "SHA256SUMS mismatch for {member_name:?}: expected {digest_hex}, got {actual}"
            )));
        }
        listed.insert(member_name.to_owned(), digest_hex);
    }
    if !listed.contains_key("sim-bundle.toml") || !listed.contains_key("payload.tar.zst") {
        return Err(Error::Decode(
            "SHA256SUMS must cover sim-bundle.toml and payload.tar.zst".into(),
        ));
    }

    // Verify LMNSSIG1 Ed25519 signature over Gaia's signed-archive message.
    match sig_bytes {
        Some(sig) => {
            verify_lmnssig1(
                &sig,
                &manifest.name,
                &manifest.version,
                &sha256_bytes(&sums_bytes),
                trusted_keys,
            )?;
        }
        None if allow_unsigned => {}
        None => {
            return Err(Error::Decode(
                "missing sim.sig in .simbundle (refusing unsigned bundle)".into(),
            ));
        }
    }

    Ok(VerifiedArchive {
        manifest,
        manifest_bytes,
        payload_sha256,
    })
}

fn verify_lmnssig1(
    sig_record: &[u8],
    name: &str,
    version: &str,
    sums_sha256: &[u8; 32],
    trusted_keys: &[TrustedKey],
) -> Result<()> {
    if sig_record.len() != LMNSSIG1_LEN {
        return Err(Error::Decode(format!(
            "invalid LMNSSIG1 length: {} (expected {LMNSSIG1_LEN})",
            sig_record.len()
        )));
    }
    if &sig_record[0..8] != b"LMNSSIG1" {
        return Err(Error::Decode(
            "invalid signature magic (expected LMNSSIG1)".into(),
        ));
    }
    if sig_record[8] != 1 || sig_record[9..12] != [0, 0, 0] {
        return Err(Error::Decode(format!(
            "unsupported LMNSSIG1 algorithm {} or non-zero reserved bytes",
            sig_record[8]
        )));
    }
    let key_id = &sig_record[12..44];
    let Some(trusted) = trusted_keys.iter().find(|k| k.id.as_slice() == key_id) else {
        return Err(Error::Decode(format!(
            ".simbundle signed by untrusted key_id {}",
            encode_hex(key_id)
        )));
    };

    let vk = VerifyingKey::from_bytes(&trusted.public)
        .map_err(|e| Error::Decode(format!("invalid trusted Ed25519 key: {e}")))?;
    let mut sig_arr = [0_u8; 64];
    sig_arr.copy_from_slice(&sig_record[44..108]);
    let sig = Signature::from_bytes(&sig_arr);

    let msg = gaia_signed_archive_message(SIM_BUNDLE_DOMAIN, name, version, sums_sha256);
    vk.verify_strict(&msg, &sig).map_err(|e| {
        Error::Decode(format!(
            ".simbundle Ed25519 signature verification failed: {e}"
        ))
    })
}

fn gaia_signed_archive_message(
    domain_with_nul: &[u8],
    name: &str,
    version: &str,
    sums_sha256: &[u8; 32],
) -> Vec<u8> {
    let mut out = Vec::with_capacity(domain_with_nul.len() + 12 + name.len() + version.len() + 32);
    out.extend_from_slice(domain_with_nul);
    out.extend_from_slice(&MESSAGE_VERSION.to_le_bytes());
    for field in [name, version] {
        out.extend_from_slice(&(field.len() as u32).to_le_bytes());
        out.extend_from_slice(field.as_bytes());
    }
    out.extend_from_slice(sums_sha256);
    out
}

fn extract_payload_from_archive(
    archive_path: &Path,
    dest_dir: &Path,
    manifest_bytes: &[u8],
) -> Result<()> {
    let file = File::open(archive_path)
        .map_err(|e| Error::Internal(format!("reopen {}: {e}", archive_path.display())))?;
    let mut outer = tar::Archive::new(BufReader::new(file));

    let mut found_payload = false;
    for entry in outer
        .entries()
        .map_err(|e| Error::Decode(format!("reading outer tar: {e}")))?
    {
        let entry = entry.map_err(|e| Error::Decode(format!("reading outer entry: {e}")))?;
        let name = entry
            .path()
            .map_err(|e| Error::Decode(format!("outer entry path: {e}")))?
            .to_string_lossy()
            .into_owned();
        if name != "payload.tar.zst" {
            continue;
        }
        found_payload = true;
        let decoder = StreamingDecoder::new(BufReader::new(entry))
            .map_err(|e| Error::Decode(format!("init zstd decoder for payload.tar.zst: {e}")))?;
        let mut inner = tar::Archive::new(decoder);

        let mut expected_file_sums: Option<BTreeMap<String, String>> = None;
        let mut actual_file_sums: BTreeMap<String, String> = BTreeMap::new();

        for item in inner
            .entries()
            .map_err(|e| Error::Decode(format!("reading payload.tar entries: {e}")))?
        {
            let mut item =
                item.map_err(|e| Error::Decode(format!("reading payload.tar entry: {e}")))?;
            let rel = item
                .path()
                .map_err(|e| Error::Decode(format!("invalid payload path: {e}")))?
                .into_owned();
            validate_rel_path(&rel)?;

            let entry_type = item.header().entry_type();
            if rel == Path::new("files.sha256") && entry_type.is_file() {
                let mut text = String::new();
                item.read_to_string(&mut text)
                    .map_err(|e| Error::Decode(format!("reading files.sha256: {e}")))?;
                let mut map = BTreeMap::new();
                for line in text.lines() {
                    let trimmed = line.trim();
                    if trimmed.is_empty() {
                        continue;
                    }
                    if let Some((h, path_str)) = trimmed.split_once("  ") {
                        map.insert(path_str.trim().to_owned(), h.trim().to_ascii_lowercase());
                    }
                }
                expected_file_sums = Some(map);
                continue;
            }

            let target = dest_dir.join(&rel);
            if entry_type.is_dir() {
                fs::create_dir_all(&target).map_err(|e| {
                    Error::Internal(format!("creating dir {}: {e}", target.display()))
                })?;
            } else if entry_type.is_file() {
                if let Some(parent) = target.parent() {
                    fs::create_dir_all(parent).map_err(|e| {
                        Error::Internal(format!("creating parent {}: {e}", parent.display()))
                    })?;
                }
                let mode = item.header().mode().unwrap_or(0o644);
                let mut out_file = File::create(&target).map_err(|e| {
                    Error::Internal(format!("creating file {}: {e}", target.display()))
                })?;
                let digest = copy_and_sha256(&mut item, &mut out_file).map_err(|e| {
                    Error::Internal(format!("extracting {}: {e}", target.display()))
                })?;
                #[cfg(unix)]
                {
                    use std::os::unix::fs::PermissionsExt as _;
                    let perm = fs::Permissions::from_mode(mode & 0o777);
                    let _ = fs::set_permissions(&target, perm);
                }
                let rel_key = rel.to_string_lossy().replace('\\', "/");
                actual_file_sums.insert(rel_key, encode_hex(&digest));
            } else if entry_type.is_symlink()
                && let Some(link_name) = item
                    .link_name()
                    .map_err(|e| Error::Decode(format!("reading symlink target: {e}")))?
            {
                validate_symlink_target(&rel, &link_name)?;
                if let Some(parent) = target.parent() {
                    fs::create_dir_all(parent).map_err(|e| {
                        Error::Internal(format!("creating parent {}: {e}", parent.display()))
                    })?;
                }
                #[cfg(unix)]
                {
                    std::os::unix::fs::symlink(&link_name, &target).map_err(|e| {
                        Error::Internal(format!("creating symlink {}: {e}", target.display()))
                    })?;
                }
            }
        }

        if let Some(expected) = expected_file_sums {
            for (path_str, want) in expected {
                let Some(got) = actual_file_sums.get(&path_str) else {
                    return Err(Error::Decode(format!(
                        "files.sha256 lists missing extracted file {path_str:?}"
                    )));
                };
                if got != &want {
                    return Err(Error::Decode(format!(
                        "files.sha256 mismatch for {path_str:?}: expected {want}, got {got}"
                    )));
                }
            }
        }
        break;
    }

    if !found_payload {
        return Err(Error::Decode(
            "missing payload.tar.zst in .simbundle".into(),
        ));
    }

    fs::write(dest_dir.join("sim-bundle.toml"), manifest_bytes)
        .map_err(|e| Error::Internal(format!("writing sim-bundle.toml: {e}")))?;
    Ok(())
}

fn parse_sim_bundle_toml(text: &str) -> Result<SimBundleManifest> {
    let mut out = SimBundleManifest::default();
    let mut has_name = false;
    let mut has_version = false;
    for raw_line in text.lines() {
        let line = raw_line.trim();
        if line.is_empty() || line.starts_with('#') || line.starts_with('[') {
            continue;
        }
        let Some((k, v)) = line.split_once('=') else {
            continue;
        };
        let key = k.trim();
        let val = unquote_toml_str(v.trim());
        match key {
            "format" => out.format = val,
            "name" => {
                out.name = val;
                has_name = true;
            }
            "version" => {
                out.version = val;
                has_version = true;
            }
            "arch" => out.arch = val,
            "summary" => out.summary = val,
            "binary" => out.binary = val,
            _ => {}
        }
    }
    if !has_name || out.name.is_empty() {
        return Err(Error::Decode("sim-bundle.toml missing `name`".into()));
    }
    if !has_version || out.version.is_empty() {
        return Err(Error::Decode("sim-bundle.toml missing `version`".into()));
    }
    Ok(out)
}

fn unquote_toml_str(s: &str) -> String {
    let s = s.trim();
    if s.len() >= 2 && s.starts_with('"') && s.ends_with('"') {
        serde_json::from_str::<String>(s).unwrap_or_else(|_| s[1..s.len() - 1].to_owned())
    } else if s.len() >= 2 && s.starts_with('\'') && s.ends_with('\'') {
        s[1..s.len() - 1].to_owned()
    } else {
        s.to_owned()
    }
}

fn validate_rel_path(path: &Path) -> Result<()> {
    if path.is_absolute() {
        return Err(Error::Decode(format!(
            "refusing absolute path in .simbundle: {}",
            path.display()
        )));
    }
    for comp in path.components() {
        match comp {
            Component::Normal(_) | Component::CurDir => {}
            Component::ParentDir | Component::RootDir | Component::Prefix(_) => {
                return Err(Error::Decode(format!(
                    "refusing unsafe path in .simbundle: {}",
                    path.display()
                )));
            }
        }
    }
    Ok(())
}

fn validate_symlink_target(rel_link: &Path, target: &Path) -> Result<()> {
    if target.is_absolute() {
        return Err(Error::Decode(format!(
            "refusing absolute symlink target {} -> {}",
            rel_link.display(),
            target.display()
        )));
    }
    let mut depth: isize = rel_link
        .parent()
        .map(|p| {
            p.components()
                .filter(|c| matches!(c, Component::Normal(_)))
                .count() as isize
        })
        .unwrap_or(0);
    for comp in target.components() {
        match comp {
            Component::Normal(_) => depth += 1,
            Component::CurDir => {}
            Component::ParentDir => {
                depth -= 1;
                if depth < 0 {
                    return Err(Error::Decode(format!(
                        "refusing escaping symlink {} -> {}",
                        rel_link.display(),
                        target.display()
                    )));
                }
            }
            Component::RootDir | Component::Prefix(_) => {
                return Err(Error::Decode("refusing rooted symlink target".into()));
            }
        }
    }
    Ok(())
}

fn sanitize_path_segment(s: &str) -> String {
    let clean: String = s
        .chars()
        .map(|c| {
            if c.is_ascii_alphanumeric() || matches!(c, '.' | '-' | '_') {
                c
            } else {
                '_'
            }
        })
        .collect();
    if clean.is_empty() {
        "sim".to_owned()
    } else {
        clean
    }
}

fn allocate_free_port(requested: u16) -> Result<u16> {
    if requested != 0 {
        return Ok(requested);
    }
    let listener = TcpListener::bind("127.0.0.1:0")
        .map_err(|e| Error::Internal(format!("allocate localhost TCP port: {e}")))?;
    listener
        .local_addr()
        .map(|a| a.port())
        .map_err(|e| Error::Internal(format!("read ephemeral port: {e}")))
}

fn prepend_library_search_path(cmd: &mut Command, lib_dir: &Path) {
    #[cfg(target_os = "linux")]
    let var = "LD_LIBRARY_PATH";
    #[cfg(target_os = "macos")]
    let var = "DYLD_LIBRARY_PATH";
    #[cfg(windows)]
    let var = "PATH";
    #[cfg(not(any(target_os = "linux", target_os = "macos", windows)))]
    let var = "LD_LIBRARY_PATH";

    let mut paths = vec![lib_dir.to_path_buf()];
    if let Ok(existing) = std::env::var(var) {
        paths.extend(std::env::split_paths(&existing));
    }
    if let Ok(joined) = std::env::join_paths(paths) {
        cmd.env(var, joined);
    }
}

fn terminate_child(child: &mut Child) {
    if child.try_wait().ok().flatten().is_some() {
        return;
    }
    #[cfg(unix)]
    {
        let pid = child.id().to_string();
        let _ = Command::new("kill")
            .args(["-TERM", &pid])
            .stdout(Stdio::null())
            .stderr(Stdio::null())
            .status();
        let deadline = Instant::now() + Duration::from_secs(2);
        while Instant::now() < deadline {
            if child.try_wait().ok().flatten().is_some() {
                return;
            }
            thread::sleep(Duration::from_millis(25));
        }
    }
    let _ = child.kill();
    let _ = child.wait();
}

fn read_log_tail(path: &Path) -> String {
    let Ok(text) = fs::read_to_string(path) else {
        return String::new();
    };
    let lines: Vec<&str> = text.lines().collect();
    let start = lines.len().saturating_sub(25);
    lines[start..].join("\n")
}

fn sha256_bytes(data: &[u8]) -> [u8; 32] {
    let mut hasher = Sha256::new();
    hasher.update(data);
    hasher.finalize().into()
}

fn sha256_reader(reader: &mut impl Read) -> io::Result<[u8; 32]> {
    let mut hasher = Sha256::new();
    let mut buf = [0_u8; 64 * 1024];
    loop {
        let n = reader.read(&mut buf)?;
        if n == 0 {
            break;
        }
        hasher.update(&buf[..n]);
    }
    Ok(hasher.finalize().into())
}

fn copy_and_sha256(reader: &mut impl Read, writer: &mut impl io::Write) -> io::Result<[u8; 32]> {
    let mut hasher = Sha256::new();
    let mut buf = [0_u8; 64 * 1024];
    loop {
        let n = reader.read(&mut buf)?;
        if n == 0 {
            break;
        }
        hasher.update(&buf[..n]);
        writer.write_all(&buf[..n])?;
    }
    Ok(hasher.finalize().into())
}

fn encode_hex(bytes: &[u8]) -> String {
    const HEX: &[u8; 16] = b"0123456789abcdef";
    let mut out = String::with_capacity(bytes.len() * 2);
    for &b in bytes {
        out.push(HEX[(b >> 4) as usize] as char);
        out.push(HEX[(b & 0x0f) as usize] as char);
    }
    out
}

fn decode_hex32(hex: &str) -> Option<[u8; 32]> {
    let bytes = hex.as_bytes();
    if bytes.len() != 64 {
        return None;
    }
    let mut out = [0_u8; 32];
    for (i, dst) in out.iter_mut().enumerate() {
        let hi = hex_nibble(bytes[i * 2])?;
        let lo = hex_nibble(bytes[i * 2 + 1])?;
        *dst = (hi << 4) | lo;
    }
    Some(out)
}

fn hex_nibble(b: u8) -> Option<u8> {
    match b {
        b'0'..=b'9' => Some(b - b'0'),
        b'a'..=b'f' => Some(b - b'a' + 10),
        b'A'..=b'F' => Some(b - b'A' + 10),
        _ => None,
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn parses_sim_bundle_toml_manifest() {
        let raw = r#"
format = "helios-sim"
name = "helios-sim"
version = "2026.1.0"
arch = "x86_64"
summary = "Gaia-bundled simulated HeliOS camera device"
binary = "bin/helios-sim"
"#;
        let m = parse_sim_bundle_toml(raw).expect("valid manifest");
        assert_eq!(m.format, "helios-sim");
        assert_eq!(m.name, "helios-sim");
        assert_eq!(m.version, "2026.1.0");
        assert_eq!(m.arch, "x86_64");
        assert_eq!(m.binary, "bin/helios-sim");
    }

    #[test]
    fn trusted_bench_key_matches_expected_key_id() {
        let key = TrustedKey::from_hex(TRUSTED_BENCH_PUBKEY_HEX).expect("valid hex key");
        assert_eq!(
            encode_hex(&key.id),
            "9af003d92992f9c2211a1f5b8d33a08f610c5bae45c61f9f9f6c3a10442fdd64"
        );
    }

    #[test]
    fn refuses_path_traversal_and_escaping_symlinks() {
        assert!(validate_rel_path(Path::new("../evil")).is_err());
        assert!(validate_rel_path(Path::new("/etc/passwd")).is_err());
        assert!(validate_rel_path(Path::new("bin/helios-sim")).is_ok());
        assert!(
            validate_symlink_target(Path::new("lib/a.so"), Path::new("../../etc/passwd")).is_err()
        );
        assert!(validate_symlink_target(Path::new("lib/a.so"), Path::new("b.so")).is_ok());
    }
}
