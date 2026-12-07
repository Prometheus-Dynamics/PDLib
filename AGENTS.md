# Working on PDLib `next`

PDLib is the client library for the Prometheus Dynamics ecosystem (HeliOS Raze, HeliOS ESP32,
SystemCore, and any `lemnos.*` device over Orion). One pure Rust core (`crates/pdlib`) feeds a
flat, versioned C ABI (`crates/pdlib-ffi`) and a single-spec binding generator (`crates/pdlib-gen`)
producing C, C++20, Java, and Python bindings.

## Product Rules

1. **Zero required connect ceremony.** A lazy process-global Orion runtime (`OnceLock` singleton
   inside `crates/pdlib`) starts automatically when any device or pipeline is constructed
   (`Raze::new("raze-front")`, `Pipeline::new("172.31.209.217", "reef-loc")`, `Imu::new("systemcore")`).
   `pdlib::configure(...)` and `pdlib::use_simulated()` are optional helpers for tests, sim, or
   custom keys — never required in user code.
2. **Connect by any identifier.** Every device constructor accepts an IP (`"172.31.209.217"`,
   `"172.31.209.217:9200"`, `"orion+tcp://..."`), hostname (`"raze-front.local"`), Unix socket,
   board/resource ID, or friendly name (`"raze-front"`, `"raze-e5226d57"`, `"esp32-p4"`,
   `"systemcore"`). The runtime pools one Orion session per endpoint.
3. **First-class arbitrary and multiple pipelines.** Never hardcode a single localization pipeline
   per camera. `Pipeline` binds by `(target, pipeline_name)` and exposes generic typed port outputs
   (`output("port")`, `ports()`, `set_param(...)`, `activate()`) plus typed views (`pose()`,
   `pose_on("port")`, `april_tags()`, `april_tags_on("port")`).
4. **No WPILib proxy or mirror classes.** `crates/pdlib` has zero FRC/WPILib dependencies and uses
   pure SI units (`m`, `rad`, `s`, `V`, `A`, `degC`) and right-handed FLU coordinates (`+X` forward,
   `+Y` left, `+Z` up). Optional language helpers convert value types only (`toPose2d()`,
   `toPose3d()`, `toRotation3d()`); never wrap `SwerveDrivePoseEstimator`, `Commands`, or
   subsystems.

## Workspace Layout

- `crates/pdlib`: Pure Rust core (`unsafe_code = "forbid"`), lazy global runtime, Orion transport,
  deterministic sim backend, `Signal<T>`, `Raze` / `VisionCamera`, `Pipeline`, `Imu`, `LedRing`,
  `Sensor`.
- `crates/pdlib-ffi`: Versioned flat `#[repr(C)]` C ABI (`cdylib` + `staticlib` -> `libpdlib.so`)
  plus built-in JNI entrypoints (`jni` feature) so Java loads the same single shared library.
  Every FFI entrypoint runs inside `catch_unwind` and records errors in thread-local
  `pdlib_last_error()`.
- `crates/pdlib-gen`: Single-spec code generator (`--check` fails CI on drift) emitting:
  - `bindings/c/include/pdlib.h`
  - `bindings/cpp/include/pdlib/pdlib.hpp`, `bindings/cpp/include/pdlib/wpilib_geom.hpp`, `bindings/cpp/CMakeLists.txt`
  - `bindings/java/pdlib-core/`, `bindings/java/pdlib-wpilib/`, `vendordeps/PDLib-2027.json`, `vendordeps/PDLib-2026.json`
  - `bindings/python/pdlib/`, `bindings/python/pdlib_wpilib/`
- `examples/{rust,c,cpp,java,python}/`: Runnable examples and smoke checks.

## Building & Checking

On the shared machine, run all builds and tests through `/mnt/nvme-wd/agy/lab/scripts/run.sh pdlib <cmd>`:

```bash
/mnt/nvme-wd/agy/lab/scripts/run.sh pdlib cargo fmt --check
/mnt/nvme-wd/agy/lab/scripts/run.sh pdlib cargo clippy --workspace --all-targets -- -D warnings
/mnt/nvme-wd/agy/lab/scripts/run.sh pdlib cargo test --workspace
/mnt/nvme-wd/agy/lab/scripts/run.sh pdlib cargo run -p pdlib-gen -- --check
/mnt/nvme-wd/agy/lab/scripts/run.sh pdlib cargo build --release -p pdlib-ffi --target aarch64-unknown-linux-gnu
```

- Work lands on `next` only. Never push, merge, reset, or rebase `main` or `dev`.
- Never claim something works without running it and reporting exact outputs and binary sizes.
