# PDLib

Client library for the Prometheus Dynamics ecosystem (**HeliOS Raze**, **HeliOS ESP32**, **2027 WPILib SystemCore**, and any **`lemnos.*`** hardware over **Orion**).

- **Documentation:** [docs.prometheus-dynamics.ca](https://docs.prometheus-dynamics.ca/)
- **Releases & Offline Archives:** [github.com/Prometheus-Dynamics/PDLib/releases](https://github.com/Prometheus-Dynamics/PDLib/releases)

One pure Rust core (`crates/pdlib`) feeds a flat, versioned C ABI + embedded JNI shared library (`libpdlib.so` / `crates/pdlib-ffi`) and a single-spec code generator (`crates/pdlib-gen`) emitting **C11**, **C++20**, **Java**, and **Python** bindings.

## Installing PDLib

### WPILib 2027 / SystemCore VendorDep (Java & C++20)

In WPILib VS Code:
1. Open the Command Palette (`Ctrl+Shift+P` / `Cmd+Shift+P`)
2. Run **WPILib: Manage Vendor Libraries** → **Install new libraries (online)**
3. Paste the online VendorDep URL:

```text
https://raw.githubusercontent.com/Prometheus-Dynamics/PDLib/refs/heads/main/vendordeps/PDLib-2027.json
```

This adds `vendordeps/PDLib-2027.json` to your robot project and resolves **Java (`pdlib-core-java`, `pdlib-wpilib-java`)**, **JNI (`pdlib-native`)**, and **C++20 (`pdlib-cpp`)** binaries for:
- `linuxsystemcore` & `linuxarm64` (SystemCore)
- `linuxx86-64`, `osxuniversal`, and `windowsx86-64` (Desktop Simulation)

Maven repository URL (configured automatically by `PDLib-2027.json`):
```text
https://maven.prometheus-dynamics.ca/Prometheus-Dynamics/PDLib
```

For offline environments, download `PDLib-2027.json` and `pdlib-maven-2027.0.0.zip` from [PDLib Releases](https://github.com/Prometheus-Dynamics/PDLib/releases).

### Python / RobotPy
Download `pdlib-2027.0.0.tar.gz` (or `pip install` from [PDLib Releases](https://github.com/Prometheus-Dynamics/PDLib/releases)):
```bash
pip install pdlib-python-2027.0.0.tar.gz
```

### Rust
```toml
[dependencies]
pdlib = { git = "https://github.com/Prometheus-Dynamics/PDLib.git", tag = "v2027.0.0" }
```

### C11 / C++20 (CMake)
Download `pdlib-cmake-2027.0.0-linux.tar.gz` from [PDLib Releases](https://github.com/Prometheus-Dynamics/PDLib/releases) and link `PDLib::pdlib`.

## Design Principles

- **Zero required `connect()` ceremony.** A lazy process-global Orion runtime starts automatically when you construct any device or pipeline. On SystemCore (`linuxarm64`), it auto-detects `/run/orion/orion.sock` for zero-copy SHM rings with event-driven Linux doorbell wakeups (microsecond latency, zero polling); on desktop it connects over `orion+tcp://`.
- **Connect by any identifier.** Pass an IP (`"172.31.209.217"`), host:port (`"127.0.0.1:9210/esp32-p4"`), controller passthrough (`"orion+tcp://172.27.0.1/raze-front"`), mDNS hostname (`"raze-front.local"`), board ID (`"helios-raze-a317bcbee5226d57"`), or friendly name (`"raze-front"`, `"systemcore"`, `"lemnos.power"`). Sessions are pooled per endpoint.
- **First-class arbitrary & multiple pipelines.** Bind explicit `(target, pipeline_name)` handles (`raze.pipeline("reef-loc")`, `Pipeline::new("172.31.209.217", "algae-detector")`) with generic typed Daedalus output ports (`output("centroid_x")`, `ports()`, `output("depth")`, `output("ml")`, `output("features")`), graph triggers (`trigger("trigger.mapping.reset", true)`), and typed views (`pose()` with Eidos 6×6 `covariance` → SI `std_devs`, `pose_on("port")`, `april_tags()`, `april_tags_on("port")`).
- **On-device LED animations & queue.** Drive native Lemnos `look` patterns (`solid`, `breathe`, `chase`, `blink`), looping HSV rainbow timelines, and HeliOS named LED animation queues (`play_animation`, `release`, `animations`) directly from `LedRing`.
- **Per-signal chainable `.refresh()` & fail-loud semantics.** Refresh any signal inline (`algaeX.refresh().asDoubleOrThrow()`), inspect `ageSeconds()` / `isFresh(maxAge)` / `hasUpdated()` / `sequence()`, and fail loudly on missing, stale, disconnected, or mismatched signals. Optional `refresh_all` is available for batched 200+ Hz loops.
- **Managed simulated cameras (`SimCamera::launch`, `ManagedSimCamera`, `SimBundle`) & offline unit-test simulation (`use_simulated()`).** Auto-locate, Ed25519-verify, unpack, and spawn local `helios-sim` `.simbundle` instances on free localhost ports (`SimCamera::launch(...)`, cleanly stopped on `Drop`/`close()`) or connect to an already-running `helios-sim` Orion node (`"127.0.0.1:9210"`, `"sim-cam-1"`). Drive `set_robot_pose` → `sim.robot_pose`, `set_camera_pose` → `sim.camera_pose`, and `set_sensor_config` → `sim.sensor_config` from WPILib/desktop simulation while production `Raze`/`Pipeline` code connects unchanged over Orion; deterministic offline `use_simulated()` remains available for unit tests.
- **Pure SI + FLU, zero WPILib lock-in.** Core uses meters, radians, seconds, and right-handed FLU (`+X` forward, `+Y` left, `+Z` up) with zero WPILib dependencies. Optional thin geometry converters (`PDGeometry`, `pdlib::wpilib`, `pdlib_wpilib`) convert pure value types in both directions — never wrapping `SwerveDrivePoseEstimator` or WPILib subsystems.

## Quickstart

### Rust
```rust
use pdlib::{Imu, Pipeline, Raze};

let front = Raze::new("raze-front");
let reef = front.pipeline("reef-loc");
let algae = Pipeline::new("172.31.209.217", "algae-detector");
let imu = Imu::new("systemcore");

let reef_pose = reef.pose();
let algae_x = algae.output("centroid_x");

if let Ok(est) = reef_pose.refresh().require() {
    if reef_pose.has_updated() {
        println!("pose=({:.2}, {:.2}) age={:.3}s", est.pose.x(), est.pose.y(), reef_pose.age_seconds());
    }
}
if let Ok(cx) = algae_x.refresh().require_f64() {
    println!("algae_x={cx:.1}");
}
```

### Java
```java
import ca.pd.lib.*;

Raze front = new Raze("raze-front");
Pipeline reef = front.pipeline("reef-loc");
Pipeline algae = new Pipeline("172.31.209.217", "algae-detector");

PoseSignal reefPose = reef.pose();
PortSignal algaeX = algae.output("centroid_x");

if (reefPose.refresh().hasUpdated() && reefPose.isFresh(0.2)) {
    PoseEstimate est = reefPose.getOrThrow();
    // Pass directly to WPILib's SwerveDrivePoseEstimator using PDGeometry.toPose2d(est.pose)
}
double cx = algaeX.refresh().asDoubleOrThrow();
```

### C++20
```cpp
#include <pdlib/pdlib.hpp>

pdlib::Raze front{"raze-front"};
auto reef = front.pipeline("reef-loc");
pdlib::Pipeline algae{"172.31.209.217", "algae-detector"};

auto reefPose = reef.Pose();
auto algaeX = algae.Output("centroid_x");

auto est = reefPose.Refresh().GetOrThrow();
double cx = algaeX.Refresh().AsDoubleOrThrow();
```

### Python
```python
import pdlib

front = pdlib.Raze("raze-front")
reef = front.pipeline("reef-loc")
algae = pdlib.Pipeline("172.31.209.217", "algae-detector")

reef_pose = reef.pose()
algae_x = algae.output("centroid_x")

est = reef_pose.refresh().require()
cx = algae_x.refresh().as_float(strict=True)
```

## Examples

Browse the full index in [examples/README.md](examples/README.md), including complete FRC 2027 examples across **Java**, **C++20**, **Python**, and **Rust**:
- **AprilTag tracking & targeting** (`aprilTags()`, `hasTag()`, distance, bearing, `robotToTag`)
- **Multi-camera localization integration** (`SwerveDrivePoseEstimator` + Eidos 6×6 covariance `stdDevs`, freshness/staleness/ambiguity gating, map reset triggers)
- **Custom Daedalus / ML / depth ports**, live parameters, and triggers
- **IMU (`zeroYaw`), LED Ring animations (`playAnimation`), and Lemnos sensors telemetry**
- **Live `helios-sim` physics simulation** and **offline deterministic unit tests (`useSimulated()`)**

## Vendordep

- **2027 (WPILib SystemCore `linuxarm64` + desktop sim):** `vendordeps/PDLib-2027.json`

## Verification

```bash
./scripts/check.sh
```
