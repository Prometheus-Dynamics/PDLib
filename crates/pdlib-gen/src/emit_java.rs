//! Emits Java `pdlib-core` (ZERO WPILib deps) with chainable per-signal `.refresh()`,
//! `ageSeconds()` / `hasUpdated()` / `sequence()` / `isFresh(maxAge)` / `*OrThrow()`
//! fail-loud reads, tiny pure value-type `pdlib-wpilib` geometry helpers (NO WPILib
//! proxy/wrapper classes), and WPILib 2027 (SystemCore ARM64) & 2026 (roboRIO) vendordeps.

use crate::spec::{ABI_MAJOR, ABI_MINOR, GENERATED_BANNER, GeneratedFile, PACKAGE_VERSION};

pub fn generate() -> Vec<GeneratedFile> {
    vec![
        GeneratedFile {
            rel_path: "bindings/java/pdlib-core/src/main/java/ca/pd/lib/internal/PdlibNative.java"
                .to_owned(),
            content: emit_native_java(),
        },
        GeneratedFile {
            rel_path: "bindings/java/pdlib-core/src/main/java/ca/pd/lib/PDLib.java".to_owned(),
            content: emit_pdlib_java(),
        },
        GeneratedFile {
            rel_path: "bindings/java/pdlib-core/src/main/java/ca/pd/lib/SignalStatus.java"
                .to_owned(),
            content: emit_signal_status_java(),
        },
        GeneratedFile {
            rel_path: "bindings/java/pdlib-core/src/main/java/ca/pd/lib/SignalException.java"
                .to_owned(),
            content: emit_signal_exception_java(),
        },
        GeneratedFile {
            rel_path: "bindings/java/pdlib-core/src/main/java/ca/pd/lib/Pose3d.java".to_owned(),
            content: emit_pose3d_java(),
        },
        GeneratedFile {
            rel_path: "bindings/java/pdlib-core/src/main/java/ca/pd/lib/PoseEstimate.java"
                .to_owned(),
            content: emit_pose_estimate_java(),
        },
        GeneratedFile {
            rel_path: "bindings/java/pdlib-core/src/main/java/ca/pd/lib/ImuSample.java".to_owned(),
            content: emit_imu_sample_java(),
        },
        GeneratedFile {
            rel_path: "bindings/java/pdlib-core/src/main/java/ca/pd/lib/PoseSignal.java".to_owned(),
            content: emit_pose_signal_java(),
        },
        GeneratedFile {
            rel_path: "bindings/java/pdlib-core/src/main/java/ca/pd/lib/PortSignal.java".to_owned(),
            content: emit_port_signal_java(),
        },
        GeneratedFile {
            rel_path: "bindings/java/pdlib-core/src/main/java/ca/pd/lib/ImuSignal.java".to_owned(),
            content: emit_imu_signal_java(),
        },
        GeneratedFile {
            rel_path: "bindings/java/pdlib-core/src/main/java/ca/pd/lib/ScalarSignal.java"
                .to_owned(),
            content: emit_scalar_signal_java(),
        },
        GeneratedFile {
            rel_path: "bindings/java/pdlib-core/src/main/java/ca/pd/lib/Pipeline.java".to_owned(),
            content: emit_pipeline_java(),
        },
        GeneratedFile {
            rel_path: "bindings/java/pdlib-core/src/main/java/ca/pd/lib/Raze.java".to_owned(),
            content: emit_raze_java(),
        },
        GeneratedFile {
            rel_path: "bindings/java/pdlib-core/src/main/java/ca/pd/lib/Imu.java".to_owned(),
            content: emit_imu_java(),
        },
        GeneratedFile {
            rel_path: "bindings/java/pdlib-core/src/main/java/ca/pd/lib/LedRing.java".to_owned(),
            content: emit_led_java(),
        },
        GeneratedFile {
            rel_path: "bindings/java/pdlib-core/src/main/java/ca/pd/lib/Sensor.java".to_owned(),
            content: emit_sensor_java(),
        },
        GeneratedFile {
            rel_path: "bindings/java/pdlib-wpilib/src/main/java/ca/pd/lib/wpilib/PDGeometry.java"
                .to_owned(),
            content: emit_wpilib_geometry_java(),
        },
        GeneratedFile {
            rel_path: "bindings/java/settings.gradle".to_owned(),
            content: emit_settings_gradle(),
        },
        GeneratedFile {
            rel_path: "bindings/java/build.gradle".to_owned(),
            content: emit_root_build_gradle(),
        },
        GeneratedFile {
            rel_path: "bindings/java/pdlib-core/build.gradle".to_owned(),
            content: emit_core_build_gradle(),
        },
        GeneratedFile {
            rel_path: "bindings/java/pdlib-wpilib/build.gradle".to_owned(),
            content: emit_wpilib_build_gradle(),
        },
        GeneratedFile {
            rel_path: "vendordeps/PDLib-2027.json".to_owned(),
            content: emit_vendordep(
                2027,
                &["linuxarm64", "linuxx86-64", "osxuniversal", "windowsx86-64"],
            ),
        },
        GeneratedFile {
            rel_path: "vendordeps/PDLib-2026.json".to_owned(),
            content: emit_vendordep(
                2026,
                &[
                    "linuxathena",
                    "linuxx86-64",
                    "osxuniversal",
                    "windowsx86-64",
                ],
            ),
        },
    ]
}

fn emit_native_java() -> String {
    format!(
        r#"// {GENERATED_BANNER}
package ca.pd.lib.internal;

import java.io.IOException;
import java.io.InputStream;
import java.nio.file.Files;
import java.nio.file.Path;
import java.nio.file.StandardCopyOption;

public final class PdlibNative {{
    public static final int EXPECTED_ABI_MAJOR = {ABI_MAJOR};
    public static final int EXPECTED_ABI_MINOR = {ABI_MINOR};

    static {{
        loadNativeLibrary();
        if (abiMajor() != EXPECTED_ABI_MAJOR) {{
            throw new UnsatisfiedLinkError(
                "PDLib native ABI mismatch: expected " + EXPECTED_ABI_MAJOR + ".x, got "
                    + abiMajor() + "." + abiMinor()
            );
        }}
    }}

    private PdlibNative() {{}}

    /**
     * Resolve and load {{@code libpdlib}} via:
     * 1. Explicit {{@code -Dpdlib.library.path=/path/to/libpdlib.so}}
     * 2. Standard {{@code System.loadLibrary("pdlib")}} (WPILib vendordep / SystemCore system path)
     * 3. Bundled JAR resource {{@code /native/<platform>/<libname>}} ({{@code linuxarm64}}, {{@code linuxx86-64}}, etc.)
     */
    private static void loadNativeLibrary() {{
        String explicit = System.getProperty("pdlib.library.path");
        if (explicit != null && !explicit.isEmpty()) {{
            System.load(explicit);
            return;
        }}
        try {{
            System.loadLibrary("pdlib");
            return;
        }} catch (UnsatisfiedLinkError ignored) {{
            // Fall through to bundled classpath extraction.
        }}
        String platform = detectPlatform();
        String libFile = mapLibraryFilename();
        String resourcePath = "/native/" + platform + "/" + libFile;
        try (InputStream in = PdlibNative.class.getResourceAsStream(resourcePath)) {{
            if (in == null) {{
                throw new UnsatisfiedLinkError(
                    "Could not load 'pdlib' from java.library.path or bundled resource " + resourcePath
                );
            }}
            Path tmp = Files.createTempFile("pdlib-", "-" + libFile);
            tmp.toFile().deleteOnExit();
            Files.copy(in, tmp, StandardCopyOption.REPLACE_EXISTING);
            System.load(tmp.toAbsolutePath().toString());
        }} catch (IOException e) {{
            UnsatisfiedLinkError err = new UnsatisfiedLinkError(
                "Failed extracting bundled PDLib native library " + resourcePath + ": " + e.getMessage()
            );
            err.initCause(e);
            throw err;
        }}
    }}

    public static String detectPlatform() {{
        String os = System.getProperty("os.name", "").toLowerCase();
        String arch = System.getProperty("os.arch", "").toLowerCase();
        if (os.contains("win")) {{
            return "windowsx86-64";
        }}
        if (os.contains("mac") || os.contains("darwin")) {{
            return "osxuniversal";
        }}
        if (arch.contains("aarch64") || arch.contains("arm64")) {{
            return "linuxarm64";
        }}
        if (arch.contains("arm")) {{
            return "linuxathena";
        }}
        return "linuxx86-64";
    }}

    private static String mapLibraryFilename() {{
        String os = System.getProperty("os.name", "").toLowerCase();
        if (os.contains("win")) {{
            return "pdlib.dll";
        }}
        if (os.contains("mac") || os.contains("darwin")) {{
            return "libpdlib.dylib";
        }}
        return "libpdlib.so";
    }}

    public static native int abiMajor();
    public static native int abiMinor();

    public static native void useSimulated();
    public static native void useLive();
    public static native void configure(String defaultAddress, String keyPath, int staleTimeoutMs);

    public static native long razeNew(String target);
    public static native void razeFree(long handle);
    public static native long razePipeline(long handle, String name);
    public static native int razePose(long handle, double[] outDoubles, long[] outLongs);
    public static native boolean razeHasTag(long handle, int tagId);
    public static native int razeSwitchPipeline(long handle, String name);
    public static native int razeSetMount(
        long handle, double x, double y, double z, double qw, double qx, double qy, double qz
    );
    public static native boolean razeIsConnected(long handle);

    public static native long pipelineNew(String target, String name);
    public static native void pipelineFree(long handle);
    public static native int pipelinePose(long handle, double[] outDoubles, long[] outLongs);
    public static native int pipelinePoseOn(long handle, String port, double[] outDoubles, long[] outLongs);
    public static native String pipelineOutputJson(
        long handle, String port, double[] outDoubles, long[] outLongs
    );
    public static native String pipelinePortsJson(long handle);
    public static native int pipelineSetParamJson(long handle, String key, String valueJson);
    public static native int pipelineActivate(long handle);

    public static native long imuNew(String target);
    public static native void imuFree(long handle);
    public static native int imuSample(long handle, double[] outDoubles, long[] outLongs);
    public static native int imuZeroYaw(long handle);

    public static native long ledNew(String target);
    public static native void ledFree(long handle);
    public static native int ledSet(long handle, int mode, int r, int g, int b, double param);

    public static native long sensorNew(String target);
    public static native void sensorFree(long handle);
    public static native int sensorScalar(long handle, String field, double[] outVal, long[] outLongs);

    public static native int simInjectPose(
        String target,
        String pipeline,
        double x,
        double y,
        double z,
        double qw,
        double qx,
        double qy,
        double qz,
        long timestampNs,
        int tagCount,
        double avgDist,
        double ambiguity
    );
    public static native int simInjectPortJson(
        String target, String pipeline, String port, String valueJson, long timestampNs
    );
    public static native int simInjectImu(
        String target,
        double qw,
        double qx,
        double qy,
        double qz,
        double roll,
        double pitch,
        double yaw,
        double ax,
        double ay,
        double az,
        double gx,
        double gy,
        double gz,
        double rateHz,
        long timestampNs
    );
    public static native int simInjectScalar(String target, String field, double value, long timestampNs);
}}
"#
    )
}

fn emit_pdlib_java() -> String {
    format!(
        r#"// {GENERATED_BANNER}
package ca.pd.lib;

import ca.pd.lib.internal.PdlibNative;

/**
 * Optional PDLib configuration and simulation helpers.
 * Never required in production robot code: constructing {{@link Raze}}, {{@link Pipeline}},
 * {{@link Imu}}, {{@link LedRing}}, or {{@link Sensor}} starts the lazy Orion runtime automatically.
 */
public final class PDLib {{
    private PDLib() {{}}

    public static void configure(String defaultAddress, String keyPath, int staleTimeoutMs) {{
        PdlibNative.configure(defaultAddress, keyPath, staleTimeoutMs);
    }}

    public static void useSimulated() {{
        PdlibNative.useSimulated();
    }}

    public static void useLive() {{
        PdlibNative.useLive();
    }}

    public static void simInjectPose(
        String target,
        String pipeline,
        Pose3d pose,
        long timestampNs,
        int tagCount,
        double avgDistM,
        double ambiguity
    ) {{
        PdlibNative.simInjectPose(
            target, pipeline, pose.x, pose.y, pose.z, pose.qw, pose.qx, pose.qy, pose.qz,
            timestampNs, tagCount, avgDistM, ambiguity
        );
    }}

    public static void simInjectPortJson(
        String target, String pipeline, String port, String valueJson, long timestampNs
    ) {{
        PdlibNative.simInjectPortJson(target, pipeline, port, valueJson, timestampNs);
    }}

    public static void simInjectImu(
        String target, double rollRad, double pitchRad, double yawRad, double rateHz, long timestampNs
    ) {{
        double cr = Math.cos(rollRad * 0.5), sr = Math.sin(rollRad * 0.5);
        double cp = Math.cos(pitchRad * 0.5), sp = Math.sin(pitchRad * 0.5);
        double cy = Math.cos(yawRad * 0.5), sy = Math.sin(yawRad * 0.5);
        double qw = cr * cp * cy + sr * sp * sy;
        double qx = sr * cp * cy - cr * sp * sy;
        double qy = cr * sp * cy + sr * cp * sy;
        double qz = cr * cp * sy - sr * sp * cy;
        PdlibNative.simInjectImu(
            target, qw, qx, qy, qz, rollRad, pitchRad, yawRad, 0.0, 0.0, 9.81, 0.0, 0.0, 0.0, rateHz, timestampNs
        );
    }}

    public static void simInjectScalar(String target, String field, double value, long timestampNs) {{
        PdlibNative.simInjectScalar(target, field, value, timestampNs);
    }}
}}
"#
    )
}

fn emit_signal_status_java() -> String {
    format!(
        r#"// {GENERATED_BANNER}
package ca.pd.lib;

public enum SignalStatus {{
    OK(0),
    STALE(1),
    DISCONNECTED(2),
    NOT_AVAILABLE(3);

    public final int code;

    SignalStatus(int code) {{
        this.code = code;
    }}

    public static SignalStatus fromCode(int code) {{
        for (SignalStatus s : values()) {{
            if (s.code == code) {{
                return s;
            }}
        }}
        return NOT_AVAILABLE;
    }}
}}
"#
    )
}

fn emit_signal_exception_java() -> String {
    format!(
        r#"// {GENERATED_BANNER}
package ca.pd.lib;

/** Fail-loud exception thrown by {{@code *OrThrow()}} reads when a signal is missing, stale, disconnected, or wrong type. */
public final class SignalException extends RuntimeException {{
    private final SignalStatus status;

    public SignalException(SignalStatus status, String message) {{
        super(message);
        this.status = status;
    }}

    public SignalStatus status() {{
        return status;
    }}
}}
"#
    )
}

fn emit_pose3d_java() -> String {
    format!(
        r#"// {GENERATED_BANNER}
package ca.pd.lib;

/** Pure SI + FLU 3D pose (meters, unit quaternion). Zero WPILib dependency. */
public final class Pose3d {{
    public final double x;
    public final double y;
    public final double z;
    public final double qw;
    public final double qx;
    public final double qy;
    public final double qz;

    public Pose3d(double x, double y, double z, double qw, double qx, double qy, double qz) {{
        this.x = x;
        this.y = y;
        this.z = z;
        this.qw = qw;
        this.qx = qx;
        this.qy = qy;
        this.qz = qz;
    }}

    public static Pose3d fromXyzYaw(double x, double y, double z, double yawRad) {{
        return new Pose3d(x, y, z, Math.cos(yawRad * 0.5), 0.0, 0.0, Math.sin(yawRad * 0.5));
    }}

    public double yawRad() {{
        return Math.atan2(2.0 * (qw * qz + qx * qy), 1.0 - 2.0 * (qy * qy + qz * qz));
    }}
}}
"#
    )
}

fn emit_pose_estimate_java() -> String {
    format!(
        r#"// {GENERATED_BANNER}
package ca.pd.lib;

public final class PoseEstimate {{
    public final Pose3d pose;
    public final long timestampNs;
    public final double ageSeconds;
    public final long sequence;
    public final double latencyS;
    public final int tagCount;
    public final double avgTagDistM;
    public final double avgTagArea;
    public final double ambiguity;
    public final SignalStatus status;

    public PoseEstimate(
        Pose3d pose,
        long timestampNs,
        double ageSeconds,
        long sequence,
        double latencyS,
        int tagCount,
        double avgTagDistM,
        double avgTagArea,
        double ambiguity,
        SignalStatus status
    ) {{
        this.pose = pose;
        this.timestampNs = timestampNs;
        this.ageSeconds = ageSeconds;
        this.sequence = sequence;
        this.latencyS = latencyS;
        this.tagCount = tagCount;
        this.avgTagDistM = avgTagDistM;
        this.avgTagArea = avgTagArea;
        this.ambiguity = ambiguity;
        this.status = status;
    }}

    public double timestampSeconds() {{
        return timestampNs * 1e-9;
    }}

    public boolean isFresh() {{
        return status == SignalStatus.OK;
    }}

    static PoseEstimate fromBuffers(double[] d, long[] l) {{
        return new PoseEstimate(
            new Pose3d(d[0], d[1], d[2], d[3], d[4], d[5], d[6]),
            l[0],
            d[17],
            l[3],
            d[7],
            (int) l[1],
            d[8],
            d[9],
            d[10],
            SignalStatus.fromCode((int) l[2])
        );
    }}
}}
"#
    )
}

fn emit_imu_sample_java() -> String {
    format!(
        r#"// {GENERATED_BANNER}
package ca.pd.lib;

public final class ImuSample {{
    public final double qw, qx, qy, qz;
    public final double rollRad, pitchRad, yawRad;
    public final double accelX, accelY, accelZ;
    public final double gyroX, gyroY, gyroZ;
    public final double magX, magY, magZ;
    public final double temperatureC;
    public final double rateHz;
    public final double ageSeconds;
    public final long timestampNs;
    public final long sequence;
    public final SignalStatus status;

    public ImuSample(double[] d, long[] l) {{
        this.qw = d[0]; this.qx = d[1]; this.qy = d[2]; this.qz = d[3];
        this.rollRad = d[4]; this.pitchRad = d[5]; this.yawRad = d[6];
        this.accelX = d[7]; this.accelY = d[8]; this.accelZ = d[9];
        this.gyroX = d[10]; this.gyroY = d[11]; this.gyroZ = d[12];
        this.magX = d[13]; this.magY = d[14]; this.magZ = d[15];
        this.temperatureC = d[16]; this.rateHz = d[17]; this.ageSeconds = d[18];
        this.timestampNs = l[0];
        this.status = SignalStatus.fromCode((int) l[1]);
        this.sequence = l[2];
    }}

    public boolean isFresh() {{
        return status == SignalStatus.OK;
    }}
}}
"#
    )
}

fn emit_pose_signal_java() -> String {
    format!(
        r#"// {GENERATED_BANNER}
package ca.pd.lib;

import ca.pd.lib.internal.PdlibNative;

/** Chainable per-signal handle for a pipeline's pose output. */
public final class PoseSignal {{
    private final long handle;
    private final String port;
    private final boolean isRaze;
    private final double[] doubles = new double[18];
    private final long[] longs = new long[4];
    private PoseEstimate cached;
    private long lastSequence = 0;
    private boolean updated = false;

    PoseSignal(long handle, String port, boolean isRaze) {{
        this.handle = handle;
        this.port = port;
        this.isRaze = isRaze;
    }}

    public PoseSignal refresh() {{
        PoseEstimate next = readNow();
        this.updated = next.sequence > this.lastSequence;
        this.lastSequence = next.sequence;
        this.cached = next;
        return this;
    }}

    private PoseEstimate readNow() {{
        if (isRaze) {{
            PdlibNative.razePose(handle, doubles, longs);
        }} else if (port == null || port.isEmpty()) {{
            PdlibNative.pipelinePose(handle, doubles, longs);
        }} else {{
            PdlibNative.pipelinePoseOn(handle, port, doubles, longs);
        }}
        return PoseEstimate.fromBuffers(doubles, longs);
    }}

    private PoseEstimate active() {{
        return cached != null ? cached : readNow();
    }}

    public PoseEstimate get() {{ return active(); }}

    public PoseEstimate getOrThrow() {{ return getOrThrow(-1.0); }}

    public PoseEstimate getOrThrow(double maxAgeSeconds) {{
        PoseEstimate cur = active();
        if (cur.status == SignalStatus.DISCONNECTED) {{
            throw new SignalException(cur.status, "pose signal disconnected");
        }}
        if (cur.status == SignalStatus.NOT_AVAILABLE || cur.sequence == 0) {{
            throw new SignalException(SignalStatus.NOT_AVAILABLE, "pose signal missing");
        }}
        if (cur.status == SignalStatus.STALE || (maxAgeSeconds >= 0.0 && cur.ageSeconds > maxAgeSeconds)) {{
            throw new SignalException(SignalStatus.STALE, "pose signal stale (age=" + cur.ageSeconds + "s)");
        }}
        return cur;
    }}

    public double ageSeconds() {{ return active().ageSeconds; }}
    public double ageMs() {{ double s = ageSeconds(); return Double.isFinite(s) ? s * 1e3 : s; }}
    public boolean isPresent() {{ return active().sequence > 0; }}
    public boolean isFresh() {{ return active().status == SignalStatus.OK; }}
    public boolean isFresh(double maxAgeSeconds) {{
        PoseEstimate cur = active();
        return cur.status == SignalStatus.OK && cur.ageSeconds <= maxAgeSeconds;
    }}
    public boolean isStale(double maxAgeSeconds) {{ return !isFresh(maxAgeSeconds); }}
    public boolean hasUpdated() {{ return cached != null ? updated : (readNow().sequence > lastSequence); }}
    public long sequence() {{ return active().sequence; }}
    public long timestampNs() {{ return active().timestampNs; }}
    public double timestampSeconds() {{ return active().timestampSeconds(); }}
    public SignalStatus status() {{ return active().status; }}
}}
"#
    )
}

fn emit_port_signal_java() -> String {
    format!(
        r#"// {GENERATED_BANNER}
package ca.pd.lib;

import ca.pd.lib.internal.PdlibNative;
import java.util.OptionalDouble;

/** Chainable per-signal handle for any custom Daedalus output port. */
public final class PortSignal {{
    private final long pipelineHandle;
    private final String port;
    private final double[] doubles = new double[1];
    private final long[] longs = new long[4];

    private int valueType = 0;
    private SignalStatus status = SignalStatus.NOT_AVAILABLE;
    private long timestampNs = 0;
    private double ageSeconds = Double.POSITIVE_INFINITY;
    private long sequence = 0;
    private String json = "null";

    private long lastSequence = 0;
    private boolean updated = false;
    private boolean refreshed = false;

    PortSignal(long pipelineHandle, String port) {{
        this.pipelineHandle = pipelineHandle;
        this.port = port;
    }}

    public PortSignal refresh() {{
        readIntoFields();
        this.updated = this.sequence > this.lastSequence;
        this.lastSequence = this.sequence;
        this.refreshed = true;
        return this;
    }}

    private void readIntoFields() {{
        String raw = PdlibNative.pipelineOutputJson(pipelineHandle, port, doubles, longs);
        this.valueType = (int) longs[0];
        this.status = SignalStatus.fromCode((int) longs[1]);
        this.timestampNs = longs[2];
        this.sequence = longs[3];
        this.ageSeconds = doubles[0];
        this.json = raw == null ? "null" : raw;
    }}

    private void ensureLoaded() {{
        if (!refreshed) {{
            readIntoFields();
        }}
    }}

    private void requireFresh(double maxAgeSeconds) {{
        ensureLoaded();
        if (status == SignalStatus.DISCONNECTED) {{
            throw new SignalException(status, "port '" + port + "' disconnected");
        }}
        if (status == SignalStatus.NOT_AVAILABLE || sequence == 0) {{
            throw new SignalException(SignalStatus.NOT_AVAILABLE, "port '" + port + "' missing");
        }}
        if (status == SignalStatus.STALE || (maxAgeSeconds >= 0.0 && ageSeconds > maxAgeSeconds)) {{
            throw new SignalException(SignalStatus.STALE, "port '" + port + "' stale (age=" + ageSeconds + "s)");
        }}
    }}

    public OptionalDouble asDouble() {{
        ensureLoaded();
        if (sequence == 0) return OptionalDouble.empty();
        try {{
            return OptionalDouble.of(Double.parseDouble(json.trim()));
        }} catch (NumberFormatException e) {{
            return OptionalDouble.empty();
        }}
    }}

    public double asDouble(double fallback) {{
        return asDouble().orElse(fallback);
    }}

    public double asDoubleOrThrow() {{ return asDoubleOrThrow(-1.0); }}

    public double asDoubleOrThrow(double maxAgeSeconds) {{
        requireFresh(maxAgeSeconds);
        try {{
            return Double.parseDouble(json.trim());
        }} catch (NumberFormatException e) {{
            throw new SignalException(status, "port '" + port + "' type mismatch: expected double, got " + json);
        }}
    }}

    public long asLongOrThrow() {{
        requireFresh(-1.0);
        try {{
            return Long.parseLong(json.trim());
        }} catch (NumberFormatException e) {{
            throw new SignalException(status, "port '" + port + "' type mismatch: expected long, got " + json);
        }}
    }}

    public boolean asBooleanOrThrow() {{
        requireFresh(-1.0);
        String t = json.trim();
        if ("true".equalsIgnoreCase(t)) return true;
        if ("false".equalsIgnoreCase(t)) return false;
        throw new SignalException(status, "port '" + port + "' type mismatch: expected boolean, got " + json);
    }}

    public String asJson() {{
        ensureLoaded();
        return json;
    }}

    public double ageSeconds() {{ ensureLoaded(); return ageSeconds; }}
    public double ageMs() {{ double s = ageSeconds(); return Double.isFinite(s) ? s * 1e3 : s; }}
    public boolean isPresent() {{ ensureLoaded(); return sequence > 0; }}
    public boolean isFresh() {{ ensureLoaded(); return status == SignalStatus.OK; }}
    public boolean isFresh(double maxAgeSeconds) {{ ensureLoaded(); return status == SignalStatus.OK && ageSeconds <= maxAgeSeconds; }}
    public boolean isStale(double maxAgeSeconds) {{ return !isFresh(maxAgeSeconds); }}
    public boolean hasUpdated() {{ if (!refreshed) readIntoFields(); return refreshed ? updated : (sequence > lastSequence); }}
    public long sequence() {{ ensureLoaded(); return sequence; }}
    public long timestampNs() {{ ensureLoaded(); return timestampNs; }}
    public double timestampSeconds() {{ ensureLoaded(); return timestampNs * 1e-9; }}
    public SignalStatus status() {{ ensureLoaded(); return status; }}
    public int valueType() {{ ensureLoaded(); return valueType; }}
}}
"#
    )
}

fn emit_imu_signal_java() -> String {
    format!(
        r#"// {GENERATED_BANNER}
package ca.pd.lib;

import ca.pd.lib.internal.PdlibNative;

/** Chainable per-signal handle for an IMU stream. */
public final class ImuSignal {{
    private final long handle;
    private final double[] doubles = new double[19];
    private final long[] longs = new long[3];
    private ImuSample cached;
    private long lastSequence = 0;
    private boolean updated = false;

    ImuSignal(long handle) {{
        this.handle = handle;
    }}

    public ImuSignal refresh() {{
        ImuSample next = readNow();
        this.updated = next.sequence > this.lastSequence;
        this.lastSequence = next.sequence;
        this.cached = next;
        return this;
    }}

    private ImuSample readNow() {{
        PdlibNative.imuSample(handle, doubles, longs);
        return new ImuSample(doubles, longs);
    }}

    private ImuSample active() {{ return cached != null ? cached : readNow(); }}

    public ImuSample get() {{ return active(); }}

    public ImuSample getOrThrow() {{
        ImuSample cur = active();
        if (cur.status == SignalStatus.DISCONNECTED) throw new SignalException(cur.status, "imu disconnected");
        if (cur.status == SignalStatus.NOT_AVAILABLE || cur.sequence == 0) throw new SignalException(SignalStatus.NOT_AVAILABLE, "imu missing");
        if (cur.status == SignalStatus.STALE) throw new SignalException(cur.status, "imu stale");
        return cur;
    }}

    public double ageSeconds() {{ return active().ageSeconds; }}
    public boolean isPresent() {{ return active().sequence > 0; }}
    public boolean isFresh(double maxAgeSeconds) {{ ImuSample c = active(); return c.status == SignalStatus.OK && c.ageSeconds <= maxAgeSeconds; }}
    public boolean hasUpdated() {{ return cached != null ? updated : (readNow().sequence > lastSequence); }}
    public long sequence() {{ return active().sequence; }}
}}
"#
    )
}

fn emit_scalar_signal_java() -> String {
    format!(
        r#"// {GENERATED_BANNER}
package ca.pd.lib;

import ca.pd.lib.internal.PdlibNative;

/** Chainable per-signal handle for a dynamic Lemnos sensor scalar field. */
public final class ScalarSignal {{
    private final long handle;
    private final String field;
    private final double[] vals = new double[2];
    private final long[] longs = new long[3];
    private double value = 0.0;
    private double ageSeconds = Double.POSITIVE_INFINITY;
    private long timestampNs = 0;
    private SignalStatus status = SignalStatus.NOT_AVAILABLE;
    private long sequence = 0;
    private long lastSequence = 0;
    private boolean updated = false;
    private boolean refreshed = false;

    ScalarSignal(long handle, String field) {{
        this.handle = handle;
        this.field = field;
    }}

    public ScalarSignal refresh() {{
        readNow();
        this.updated = this.sequence > this.lastSequence;
        this.lastSequence = this.sequence;
        this.refreshed = true;
        return this;
    }}

    private void readNow() {{
        PdlibNative.sensorScalar(handle, field, vals, longs);
        this.value = vals[0];
        this.ageSeconds = vals[1];
        this.timestampNs = longs[0];
        this.status = SignalStatus.fromCode((int) longs[1]);
        this.sequence = longs[2];
    }}

    private void ensureLoaded() {{ if (!refreshed) readNow(); }}

    public double get() {{ ensureLoaded(); return value; }}

    public double getOrThrow() {{
        ensureLoaded();
        if (status == SignalStatus.DISCONNECTED) throw new SignalException(status, field + " disconnected");
        if (status == SignalStatus.NOT_AVAILABLE || sequence == 0) throw new SignalException(SignalStatus.NOT_AVAILABLE, field + " missing");
        if (status == SignalStatus.STALE) throw new SignalException(status, field + " stale");
        return value;
    }}

    public double ageSeconds() {{ ensureLoaded(); return ageSeconds; }}
    public boolean isPresent() {{ ensureLoaded(); return sequence > 0; }}
    public boolean hasUpdated() {{ if (!refreshed) readNow(); return refreshed ? updated : (sequence > lastSequence); }}
    public long sequence() {{ ensureLoaded(); return sequence; }}
    public long timestampNs() {{ ensureLoaded(); return timestampNs; }}
    public SignalStatus status() {{ ensureLoaded(); return status; }}
}}
"#
    )
}

fn emit_pipeline_java() -> String {
    format!(
        r#"// {GENERATED_BANNER}
package ca.pd.lib;

import ca.pd.lib.internal.PdlibNative;

/** First-class handle to any named Daedalus pipeline on a target board. */
public final class Pipeline implements AutoCloseable {{
    private long handle;

    public Pipeline(String target, String pipelineName) {{
        this.handle = PdlibNative.pipelineNew(target, pipelineName);
    }}

    Pipeline(long handle) {{
        this.handle = handle;
    }}

    public PoseSignal pose() {{
        return new PoseSignal(handle, null, false);
    }}

    public PoseSignal poseOn(String port) {{
        return new PoseSignal(handle, port, false);
    }}

    public PortSignal output(String port) {{
        return new PortSignal(handle, port);
    }}

    public String portsJson() {{
        return PdlibNative.pipelinePortsJson(handle);
    }}

    public void setParamJson(String key, String valueJson) {{
        PdlibNative.pipelineSetParamJson(handle, key, valueJson);
    }}

    public void activate() {{
        PdlibNative.pipelineActivate(handle);
    }}

    @Override
    public void close() {{
        if (handle != 0) {{
            PdlibNative.pipelineFree(handle);
            handle = 0;
        }}
    }}
}}
"#
    )
}

fn emit_raze_java() -> String {
    format!(
        r#"// {GENERATED_BANNER}
package ca.pd.lib;

import ca.pd.lib.internal.PdlibNative;

/** HeliOS Raze / ESP32 vision camera handle. Construct directly with IP, hostname, board ID, or friendly name. */
public final class Raze implements AutoCloseable {{
    private long handle;

    public Raze(String target) {{
        this.handle = PdlibNative.razeNew(target);
    }}

    public Pipeline pipeline(String name) {{
        return new Pipeline(PdlibNative.razePipeline(handle, name));
    }}

    public PoseSignal robotPose() {{
        return new PoseSignal(handle, null, true);
    }}

    public boolean hasTag(int id) {{
        return PdlibNative.razeHasTag(handle, id);
    }}

    public void switchPipeline(String name) {{
        PdlibNative.razeSwitchPipeline(handle, name);
    }}

    public void setMount(double x, double y, double z, double qw, double qx, double qy, double qz) {{
        PdlibNative.razeSetMount(handle, x, y, z, qw, qx, qy, qz);
    }}

    public boolean isConnected() {{
        return PdlibNative.razeIsConnected(handle);
    }}

    @Override
    public void close() {{
        if (handle != 0) {{
            PdlibNative.razeFree(handle);
            handle = 0;
        }}
    }}
}}
"#
    )
}

fn emit_imu_java() -> String {
    format!(
        r#"// {GENERATED_BANNER}
package ca.pd.lib;

import ca.pd.lib.internal.PdlibNative;

public final class Imu implements AutoCloseable {{
    private long handle;

    public Imu(String target) {{
        this.handle = PdlibNative.imuNew(target);
    }}

    public ImuSignal sample() {{
        return new ImuSignal(handle);
    }}

    public void zeroYaw() {{
        PdlibNative.imuZeroYaw(handle);
    }}

    @Override
    public void close() {{
        if (handle != 0) {{
            PdlibNative.imuFree(handle);
            handle = 0;
        }}
    }}
}}
"#
    )
}

fn emit_led_java() -> String {
    format!(
        r#"// {GENERATED_BANNER}
package ca.pd.lib;

import ca.pd.lib.internal.PdlibNative;

public final class LedRing implements AutoCloseable {{
    private long handle;

    public LedRing(String target) {{
        this.handle = PdlibNative.ledNew(target);
    }}

    public void setSolid(int r, int g, int b) {{
        PdlibNative.ledSet(handle, 1, r, g, b, 0.0);
    }}

    public void setBreathe(int r, int g, int b, double periodSeconds) {{
        PdlibNative.ledSet(handle, 2, r, g, b, periodSeconds);
    }}

    public void setRainbow(double speedHz) {{
        PdlibNative.ledSet(handle, 4, 0, 0, 0, speedHz);
    }}

    public void off() {{
        PdlibNative.ledSet(handle, 0, 0, 0, 0, 0.0);
    }}

    @Override
    public void close() {{
        if (handle != 0) {{
            PdlibNative.ledFree(handle);
            handle = 0;
        }}
    }}
}}
"#
    )
}

fn emit_sensor_java() -> String {
    format!(
        r#"// {GENERATED_BANNER}
package ca.pd.lib;

import ca.pd.lib.internal.PdlibNative;

public final class Sensor implements AutoCloseable {{
    private long handle;

    public Sensor(String target) {{
        this.handle = PdlibNative.sensorNew(target);
    }}

    public ScalarSignal scalar(String field) {{
        return new ScalarSignal(handle, field);
    }}

    @Override
    public void close() {{
        if (handle != 0) {{
            PdlibNative.sensorFree(handle);
            handle = 0;
        }}
    }}
}}
"#
    )
}

fn emit_wpilib_geometry_java() -> String {
    format!(
        r#"// {GENERATED_BANNER}
// Pure value-type conversions ONLY — zero WPILib proxy or subsystem wrappers.
// Pass converted poses directly to WPILib's own SwerveDrivePoseEstimator.addVisionMeasurement(...).
package ca.pd.lib.wpilib;

import ca.pd.lib.Pose3d;

public final class PDGeometry {{
    private PDGeometry() {{}}

    public static edu.wpi.first.math.geometry.Rotation3d toRotation3d(Pose3d p) {{
        return new edu.wpi.first.math.geometry.Rotation3d(
            new edu.wpi.first.math.geometry.Quaternion(p.qw, p.qx, p.qy, p.qz)
        );
    }}

    public static edu.wpi.first.math.geometry.Pose3d toPose3d(Pose3d p) {{
        return new edu.wpi.first.math.geometry.Pose3d(p.x, p.y, p.z, toRotation3d(p));
    }}

    public static edu.wpi.first.math.geometry.Pose2d toPose2d(Pose3d p) {{
        return new edu.wpi.first.math.geometry.Pose2d(
            p.x, p.y, new edu.wpi.first.math.geometry.Rotation2d(p.yawRad())
        );
    }}
}}
"#
    )
}

fn emit_settings_gradle() -> String {
    format!(
        r#"// {GENERATED_BANNER}
rootProject.name = 'pdlib'
include ':pdlib-core'
include ':pdlib-wpilib'
"#
    )
}

fn emit_root_build_gradle() -> String {
    format!(
        r#"// {GENERATED_BANNER}
allprojects {{
    group = 'ca.pd.lib'
    version = findProperty('pdlibVersion') ?: '{PACKAGE_VERSION}'

    repositories {{
        mavenCentral()
        maven {{
            name = 'WPILib'
            url = uri('https://frcmaven.wpi.edu/artifactory/release/')
        }}
    }}
}}

subprojects {{
    plugins.withId('java') {{
        java {{
            sourceCompatibility = JavaVersion.VERSION_17
            targetCompatibility = JavaVersion.VERSION_17
        }}
        tasks.withType(JavaCompile).configureEach {{
            options.encoding = 'UTF-8'
            options.release = 17
        }}
    }}
}}
"#
    )
}

fn emit_core_build_gradle() -> String {
    format!(
        r#"// {GENERATED_BANNER}
// Pure Java PDLib core (ZERO WPILib dependencies).
// Bundles native libraries placed under src/main/resources/native/<platform>/libpdlib.so.
plugins {{
    id 'java-library'
}}

base {{
    archivesName = 'pdlib-core'
}}

jar {{
    archiveFileName = 'pdlib-core.jar'
    manifest {{
        attributes(
            'Implementation-Title': 'PDLib Core',
            'Implementation-Version': project.version
        )
    }}
}}
"#
    )
}

fn emit_wpilib_build_gradle() -> String {
    format!(
        r#"// {GENERATED_BANNER}
// Thin optional WPILib geometry conversions ONLY (PDGeometry.java).
// Zero WPILib proxy or subsystem wrappers.
plugins {{
    id 'java-library'
}}

def wpilibVersion = findProperty('wpilibVersion') ?: '2026.2.1'

base {{
    archivesName = 'pdlib-wpilib'
}}

dependencies {{
    api project(':pdlib-core')
    compileOnly "edu.wpi.first.wpimath:wpimath-java:${{wpilibVersion}}"
    compileOnly "edu.wpi.first.wpiunits:wpiunits-java:${{wpilibVersion}}"
    compileOnly "com.fasterxml.jackson.core:jackson-annotations:2.18.2"
}}

jar {{
    archiveFileName = 'pdlib-wpilib.jar'
    manifest {{
        attributes(
            'Implementation-Title': 'PDLib WPILib Geometry Conversions',
            'Implementation-Version': project.version
        )
    }}
}}
"#
    )
}

fn emit_vendordep(year: u32, platforms: &[&str]) -> String {
    let manifest = serde_json::json!({
        "fileName": format!("PDLib-{year}.json"),
        "name": "PDLib",
        "version": format!("{year}.{PACKAGE_VERSION}"),
        "frcYear": year.to_string(),
        "uuid": format!("8b7e4c10-2d4f-4a8e-9b1c-70d11b00{year}"),
        "mavenUrls": [
            "https://maven.prometheusdynamics.ca/releases"
        ],
        "jsonUrl": format!(
            "https://raw.githubusercontent.com/Prometheus-Dynamics/PDLib/refs/heads/next/vendordeps/PDLib-{year}.json"
        ),
        "javaDependencies": [
            {
                "groupId": "ca.pd.lib",
                "artifactId": "pdlib-core-java",
                "version": format!("{year}.{PACKAGE_VERSION}")
            },
            {
                "groupId": "ca.pd.lib",
                "artifactId": "pdlib-wpilib-java",
                "version": format!("{year}.{PACKAGE_VERSION}")
            }
        ],
        "jniDependencies": [
            {
                "groupId": "ca.pd.lib",
                "artifactId": "pdlib-native",
                "version": format!("{year}.{PACKAGE_VERSION}"),
                "skipInvalidPlatforms": true,
                "isJar": false,
                "validPlatforms": platforms
            }
        ],
        "cppDependencies": [
            {
                "groupId": "ca.pd.lib",
                "artifactId": "pdlib-cpp",
                "version": format!("{year}.{PACKAGE_VERSION}"),
                "libName": "pdlib",
                "headerClassifier": "headers",
                "sharedLibrary": true,
                "skipInvalidPlatforms": true,
                "binaryPlatforms": platforms
            }
        ]
    });
    let mut out = serde_json::to_string_pretty(&manifest).expect("valid vendordep json");
    out.push('\n');
    out
}
