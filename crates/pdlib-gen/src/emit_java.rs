//! Emits Java `pdlib-core` (ZERO WPILib deps) with chainable per-signal `.refresh()`,
//! `ageSeconds()` / `hasUpdated()` / `sequence()` / `isFresh(maxAge)` / `*OrThrow()`
//! fail-loud reads, tiny pure value-type `pdlib-wpilib` geometry helpers (NO WPILib
//! proxy/wrapper classes), and the WPILib 2027 (SystemCore ARM64 + desktop) vendordep.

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
            rel_path: "bindings/java/pdlib-core/src/main/java/ca/pd/lib/TagDetection.java"
                .to_owned(),
            content: emit_tag_detection_java(),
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
            rel_path: "bindings/java/pdlib-core/src/main/java/ca/pd/lib/SimCamera.java".to_owned(),
            content: emit_sim_camera_java(),
        },
        GeneratedFile {
            rel_path: "bindings/java/pdlib-core/src/main/java/ca/pd/lib/ManagedSimCamera.java"
                .to_owned(),
            content: emit_managed_sim_camera_java(),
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
                &[
                    "linuxsystemcore",
                    "linuxarm64",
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
import java.nio.ByteBuffer;
import java.nio.ByteOrder;
import java.nio.charset.StandardCharsets;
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

    public static ByteBuffer encodeUtf8Direct(String s) {{
        byte[] bytes = s.getBytes(StandardCharsets.UTF_8);
        ByteBuffer buf = ByteBuffer.allocateDirect(bytes.length).order(ByteOrder.nativeOrder());
        buf.put(bytes);
        buf.flip();
        return buf;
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
    public static native int razePoseDirect(long handle, ByteBuffer outBuf);
    public static native double[] razeTags(long handle);
    public static native boolean razeHasTag(long handle, int tagId);
    public static native int razeSwitchPipeline(long handle, String name);
    public static native int razeSetMount(
        long handle, double x, double y, double z, double qw, double qx, double qy, double qz
    );
    public static native boolean razeIsConnected(long handle);

    public static native long pipelineNew(String target, String name);
    public static native void pipelineFree(long handle);
    public static native int pipelinePose(long handle, double[] outDoubles, long[] outLongs);
    public static native int pipelinePoseDirect(long handle, ByteBuffer outBuf);
    public static native int pipelinePoseOn(long handle, String port, double[] outDoubles, long[] outLongs);
    public static native int pipelinePoseOnDirect(long handle, ByteBuffer portUtf8, ByteBuffer outBuf);
    public static native double[] pipelineTags(long handle);
    public static native double[] pipelineTagsOn(long handle, String port);
    public static native boolean pipelineHasTag(long handle, int tagId);
    public static native String pipelineOutputJson(
        long handle, String port, double[] outDoubles, long[] outLongs
    );
    public static native String pipelineOutputDirect(
        long handle, ByteBuffer portUtf8, ByteBuffer outBuf
    );
    public static native String pipelinePortsJson(long handle);
    public static native int pipelineSetParamJson(long handle, String key, String valueJson);
    public static native int pipelineActivate(long handle);
    public static native int pipelineTriggerJson(long handle, String topic, String valueJson);

    public static native long imuNew(String target);
    public static native void imuFree(long handle);
    public static native int imuSample(long handle, double[] outDoubles, long[] outLongs);
    public static native int imuSampleDirect(long handle, ByteBuffer outBuf);
    public static native int imuZeroYaw(long handle);

    public static native long ledNew(String target);
    public static native void ledFree(long handle);
    public static native int ledSet(long handle, int mode, int r, int g, int b, double param);
    public static native int ledPlayAnimation(
        long handle, String animation, String mode, int priority, int durationMs
    );
    public static native int ledRelease(long handle);
    public static native String ledAnimationsJson(long handle);

    public static native long sensorNew(String target);
    public static native void sensorFree(long handle);
    public static native int sensorScalar(long handle, String field, double[] outVal, long[] outLongs);
    public static native int sensorScalarDirect(long handle, ByteBuffer fieldUtf8, ByteBuffer outBuf);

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
    public static native int simInjectTags(
        String target, String pipeline, double[] packedTags, long timestampNs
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

    public static native long simCameraNew(String target);
    public static native void simCameraFree(long handle);
    public static native int simCameraSetRobotPose(
        long handle, double x, double y, double z, double qw, double qx, double qy, double qz
    );
    public static native int simCameraSetCameraPose(
        long handle, double x, double y, double z, double qw, double qx, double qy, double qz
    );
    public static native int simCameraSetSensorConfig(
        long handle,
        int width,
        int height,
        double fps,
        double hfovDeg,
        String lensModel,
        double exposureUs,
        double gainDb,
        String scene
    );
    public static native boolean simCameraIsConnected(long handle);
    public static native boolean simCameraWaitConnected(long handle, int timeoutMs);

    public static native String simLocateBundle(String explicitPath);
    public static native String simDownloadReleaseBundle(String version, String destDir);
    public static native long simLaunch(
        String name,
        String bundlePath,
        String scene,
        int width,
        int height,
        double fps,
        double hfovDeg,
        String lensModel,
        int readyTimeoutMs
    );
    public static native void simManagedFree(long handle);
    public static native int simManagedStop(long handle);
    public static native long simManagedCamera(long handle);
    public static native long simManagedRaze(long handle);
    public static native String simManagedOrionAddr(long handle);
    public static native String simManagedHttpUrl(long handle);
    public static native String simManagedSimUrl(long handle);
}}
"#
    )
}

fn emit_pdlib_java() -> String {
    format!(
        r#"// {GENERATED_BANNER}
package ca.pd.lib;

import ca.pd.lib.internal.PdlibNative;
import java.util.List;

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

    public static void simInjectTags(
        String target, String pipeline, List<TagDetection> tags, long timestampNs
    ) {{
        PdlibNative.simInjectTags(target, pipeline, TagDetection.pack(tags), timestampNs);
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

    private static final SignalStatus[] BY_CODE = values();

    public final int code;

    SignalStatus(int code) {{
        this.code = code;
    }}

    public static SignalStatus fromCode(int code) {{
        if (code >= 0 && code < BY_CODE.length) {{
            return BY_CODE[code];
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
    private static final double[] ZERO_STD_DEVS = new double[] {{0.0, 0.0, 0.0, 0.0, 0.0, 0.0}};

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
    /** Standard deviations [x, y, z, roll, pitch, yaw] in SI (m, rad), from std_devs or Eidos 6x6 covariance. */
    public final double[] stdDevs;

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
        this(
            pose,
            timestampNs,
            ageSeconds,
            sequence,
            latencyS,
            tagCount,
            avgTagDistM,
            avgTagArea,
            ambiguity,
            status,
            ZERO_STD_DEVS
        );
    }}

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
        SignalStatus status,
        double[] stdDevs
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
        this.stdDevs = (stdDevs != null && stdDevs.length == 6) ? stdDevs : ZERO_STD_DEVS;
    }}

    public double timestampSeconds() {{
        return timestampNs * 1e-9;
    }}

    public boolean isFresh() {{
        return status == SignalStatus.OK;
    }}

    public boolean hasStdDevs() {{
        for (double v : stdDevs) {{
            if (v > 0.0 && Double.isFinite(v)) {{
                return true;
            }}
        }}
        return false;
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
            SignalStatus.fromCode((int) l[2]),
            new double[] {{d[11], d[12], d[13], d[14], d[15], d[16]}}
        );
    }}

    static PoseEstimate fromDirect(java.nio.ByteBuffer b, PoseEstimate prev) {{
        long seq = b.getLong(168);
        double age = b.getDouble(136);
        SignalStatus st = SignalStatus.fromCode((int) b.getLong(160));
        if (prev != null && prev.sequence == seq && seq > 0) {{
            return new PoseEstimate(
                prev.pose,
                prev.timestampNs,
                age,
                seq,
                prev.latencyS,
                prev.tagCount,
                prev.avgTagDistM,
                prev.avgTagArea,
                prev.ambiguity,
                st,
                prev.stdDevs
            );
        }}
        return new PoseEstimate(
            new Pose3d(
                b.getDouble(0), b.getDouble(8), b.getDouble(16),
                b.getDouble(24), b.getDouble(32), b.getDouble(40), b.getDouble(48)
            ),
            b.getLong(144),
            age,
            seq,
            b.getDouble(56),
            (int) b.getLong(152),
            b.getDouble(64),
            b.getDouble(72),
            b.getDouble(80),
            st,
            new double[] {{
                b.getDouble(88), b.getDouble(96), b.getDouble(104),
                b.getDouble(112), b.getDouble(120), b.getDouble(128)
            }}
        );
    }}
}}
"#
    )
}

fn emit_tag_detection_java() -> String {
    format!(
        r#"// {GENERATED_BANNER}
package ca.pd.lib;

import java.util.ArrayList;
import java.util.Collections;
import java.util.List;

/** Single AprilTag fiducial detection (corners in pixels; cameraToTag / robotToTag in SI + FLU). */
public final class TagDetection {{
    private static final int PACKED_STRIDE = 28;

    public final int id;
    public final int hamming;
    public final boolean hasPose;
    public final double decisionMargin;
    public final double ambiguity;
    public final double centerX;
    public final double centerY;
    public final double[] cornersX;
    public final double[] cornersY;
    public final Pose3d cameraToTag;
    public final Pose3d robotToTag;

    public TagDetection(
        int id,
        int hamming,
        boolean hasPose,
        double decisionMargin,
        double ambiguity,
        double centerX,
        double centerY,
        double[] cornersX,
        double[] cornersY,
        Pose3d cameraToTag,
        Pose3d robotToTag
    ) {{
        this.id = id;
        this.hamming = hamming;
        this.hasPose = hasPose;
        this.decisionMargin = decisionMargin;
        this.ambiguity = ambiguity;
        this.centerX = centerX;
        this.centerY = centerY;
        this.cornersX = (cornersX != null && cornersX.length == 4) ? cornersX.clone() : new double[4];
        this.cornersY = (cornersY != null && cornersY.length == 4) ? cornersY.clone() : new double[4];
        this.cameraToTag = cameraToTag != null ? cameraToTag : new Pose3d(0.0, 0.0, 0.0, 1.0, 0.0, 0.0, 0.0);
        this.robotToTag = robotToTag != null ? robotToTag : new Pose3d(0.0, 0.0, 0.0, 1.0, 0.0, 0.0, 0.0);
    }}

    public static TagDetection of(
        int id,
        Pose3d cameraToTag,
        Pose3d robotToTag,
        double centerX,
        double centerY,
        double decisionMargin,
        double ambiguity
    ) {{
        return new TagDetection(
            id,
            0,
            true,
            decisionMargin,
            ambiguity,
            centerX,
            centerY,
            new double[4],
            new double[4],
            cameraToTag,
            robotToTag
        );
    }}

    /** Planar or 3D range from the camera optical origin to the tag center in meters. */
    public double distanceMeters() {{
        return Math.hypot(cameraToTag.x, Math.hypot(cameraToTag.y, cameraToTag.z));
    }}

    /** Horizontal bearing from camera forward (+X) toward left (+Y) in radians. */
    public double yawToTagRad() {{
        return Math.atan2(cameraToTag.y, cameraToTag.x);
    }}

    /** Elevation angle from camera forward (+X) toward up (+Z) in radians. */
    public double pitchToTagRad() {{
        return Math.atan2(cameraToTag.z, Math.hypot(cameraToTag.x, cameraToTag.y));
    }}

    static List<TagDetection> unpack(double[] packed) {{
        if (packed == null || packed.length < PACKED_STRIDE) {{
            return Collections.emptyList();
        }}
        int count = packed.length / PACKED_STRIDE;
        List<TagDetection> out = new ArrayList<>(count);
        for (int i = 0; i < count; i++) {{
            int o = i * PACKED_STRIDE;
            Pose3d cam = new Pose3d(
                packed[o], packed[o + 1], packed[o + 2],
                packed[o + 3], packed[o + 4], packed[o + 5], packed[o + 6]
            );
            Pose3d rob = new Pose3d(
                packed[o + 7], packed[o + 8], packed[o + 9],
                packed[o + 10], packed[o + 11], packed[o + 12], packed[o + 13]
            );
            double[] cx = new double[] {{packed[o + 16], packed[o + 18], packed[o + 20], packed[o + 22]}};
            double[] cy = new double[] {{packed[o + 17], packed[o + 19], packed[o + 21], packed[o + 23]}};
            int flags = (int) Math.round(packed[o + 27]);
            out.add(new TagDetection(
                (int) Math.round(packed[o + 26]),
                flags & 0xff,
                (flags & 256) != 0,
                packed[o + 24],
                packed[o + 25],
                packed[o + 14],
                packed[o + 15],
                cx,
                cy,
                cam,
                rob
            ));
        }}
        return Collections.unmodifiableList(out);
    }}

    static double[] pack(List<TagDetection> tags) {{
        if (tags == null || tags.isEmpty()) {{
            return new double[0];
        }}
        double[] out = new double[tags.size() * PACKED_STRIDE];
        for (int i = 0; i < tags.size(); i++) {{
            TagDetection t = tags.get(i);
            int o = i * PACKED_STRIDE;
            out[o] = t.cameraToTag.x;
            out[o + 1] = t.cameraToTag.y;
            out[o + 2] = t.cameraToTag.z;
            out[o + 3] = t.cameraToTag.qw;
            out[o + 4] = t.cameraToTag.qx;
            out[o + 5] = t.cameraToTag.qy;
            out[o + 6] = t.cameraToTag.qz;
            out[o + 7] = t.robotToTag.x;
            out[o + 8] = t.robotToTag.y;
            out[o + 9] = t.robotToTag.z;
            out[o + 10] = t.robotToTag.qw;
            out[o + 11] = t.robotToTag.qx;
            out[o + 12] = t.robotToTag.qy;
            out[o + 13] = t.robotToTag.qz;
            out[o + 14] = t.centerX;
            out[o + 15] = t.centerY;
            out[o + 16] = t.cornersX[0];
            out[o + 17] = t.cornersY[0];
            out[o + 18] = t.cornersX[1];
            out[o + 19] = t.cornersY[1];
            out[o + 20] = t.cornersX[2];
            out[o + 21] = t.cornersY[2];
            out[o + 22] = t.cornersX[3];
            out[o + 23] = t.cornersY[3];
            out[o + 24] = t.decisionMargin;
            out[o + 25] = t.ambiguity;
            out[o + 26] = t.id;
            out[o + 27] = (t.hamming & 0xff) | (t.hasPose ? 256 : 0);
        }}
        return out;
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

    static ImuSample fromDirect(java.nio.ByteBuffer b) {{
        return new ImuSample(
            b.getDouble(0), b.getDouble(8), b.getDouble(16), b.getDouble(24),
            b.getDouble(32), b.getDouble(40), b.getDouble(48),
            b.getDouble(56), b.getDouble(64), b.getDouble(72),
            b.getDouble(80), b.getDouble(88), b.getDouble(96),
            b.getDouble(104), b.getDouble(112), b.getDouble(120),
            b.getDouble(128), b.getDouble(136), b.getDouble(144),
            b.getLong(152),
            SignalStatus.fromCode((int) b.getLong(160)),
            b.getLong(168)
        );
    }}

    private ImuSample(
        double qw, double qx, double qy, double qz,
        double rollRad, double pitchRad, double yawRad,
        double accelX, double accelY, double accelZ,
        double gyroX, double gyroY, double gyroZ,
        double magX, double magY, double magZ,
        double temperatureC, double rateHz, double ageSeconds,
        long timestampNs, SignalStatus status, long sequence
    ) {{
        this.qw = qw; this.qx = qx; this.qy = qy; this.qz = qz;
        this.rollRad = rollRad; this.pitchRad = pitchRad; this.yawRad = yawRad;
        this.accelX = accelX; this.accelY = accelY; this.accelZ = accelZ;
        this.gyroX = gyroX; this.gyroY = gyroY; this.gyroZ = gyroZ;
        this.magX = magX; this.magY = magY; this.magZ = magZ;
        this.temperatureC = temperatureC; this.rateHz = rateHz; this.ageSeconds = ageSeconds;
        this.timestampNs = timestampNs; this.status = status; this.sequence = sequence;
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
import java.nio.ByteBuffer;
import java.nio.ByteOrder;

/** Chainable per-signal handle for a pipeline's pose output. */
public final class PoseSignal {{
    private final long handle;
    private final ByteBuffer portUtf8;
    private final boolean isRaze;
    private final ByteBuffer directBuf = ByteBuffer.allocateDirect((18 + 4) * 8).order(ByteOrder.nativeOrder());
    private PoseEstimate cached;
    private long lastSequence = 0;
    private boolean updated = false;

    PoseSignal(long handle, String port, boolean isRaze) {{
        this.handle = handle;
        this.portUtf8 = (port != null && !port.isEmpty()) ? PdlibNative.encodeUtf8Direct(port) : null;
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
            PdlibNative.razePoseDirect(handle, directBuf);
        }} else if (portUtf8 == null) {{
            PdlibNative.pipelinePoseDirect(handle, directBuf);
        }} else {{
            PdlibNative.pipelinePoseOnDirect(handle, portUtf8, directBuf);
        }}
        return PoseEstimate.fromDirect(directBuf, cached);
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
import java.nio.ByteBuffer;
import java.nio.ByteOrder;
import java.util.OptionalDouble;

/** Chainable per-signal handle for any custom Daedalus output port. */
public final class PortSignal {{
    private static final int VAL_NULL = 0;
    private static final int VAL_BOOL = 1;
    private static final int VAL_INT = 2;
    private static final int VAL_FLOAT = 3;

    private final long pipelineHandle;
    private final String port;
    private final ByteBuffer portUtf8;
    private final ByteBuffer directBuf = ByteBuffer.allocateDirect(64).order(ByteOrder.nativeOrder());

    private int valueType = 0;
    private SignalStatus status = SignalStatus.NOT_AVAILABLE;
    private long timestampNs = 0;
    private double ageSeconds = Double.POSITIVE_INFINITY;
    private long sequence = 0;
    private double floatVal = 0.0;
    private long intVal = 0;
    private boolean boolVal = false;
    private String json = null;

    private long lastSequence = 0;
    private boolean updated = false;
    private boolean refreshed = false;

    PortSignal(long pipelineHandle, String port) {{
        this.pipelineHandle = pipelineHandle;
        this.port = port;
        this.portUtf8 = PdlibNative.encodeUtf8Direct(port);
    }}

    public PortSignal refresh() {{
        readIntoFields();
        this.updated = this.sequence > this.lastSequence;
        this.lastSequence = this.sequence;
        this.refreshed = true;
        return this;
    }}

    private void readIntoFields() {{
        String raw = PdlibNative.pipelineOutputDirect(pipelineHandle, portUtf8, directBuf);
        this.ageSeconds = directBuf.getDouble(0);
        this.floatVal = directBuf.getDouble(8);
        this.valueType = (int) directBuf.getLong(16);
        this.status = SignalStatus.fromCode((int) directBuf.getLong(24));
        this.timestampNs = directBuf.getLong(32);
        this.sequence = directBuf.getLong(40);
        this.intVal = directBuf.getLong(48);
        this.boolVal = directBuf.getLong(56) != 0;
        this.json = raw;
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
        if (valueType == VAL_FLOAT || valueType == VAL_INT) {{
            return OptionalDouble.of(floatVal);
        }}
        if (valueType == VAL_NULL || valueType == VAL_BOOL) {{
            return OptionalDouble.empty();
        }}
        if (json == null) return OptionalDouble.empty();
        try {{
            return OptionalDouble.of(Double.parseDouble(json.trim()));
        }} catch (NumberFormatException e) {{
            return OptionalDouble.empty();
        }}
    }}

    public double asDouble(double fallback) {{
        ensureLoaded();
        if (sequence == 0) return fallback;
        if (valueType == VAL_FLOAT || valueType == VAL_INT) {{
            return floatVal;
        }}
        return asDouble().orElse(fallback);
    }}

    public double asDoubleOrThrow() {{ return asDoubleOrThrow(-1.0); }}

    public double asDoubleOrThrow(double maxAgeSeconds) {{
        requireFresh(maxAgeSeconds);
        if (valueType == VAL_FLOAT || valueType == VAL_INT) {{
            return floatVal;
        }}
        if (json != null) {{
            try {{
                return Double.parseDouble(json.trim());
            }} catch (NumberFormatException ignored) {{
            }}
        }}
        throw new SignalException(status, "port '" + port + "' type mismatch: expected double, got " + asJson());
    }}

    public long asLongOrThrow() {{
        requireFresh(-1.0);
        if (valueType == VAL_INT) {{
            return intVal;
        }}
        if (json != null) {{
            try {{
                return Long.parseLong(json.trim());
            }} catch (NumberFormatException ignored) {{
            }}
        }}
        throw new SignalException(status, "port '" + port + "' type mismatch: expected long, got " + asJson());
    }}

    public boolean asBooleanOrThrow() {{
        requireFresh(-1.0);
        if (valueType == VAL_BOOL) {{
            return boolVal;
        }}
        if (json != null) {{
            String t = json.trim();
            if ("true".equalsIgnoreCase(t)) return true;
            if ("false".equalsIgnoreCase(t)) return false;
        }}
        throw new SignalException(status, "port '" + port + "' type mismatch: expected boolean, got " + asJson());
    }}

    public String asJson() {{
        ensureLoaded();
        if (json != null) {{
            return json;
        }}
        switch (valueType) {{
            case VAL_BOOL:
                return boolVal ? "true" : "false";
            case VAL_INT:
                return Long.toString(intVal);
            case VAL_FLOAT:
                return Double.toString(floatVal);
            default:
                return "null";
        }}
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
import java.nio.ByteBuffer;
import java.nio.ByteOrder;

/** Chainable per-signal handle for an IMU stream. */
public final class ImuSignal {{
    private final long handle;
    private final ByteBuffer directBuf = ByteBuffer.allocateDirect((19 + 3) * 8).order(ByteOrder.nativeOrder());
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
        PdlibNative.imuSampleDirect(handle, directBuf);
        return ImuSample.fromDirect(directBuf);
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
import java.nio.ByteBuffer;
import java.nio.ByteOrder;

/** Chainable per-signal handle for a dynamic Lemnos sensor scalar field. */
public final class ScalarSignal {{
    private final long handle;
    private final String field;
    private final ByteBuffer fieldUtf8;
    private final ByteBuffer directBuf = ByteBuffer.allocateDirect((2 + 3) * 8).order(ByteOrder.nativeOrder());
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
        this.fieldUtf8 = PdlibNative.encodeUtf8Direct(field);
    }}

    public ScalarSignal refresh() {{
        readNow();
        this.updated = this.sequence > this.lastSequence;
        this.lastSequence = this.sequence;
        this.refreshed = true;
        return this;
    }}

    private void readNow() {{
        PdlibNative.sensorScalarDirect(handle, fieldUtf8, directBuf);
        this.value = directBuf.getDouble(0);
        this.ageSeconds = directBuf.getDouble(8);
        this.timestampNs = directBuf.getLong(16);
        this.status = SignalStatus.fromCode((int) directBuf.getLong(24));
        this.sequence = directBuf.getLong(32);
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
import java.util.List;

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

    public List<TagDetection> aprilTags() {{
        return TagDetection.unpack(PdlibNative.pipelineTags(handle));
    }}

    public List<TagDetection> aprilTagsOn(String port) {{
        return TagDetection.unpack(PdlibNative.pipelineTagsOn(handle, port));
    }}

    public boolean hasTag(int id) {{
        return PdlibNative.pipelineHasTag(handle, id);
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

    public void trigger(String topic) {{
        PdlibNative.pipelineTriggerJson(handle, topic, "true");
    }}

    public void triggerJson(String topic, String valueJson) {{
        PdlibNative.pipelineTriggerJson(handle, topic, valueJson);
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
import java.util.List;

/** HeliOS Raze / ESP32 vision camera handle. Construct directly with IP, hostname, board ID, or friendly name. */
public final class Raze implements AutoCloseable {{
    private long handle;

    public Raze(String target) {{
        this.handle = PdlibNative.razeNew(target);
    }}

    Raze(long handle) {{
        this.handle = handle;
    }}

    public Pipeline pipeline(String name) {{
        return new Pipeline(PdlibNative.razePipeline(handle, name));
    }}

    public PoseSignal robotPose() {{
        return new PoseSignal(handle, null, true);
    }}

    public List<TagDetection> aprilTags() {{
        return TagDetection.unpack(PdlibNative.razeTags(handle));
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

    public void setChase(int r, int g, int b, double speedHz) {{
        PdlibNative.ledSet(handle, 3, r, g, b, speedHz);
    }}

    public void setBlink(int r, int g, int b, double periodSeconds) {{
        PdlibNative.ledSet(handle, 5, r, g, b, periodSeconds);
    }}

    public void playAnimation(String animation, String mode, int priority, int durationMs) {{
        PdlibNative.ledPlayAnimation(handle, animation, mode, priority, durationMs);
    }}

    public void playAnimation(String animation) {{
        PdlibNative.ledPlayAnimation(handle, animation, "queue", 50, 0);
    }}

    public void release() {{
        PdlibNative.ledRelease(handle);
    }}

    public String animationsJson() {{
        return PdlibNative.ledAnimationsJson(handle);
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

fn emit_sim_camera_java() -> String {
    format!(
        r#"// {GENERATED_BANNER}
package ca.pd.lib;

import ca.pd.lib.internal.PdlibNative;

/**
 * Live simulated camera bridge for driving a real local {{@code helios-sim}} Orion device
 * (e.g. {{@code "127.0.0.1:9210"}} or {{@code "sim-cam-1"}}) from WPILib / desktop simulation.
 */
public final class SimCamera implements AutoCloseable {{
    private final String target;
    private long handle;

    public SimCamera(String target) {{
        this.target = target;
        this.handle = PdlibNative.simCameraNew(target);
    }}

    SimCamera(String target, long handle) {{
        this.target = target;
        this.handle = handle;
    }}

    /** Launch a managed local {{@code helios-sim}} process using default options and automatic bundle discovery. */
    public static ManagedSimCamera launch(String name) {{
        return ManagedSimCamera.launch(name, null, "frc2026", 1280, 800, 60.0, 75.0, "pinhole", 15000);
    }}

    /** Launch a managed local {{@code helios-sim}} process from an explicit or auto-discovered {{@code .simbundle}}. */
    public static ManagedSimCamera launch(
        String name,
        String bundlePath,
        String scene,
        int width,
        int height,
        double fps,
        double hfovDeg,
        String lensModel,
        int readyTimeoutMs
    ) {{
        return ManagedSimCamera.launch(
            name, bundlePath, scene, width, height, fps, hfovDeg, lensModel, readyTimeoutMs
        );
    }}

    /** Locate a {{@code helios-sim}} runtime directory or signed {{@code .simbundle}} archive. */
    public static String locateBundle(String explicitPath) {{
        return PdlibNative.simLocateBundle(explicitPath);
    }}

    /** Download and verify a standalone {{@code helios-sim}} release bundle. */
    public static String downloadReleaseBundle(String version, String destDir) {{
        return PdlibNative.simDownloadReleaseBundle(version, destDir);
    }}

    public Raze raze() {{
        return new Raze(target);
    }}

    public void setRobotPose(double x, double y, double z, double qw, double qx, double qy, double qz) {{
        PdlibNative.simCameraSetRobotPose(handle, x, y, z, qw, qx, qy, qz);
    }}

    public void setRobotPose(Pose3d pose) {{
        setRobotPose(pose.x, pose.y, pose.z, pose.qw, pose.qx, pose.qy, pose.qz);
    }}

    public void setCameraPose(double x, double y, double z, double qw, double qx, double qy, double qz) {{
        PdlibNative.simCameraSetCameraPose(handle, x, y, z, qw, qx, qy, qz);
    }}

    public void setCameraPose(Pose3d pose) {{
        setCameraPose(pose.x, pose.y, pose.z, pose.qw, pose.qx, pose.qy, pose.qz);
    }}

    public void setSensorConfig(
        int width,
        int height,
        double fps,
        double hfovDeg,
        String lensModel,
        double exposureUs,
        double gainDb,
        String scene
    ) {{
        PdlibNative.simCameraSetSensorConfig(
            handle, width, height, fps, hfovDeg, lensModel, exposureUs, gainDb, scene
        );
    }}

    public boolean isConnected() {{
        return PdlibNative.simCameraIsConnected(handle);
    }}

    public boolean waitConnected(int timeoutMs) {{
        return PdlibNative.simCameraWaitConnected(handle, timeoutMs);
    }}

    @Override
    public void close() {{
        if (handle != 0) {{
            PdlibNative.simCameraFree(handle);
            handle = 0;
        }}
    }}
}}
"#
    )
}

fn emit_managed_sim_camera_java() -> String {
    format!(
        r#"// {GENERATED_BANNER}
package ca.pd.lib;

import ca.pd.lib.internal.PdlibNative;

/**
 * Managed local {{@code helios-sim}} child process launched from a signed {{@code .simbundle}}
 * or WPILib vendordep extraction directory. Cleanly terminates the child process on {{@link #close()}}.
 */
public final class ManagedSimCamera implements AutoCloseable {{
    private long handle;

    private ManagedSimCamera(long handle) {{
        this.handle = handle;
    }}

    public static ManagedSimCamera launch(
        String name,
        String bundlePath,
        String scene,
        int width,
        int height,
        double fps,
        double hfovDeg,
        String lensModel,
        int readyTimeoutMs
    ) {{
        long h = PdlibNative.simLaunch(
            name, bundlePath, scene, width, height, fps, hfovDeg, lensModel, readyTimeoutMs
        );
        if (h == 0) {{
            throw new IllegalStateException("Failed to launch managed helios-sim instance '" + name + "'");
        }}
        return new ManagedSimCamera(h);
    }}

    public String orionAddr() {{
        return PdlibNative.simManagedOrionAddr(handle);
    }}

    public String httpUrl() {{
        return PdlibNative.simManagedHttpUrl(handle);
    }}

    public String simUrl() {{
        return PdlibNative.simManagedSimUrl(handle);
    }}

    public SimCamera camera() {{
        return new SimCamera(orionAddr(), PdlibNative.simManagedCamera(handle));
    }}

    public Raze raze() {{
        return new Raze(PdlibNative.simManagedRaze(handle));
    }}

    public void stop() {{
        if (handle != 0) {{
            PdlibNative.simManagedStop(handle);
        }}
    }}

    @Override
    public void close() {{
        if (handle != 0) {{
            PdlibNative.simManagedFree(handle);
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
// Pass converted poses directly to WPILib's own SwerveDrivePoseEstimator.addVisionMeasurement(...)
// or SimCamera.setRobotPose(PDGeometry.fromPose2d(drivetrainSim.getPose())).
package ca.pd.lib.wpilib;

import ca.pd.lib.Pose3d;

public final class PDGeometry {{
    private PDGeometry() {{}}

    public static org.wpilib.math.geometry.Rotation3d toRotation3d(Pose3d p) {{
        return new org.wpilib.math.geometry.Rotation3d(
            new org.wpilib.math.geometry.Quaternion(p.qw, p.qx, p.qy, p.qz)
        );
    }}

    public static org.wpilib.math.geometry.Pose3d toPose3d(Pose3d p) {{
        return new org.wpilib.math.geometry.Pose3d(p.x, p.y, p.z, toRotation3d(p));
    }}

    public static org.wpilib.math.geometry.Pose2d toPose2d(Pose3d p) {{
        return new org.wpilib.math.geometry.Pose2d(
            p.x, p.y, new org.wpilib.math.geometry.Rotation2d(p.yawRad())
        );
    }}

    public static Pose3d fromPose3d(org.wpilib.math.geometry.Pose3d p) {{
        org.wpilib.math.geometry.Quaternion q = p.getRotation().getQuaternion();
        return new Pose3d(p.getX(), p.getY(), p.getZ(), q.getW(), q.getX(), q.getY(), q.getZ());
    }}

    public static Pose3d fromPose2d(org.wpilib.math.geometry.Pose2d p) {{
        return fromPose3d(new org.wpilib.math.geometry.Pose3d(p));
    }}

    public static Pose3d fromTransform3d(org.wpilib.math.geometry.Transform3d t) {{
        org.wpilib.math.geometry.Quaternion q = t.getRotation().getQuaternion();
        return new Pose3d(t.getX(), t.getY(), t.getZ(), q.getW(), q.getX(), q.getY(), q.getZ());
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
        maven {{
            name = 'WPILibDev'
            url = uri('https://frcmaven.wpi.edu/artifactory/development/')
        }}
        maven {{
            name = 'WPILib'
            url = uri('https://frcmaven.wpi.edu/artifactory/release/')
        }}
        mavenCentral {{
            content {{
                excludeGroupByRegex 'org\\.wpilib(\\..*)?'
                excludeGroupByRegex 'edu\\.wpi(\\..*)?'
            }}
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

java {{
    sourceCompatibility = JavaVersion.VERSION_17
    targetCompatibility = JavaVersion.VERSION_17
}}

tasks.withType(JavaCompile).configureEach {{
    options.encoding = 'UTF-8'
    options.release = 17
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
// Thin optional WPILib 2027 geometry conversions ONLY (PDGeometry.java).
// Zero WPILib proxy or subsystem wrappers.
plugins {{
    id 'java-library'
}}

def wpilibVersion = findProperty('wpilibVersion') ?: '2027.0.0-alpha-8'

java {{
    sourceCompatibility = JavaVersion.VERSION_25
    targetCompatibility = JavaVersion.VERSION_25
}}

tasks.withType(JavaCompile).configureEach {{
    options.encoding = 'UTF-8'
    options.release = 25
}}

base {{
    archivesName = 'pdlib-wpilib'
}}

dependencies {{
    api project(':pdlib-core')
    compileOnly "org.wpilib.wpimath:wpimath-java:${{wpilibVersion}}"
    compileOnly "org.wpilib.wpiunits:wpiunits-java:${{wpilibVersion}}"
    compileOnly "org.wpilib.wpiutil:wpiutil-java:${{wpilibVersion}}"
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
    let prefix = format!("{year}.");
    let pkg_ver = if PACKAGE_VERSION.starts_with(&prefix) {
        PACKAGE_VERSION.to_owned()
    } else {
        format!("{year}.{PACKAGE_VERSION}")
    };
    let manifest = serde_json::json!({
        "fileName": format!("PDLib-{year}.json"),
        "name": "PDLib",
        "version": pkg_ver.clone(),
        "frcYear": year.to_string(),
        "wpilibYear": "2027_alpha7",
        "uuid": format!("8b7e4c10-2d4f-4a8e-9b1c-70d11b00{year}"),
        "mavenUrls": [
            "https://maven.prometheus-dynamics.ca/Prometheus-Dynamics/PDLib"
        ],
        "jsonUrl": format!(
            "https://raw.githubusercontent.com/Prometheus-Dynamics/PDLib/refs/heads/main/vendordeps/PDLib-{year}.json"
        ),
        "javaDependencies": [
            {
                "groupId": "ca.pd.lib",
                "artifactId": "pdlib-core-java",
                "version": pkg_ver.clone()
            },
            {
                "groupId": "ca.pd.lib",
                "artifactId": "pdlib-wpilib-java",
                "version": pkg_ver.clone()
            }
        ],
        "jniDependencies": [
            {
                "groupId": "ca.pd.lib",
                "artifactId": "pdlib-native",
                "version": pkg_ver.clone(),
                "skipInvalidPlatforms": true,
                "isJar": false,
                "validPlatforms": platforms
            }
        ],
        "cppDependencies": [
            {
                "groupId": "ca.pd.lib",
                "artifactId": "pdlib-cpp",
                "version": pkg_ver,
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
