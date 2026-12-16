// Java smoke test verifying pdlib-core JNI against real libpdlib.so:
// zero connect() ceremony, zero WPILib dependency, multiple pipelines,
// chainable .refresh(), ageSeconds()/hasUpdated()/sequence(), and fail-loud *OrThrow() reads.

import ca.pd.lib.*;

public final class SmokeTest {
    private static void check(boolean cond, String msg) {
        if (!cond) {
            throw new AssertionError("FAILED: " + msg);
        }
    }

    public static void main(String[] args) {
        PDLib.useSimulated();

        try (
            Raze front = new Raze("raze-front");
            Pipeline reef = front.pipeline("reef-loc");
            Pipeline algae = new Pipeline("172.31.209.217", "algae-detector");
            Imu imu = new Imu("systemcore");
            LedRing led = new LedRing("esp32-p4");
            Sensor power = new Sensor("lemnos.power")
        ) {
            PoseSignal reefPose = reef.pose();
            PortSignal algaeX = algae.output("centroid_x");
            ImuSignal imuSig = imu.sample();
            ScalarSignal busV = power.scalar("bus_voltage");

            // Checked fail-loud read before any sample arrives
            boolean threwMissing = false;
            try {
                algaeX.refresh().asDoubleOrThrow();
            } catch (SignalException ex) {
                threwMissing = (ex.status() == SignalStatus.NOT_AVAILABLE);
            }
            check(threwMissing, "expected SignalException(NOT_AVAILABLE) for missing port");
            check(!algaeX.isPresent(), "algaeX should not be present yet");

            // Inject samples
            PDLib.simInjectPose(
                "raze-front", "reef-loc", Pose3d.fromXyzYaw(5.1, 2.4, 0.0, 0.3), 3_000_000_000L, 2, 1.7, 0.02
            );
            PDLib.simInjectPortJson("172.31.209.217", "algae-detector", "centroid_x", "298.5", 3_000_000_000L);
            PDLib.simInjectPortJson("172.31.209.217", "algae-detector", "label", "\"coral\"", 3_000_000_000L);
            PDLib.simInjectImu("systemcore", 0.0, 0.0, 0.85, 200.0, 3_000_000_000L);
            PDLib.simInjectScalar("lemnos.power", "bus_voltage", 12.48, 3_000_000_000L);

            // Per-signal chainable .refresh() + hasUpdated() + sequence()
            double cx = algaeX.refresh().asDoubleOrThrow();
            check(Math.abs(cx - 298.5) < 1e-9, "algae_x mismatch");
            check(algaeX.hasUpdated(), "algaeX should report hasUpdated=true on first sample");
            check(algaeX.sequence() == 1L, "algaeX sequence should be 1");
            check(algaeX.isFresh(0.25), "algaeX should be fresh");
            check(algaeX.ageSeconds() < 1.0, "algaeX ageSeconds should be small");

            // Second refresh with no new frame -> hasUpdated() flips to false
            check(Math.abs(algaeX.refresh().asDoubleOrThrow() - 298.5) < 1e-9, "cached algae_x");
            check(!algaeX.hasUpdated(), "algaeX should report hasUpdated=false on duplicate tick");

            // Type mismatch fails loudly
            PortSignal label = algae.output("label");
            boolean threwType = false;
            try {
                label.refresh().asDoubleOrThrow();
            } catch (SignalException ex) {
                threwType = true;
            }
            check(threwType, "expected SignalException on string->double type mismatch");

            PoseEstimate est = reefPose.refresh().getOrThrow();
            check(Math.abs(est.pose.x - 5.1) < 1e-9, "reef pose x mismatch");
            check(est.tagCount == 2, "reef tag count mismatch");
            check(est.stdDevs.length == 6, "stdDevs length mismatch");
            check(reefPose.hasUpdated(), "reefPose hasUpdated");

            // Verify Eidos 6x6 covariance -> stdDevs[6] across JNI DirectByteBuffer
            PoseSignal fusedPose = reef.poseOn("fused_pose");
            PDLib.simInjectPortJson(
                "raze-front",
                "reef-loc",
                "fused_pose",
                "{\"valid\":true,\"translation\":[0.0,0.0,0.0],\"quat\":[1.0,0.0,0.0,0.0],"
                    + "\"inlier_tags\":2,\"covariance\":["
                    + "0.0004,0,0,0,0,0, 0,0.0009,0,0,0,0, 0,0,0.0016,0,0,0,"
                    + "0,0,0,0.01,0,0, 0,0,0,0,0.04,0, 0,0,0,0,0,0.09]}",
                3_100_000_000L
            );
            PoseEstimate fused = fusedPose.refresh().getOrThrow();
            check(fused.hasStdDevs(), "expected stdDevs from Eidos covariance");
            check(Math.abs(fused.stdDevs[0] - 0.10) < 1e-9, "stdDevs x mismatch");
            check(Math.abs(fused.stdDevs[5] - 0.04) < 1e-9, "stdDevs yaw mismatch");

            PDLib.simInjectTags(
                "raze-front",
                "reef-loc",
                java.util.List.of(
                    TagDetection.of(
                        7,
                        Pose3d.fromXyzYaw(1.80, -0.30, 0.25, 0.0),
                        Pose3d.fromXyzYaw(2.05, -0.30, 0.45, 0.0),
                        642.0,
                        395.0,
                        82.5,
                        0.03
                    )
                ),
                3_200_000_000L
            );
            var tags = reef.aprilTags();
            check(tags.size() == 1 && tags.get(0).id == 7, "expected AprilTag id 7");
            check(reef.hasTag(7) && front.hasTag(7), "expected hasTag(7) true");
            check(Math.abs(tags.get(0).distanceMeters() - Math.hypot(1.80, Math.hypot(-0.30, 0.25))) < 1e-9, "tag distance mismatch");

            ImuSample s = imuSig.refresh().getOrThrow();
            check(Math.abs(s.yawRad - 0.85) < 1e-6, "imu yaw mismatch");

            double volts = busV.refresh().getOrThrow();
            check(Math.abs(volts - 12.48) < 1e-9, "bus voltage mismatch");

            led.setSolid(0, 255, 0);
            led.playAnimation("target", "interrupt", 80, 500);
            check(led.animationsJson().contains("target"), "expected shipped target LED animation");
            led.release();
            reef.trigger("trigger.mapping.reset");

            try (SimCamera simCam = new SimCamera("127.0.0.1:9210")) {
                check(simCam.isConnected(), "SimCamera should report connected in sim mode");
                check(simCam.waitConnected(50), "SimCamera waitConnected should succeed");
                simCam.setRobotPose(Pose3d.fromXyzYaw(4.25, 2.10, 0.0, 0.25));
                simCam.setCameraPose(0.25, 0.0, 0.55, 1.0, 0.0, 0.0, 0.0);
                simCam.setSensorConfig(1280, 800, 60.0, 75.0, "pinhole", 1500.0, 2.0, "frc2026_rebuilt");
            }
            check(
                SimCamera.locateBundle("/nonexistent/pdlib-sim-bundle.simbundle") == null,
                "expected null for nonexistent explicit sim bundle path"
            );

            System.out.printf(
                "Java JNI smoke test OK (pose_x=%.2f, algae_x=%.1f, age=%.4fs, yaw=%.2frad, bus=%.2fV)%n",
                est.pose.x, cx, algaeX.ageSeconds(), s.yawRad, volts
            );
        }
    }
}
