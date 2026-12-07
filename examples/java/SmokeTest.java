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
            check(reefPose.hasUpdated(), "reefPose hasUpdated");

            ImuSample s = imuSig.refresh().getOrThrow();
            check(Math.abs(s.yawRad - 0.85) < 1e-6, "imu yaw mismatch");

            double volts = busV.refresh().getOrThrow();
            check(Math.abs(volts - 12.48) < 1e-9, "bus voltage mismatch");

            led.setSolid(0, 255, 0);

            System.out.printf(
                "Java JNI smoke test OK (pose_x=%.2f, algae_x=%.1f, age=%.4fs, yaw=%.2frad, bus=%.2fV)%n",
                est.pose.x, cx, algaeX.ageSeconds(), s.yawRad, volts
            );
        }
    }
}
