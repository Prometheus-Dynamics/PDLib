// Standalone runnable offline unit test demonstrating PDLib deterministic simulation (`PDLib.useSimulated()`).
// Tests AprilTag detections, localization poses, custom Daedalus port outputs, IMU samples, and telemetry
// with zero real hardware or simulator process needed.

package frc.robot;

import ca.pd.lib.Imu;
import ca.pd.lib.ImuSignal;
import ca.pd.lib.PDLib;
import ca.pd.lib.Pipeline;
import ca.pd.lib.PortSignal;
import ca.pd.lib.Pose3d;
import ca.pd.lib.PoseEstimate;
import ca.pd.lib.PoseSignal;
import ca.pd.lib.Raze;
import ca.pd.lib.ScalarSignal;
import ca.pd.lib.Sensor;
import ca.pd.lib.TagDetection;
import java.util.List;

public final class OfflineUnitTestExample {
    private static void check(boolean cond, String msg) {
        if (!cond) {
            throw new AssertionError(msg);
        }
    }

    public static void main(String[] args) {
        PDLib.useSimulated();

        try (
            Raze front = new Raze("raze-front");
            Pipeline tagPipe = front.pipeline("apriltag-live");
            Pipeline mlPipe = front.pipeline("gamepiece-ml");
            Imu imu = new Imu("systemcore");
            Sensor power = new Sensor("lemnos.power")
        ) {
            long tsNs = 5_000_000_000L;

            // 1. Inject fiducial detections & robot localization pose
            PDLib.simInjectTags(
                "raze-front",
                "apriltag-live",
                List.of(
                    TagDetection.of(
                        4,
                        Pose3d.fromXyzYaw(2.20, 0.35, 0.40, 0.0),
                        Pose3d.fromXyzYaw(2.45, 0.35, 0.65, 0.0),
                        612.0,
                        388.0,
                        92.0,
                        0.02
                    )
                ),
                tsNs
            );
            PDLib.simInjectPose(
                "raze-front",
                "apriltag-live",
                Pose3d.fromXyzYaw(3.15, 5.40, 0.0, 0.18),
                tsNs,
                2,
                2.1,
                0.03
            );

            // 2. Inject custom pipeline output ports, IMU, and board telemetry
            PDLib.simInjectPortJson("raze-front", "gamepiece-ml", "detected", "true", tsNs);
            PDLib.simInjectPortJson("raze-front", "gamepiece-ml", "bearing_rad", "-0.12", tsNs);
            PDLib.simInjectImu("systemcore", 0.0, 0.0, 0.18, 200.0, tsNs);
            PDLib.simInjectScalar("lemnos.power", "bus_voltage", 12.6, tsNs);

            // 3. Verify vision subsystem logic
            List<TagDetection> visible = tagPipe.aprilTags();
            check(visible.size() == 1 && visible.get(0).id == 4, "expected tag 4");
            check(tagPipe.hasTag(4) && front.hasTag(4), "hasTag(4) should be true");

            PoseSignal poseSig = tagPipe.pose();
            check(poseSig.refresh().hasUpdated() && poseSig.isFresh(0.25), "expected fresh pose");
            PoseEstimate est = poseSig.getOrThrow();
            check(Math.abs(est.pose.x - 3.15) < 1e-9 && est.tagCount == 2, "pose mismatch");

            PortSignal detSig = mlPipe.output("detected");
            PortSignal bearSig = mlPipe.output("bearing_rad");
            check(detSig.refresh().asBooleanOrThrow(), "expected detected=true");
            check(Math.abs(bearSig.refresh().asDoubleOrThrow() + 0.12) < 1e-9, "bearing mismatch");

            ImuSignal imuSig = imu.sample();
            ScalarSignal busV = power.scalar("bus_voltage");
            check(Math.abs(imuSig.refresh().getOrThrow().yawRad - 0.18) < 1e-6, "imu mismatch");
            check(Math.abs(busV.refresh().getOrThrow() - 12.6) < 1e-9, "bus voltage mismatch");

            System.out.printf(
                "OfflineUnitTestExample OK (tag=%d dist=%.2fm yaw=%.3frad pose=(%.2f, %.2f))%n",
                visible.get(0).id,
                visible.get(0).distanceMeters(),
                visible.get(0).yawToTagRad(),
                est.pose.x,
                est.pose.y
            );
        }
    }
}
