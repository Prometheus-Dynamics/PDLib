// Complete FRC SystemCore Java example using PDLib + WPILib directly.
// - Zero connect() ceremony: lazy Orion runtime auto-connects over /run/orion/orion.sock on SystemCore.
// - Zero WPILib proxy/wrapper: pass PDGeometry.toPose2d(est.pose) directly to SwerveDrivePoseEstimator.
// - Custom "algae-detector" Daedalus pipeline using per-signal chainable .refresh().asDoubleOrThrow() & hasUpdated().

package frc.robot;

import ca.pd.lib.Imu;
import ca.pd.lib.ImuSignal;
import ca.pd.lib.Pipeline;
import ca.pd.lib.PortSignal;
import ca.pd.lib.PoseEstimate;
import ca.pd.lib.PoseSignal;
import ca.pd.lib.Raze;
import ca.pd.lib.SignalException;
import ca.pd.lib.wpilib.PDGeometry;
import org.wpilib.math.linalg.VecBuilder;
import org.wpilib.math.estimator.SwerveDrivePoseEstimator;

public final class RobotVisionExample implements AutoCloseable {
    // Construct devices directly by friendly name, board ID, hostname, or IP:
    private final Raze frontCam = new Raze("raze-front");
    private final Pipeline reefLoc = frontCam.pipeline("reef-loc");
    private final Pipeline algaeDetector = new Pipeline("raze-front", "algae-detector");
    private final Imu systemCoreImu = new Imu("systemcore");

    // Cache lightweight signal handles once:
    private final PoseSignal reefPose = reefLoc.pose();
    private final PortSignal algaeX = algaeDetector.output("algae_x");
    private final PortSignal algaeSeen = algaeDetector.output("algae_seen");
    private final ImuSignal imuSample = systemCoreImu.sample();

    /** Call from your drivetrain subsystem's periodic() loop (50-250 Hz). */
    public void updateVision(SwerveDrivePoseEstimator poseEstimator) {
        // 1. Localization pipeline -> feed WPILib SwerveDrivePoseEstimator directly:
        if (reefPose.refresh().hasUpdated() && reefPose.isFresh(0.20)) {
            PoseEstimate est = reefPose.getOrThrow();
            if (est.tagCount >= 1 && est.ambiguity < 0.15) {
                double xyStd = est.tagCount >= 2 ? 0.35 : 0.90;
                poseEstimator.addVisionMeasurement(
                    PDGeometry.toPose2d(est.pose),
                    est.timestampSeconds(),
                    VecBuilder.fill(xyStd, xyStd, Math.toRadians(15.0))
                );
            }
        }

        // 2. Custom Daedalus pipeline ("algae-detector") -> chainable per-signal .refresh() + fail-loud reads:
        if (algaeX.refresh().hasUpdated() && algaeSeen.refresh().isFresh(0.15)) {
            try {
                if (algaeSeen.asBooleanOrThrow()) {
                    double targetX = algaeX.asDoubleOrThrow();
                    double ageMs = algaeX.ageMs();
                    // Drive intake alignment PID from targetX (SI / normalized port output)
                    alignIntake(targetX, ageMs);
                }
            } catch (SignalException ex) {
                // Signal went stale, disconnected, or mismatched type — fail safe.
                stopIntakeAlignment();
            }
        }
    }

    public double robotYawRad() {
        return imuSample.refresh().getOrThrow().yawRad;
    }

    private void alignIntake(double targetX, double ageMs) {
        // User robot control code here.
    }

    private void stopIntakeAlignment() {
        // User robot fail-safe code here.
    }

    @Override
    public void close() {
        algaeDetector.close();
        reefLoc.close();
        frontCam.close();
        systemCoreImu.close();
    }
}
