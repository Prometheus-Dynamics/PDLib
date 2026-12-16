// Multi-camera WPILib 2027 localization integration example using PDLib.
// Demonstrates:
//   - Reading independent localization pipelines from multiple HeliOS Raze cameras
//   - Or consuming a fused multi-camera Localization graph running across cameras
//   - Deduplicating frames via `.refresh().hasUpdated()` and staleness gating `.isFresh(0.20)`
//   - Feeding Eidos 6x6 covariance std devs (`est.hasStdDevs()` / `est.stdDevs`) when present,
//     with a smooth distance + tag-count fallback matrix
//   - Field-boundary rejection + triggering graph mapping reset before autonomous

package frc.robot;

import ca.pd.lib.Pipeline;
import ca.pd.lib.PoseEstimate;
import ca.pd.lib.PoseSignal;
import ca.pd.lib.Raze;
import ca.pd.lib.wpilib.PDGeometry;
import org.wpilib.math.linalg.Matrix;
import org.wpilib.math.linalg.VecBuilder;
import org.wpilib.math.estimator.SwerveDrivePoseEstimator;
import org.wpilib.math.geometry.Pose3d;
import org.wpilib.math.numbers.N1;
import org.wpilib.math.numbers.N3;

public final class MultiCameraLocalizationExample implements AutoCloseable {
    private static final double FIELD_LENGTH_M = 16.54;
    private static final double FIELD_WIDTH_M = 8.21;
    private static final double MAX_FRAME_AGE_S = 0.20;
    private static final double MAX_SINGLE_TAG_AMBIGUITY = 0.15;
    private static final double MAX_SINGLE_TAG_DIST_M = 4.25;

    private final Raze frontCam = new Raze("raze-front");
    private final Raze rearCam = new Raze("raze-rear");

    private final Pipeline frontLoc = frontCam.pipeline("apriltag-loc");
    private final Pipeline rearLoc = rearCam.pipeline("apriltag-loc");

    private final PoseSignal frontPose = frontLoc.pose();
    private final PoseSignal rearPose = rearLoc.pose();

    /** Push dynamic camera mounts at boot if you measure CAD offsets in code (meters, FLU). */
    public void configureMounts() {
        frontCam.setMount(0.30, 0.0, 0.55, 1.0, 0.0, 0.0, 0.0);
        rearCam.setMount(-0.28, 0.0, 0.62, 0.0, 0.0, 0.0, 1.0);
    }

    /** Reset SLAM / visual-inertial map history at autonomous init. */
    public void resetVisionMap() {
        frontLoc.trigger("trigger.mapping.reset");
        rearLoc.trigger("trigger.mapping.reset");
    }

    /** Call every drivetrain periodic() tick (50-250 Hz). */
    public void updateEstimator(SwerveDrivePoseEstimator estimator) {
        ingestCamera(frontPose, estimator);
        ingestCamera(rearPose, estimator);
    }

    private static void ingestCamera(PoseSignal signal, SwerveDrivePoseEstimator estimator) {
        if (!signal.refresh().hasUpdated() || !signal.isFresh(MAX_FRAME_AGE_S)) {
            return;
        }
        PoseEstimate est = signal.getOrThrow();
        if (!isAcceptable(est)) {
            return;
        }
        estimator.addVisionMeasurement(
            PDGeometry.toPose2d(est.pose),
            est.timestampSeconds(),
            computeStdDevs(est)
        );
    }

    private static boolean isAcceptable(PoseEstimate est) {
        if (est.tagCount <= 0) {
            return false;
        }
        // Single-tag PnP can flip at long range or high ambiguity: clamp tightly.
        if (est.tagCount == 1
            && (est.ambiguity > MAX_SINGLE_TAG_AMBIGUITY || est.avgTagDistM > MAX_SINGLE_TAG_DIST_M)) {
            return false;
        }
        Pose3d p3 = PDGeometry.toPose3d(est.pose);
        return p3.getX() >= -0.25
            && p3.getX() <= FIELD_LENGTH_M + 0.25
            && p3.getY() >= -0.25
            && p3.getY() <= FIELD_WIDTH_M + 0.25
            && Math.abs(p3.getZ()) <= 0.75;
    }

    private static Matrix<N3, N1> computeStdDevs(PoseEstimate est) {
        if (est.hasStdDevs()) {
            // stdDevs order is [x, y, z, roll, pitch, yaw] in SI (m, rad).
            return VecBuilder.fill(
                Math.max(0.03, est.stdDevs[0]),
                Math.max(0.03, est.stdDevs[1]),
                Math.max(Math.toRadians(2.0), est.stdDevs[5])
            );
        }
        double distFactor = 1.0 + (est.avgTagDistM * est.avgTagDistM) / 10.0;
        double xy = (est.tagCount >= 2 ? 0.20 : 0.75) * distFactor;
        double theta = est.tagCount >= 2 ? Math.toRadians(6.0) * distFactor : Double.POSITIVE_INFINITY;
        return VecBuilder.fill(xy, xy, theta);
    }

    @Override
    public void close() {
        frontLoc.close();
        rearLoc.close();
        frontCam.close();
        rearCam.close();
    }
}
