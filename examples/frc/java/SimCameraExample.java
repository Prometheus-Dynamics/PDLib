// WPILib desktop simulation example driving a live `helios-sim` Orion camera device
// over localhost (127.0.0.1:9210) while robot vision code connects via standard Raze/Pipeline
// with zero changes between simulation and real hardware.

package frc.robot;

import ca.pd.lib.Pipeline;
import ca.pd.lib.PoseEstimate;
import ca.pd.lib.PoseSignal;
import ca.pd.lib.Raze;
import ca.pd.lib.SimCamera;
import ca.pd.lib.wpilib.PDGeometry;
import edu.wpi.first.math.VecBuilder;
import edu.wpi.first.math.estimator.SwerveDrivePoseEstimator;
import edu.wpi.first.math.geometry.Pose2d;
import edu.wpi.first.math.geometry.Rotation3d;
import edu.wpi.first.math.geometry.Transform3d;
import edu.wpi.first.math.geometry.Translation3d;

public final class SimCameraExample implements AutoCloseable {
    private static final String SIM_TARGET = "127.0.0.1:9210";

    // Identical production vision code: connects directly to `helios-sim` over Orion TCP.
    private final Raze frontCam = new Raze(SIM_TARGET);
    private final Pipeline aprilTags = frontCam.pipeline("apriltag-live");
    private final PoseSignal visionPose = aprilTags.pose();

    // Live simulation bridge (used only inside simulationInit / simulationPeriodic).
    private final SimCamera simCam = new SimCamera(SIM_TARGET);

    /** Call once from Robot.simulationInit() to configure the virtual camera mount & optics. */
    public void simulationInit() {
        Transform3d robotToCam = new Transform3d(
            new Translation3d(0.28, 0.0, 0.52),
            new Rotation3d(0.0, Math.toRadians(-12.0), 0.0)
        );
        simCam.setCameraPose(PDGeometry.fromTransform3d(robotToCam));
        simCam.setSensorConfig(
            1280,
            800,
            60.0,
            78.0,
            "pinhole",
            1500.0,
            2.0,
            "frc2026_rebuilt"
        );
    }

    /** Call every 20 ms from Robot.simulationPeriodic() with the simulated drivetrain's true pose. */
    public void simulationPeriodic(Pose2d simulatedRobotPose) {
        simCam.setRobotPose(PDGeometry.fromPose2d(simulatedRobotPose));
    }

    /** Call every loop from your drivetrain subsystem periodic() — identical in sim and on robot. */
    public void updateVision(SwerveDrivePoseEstimator estimator) {
        if (visionPose.refresh().hasUpdated() && visionPose.isFresh(0.20)) {
            PoseEstimate est = visionPose.getOrThrow();
            if (est.tagCount >= 1 && est.ambiguity < 0.15) {
                double sx = est.hasStdDevs() ? est.stdDevs[0] : 0.40;
                double sy = est.hasStdDevs() ? est.stdDevs[1] : 0.40;
                double syaw = est.hasStdDevs() ? est.stdDevs[5] : Math.toRadians(15.0);
                estimator.addVisionMeasurement(
                    PDGeometry.toPose2d(est.pose),
                    est.timestampSeconds(),
                    VecBuilder.fill(sx, sy, syaw)
                );
            }
        }
    }

    @Override
    public void close() {
        simCam.close();
        aprilTags.close();
        frontCam.close();
    }
}
