// FRC 2027 AprilTag tracking & targeting example using PDLib + WPILib.
// Demonstrates:
//   - Checking `hasTag(id)` on either Raze or a specific Pipeline
//   - Reading full `List<TagDetection>` from `aprilTags()` or `aprilTagsOn("detections")`
//   - Filtering by ambiguity, decision margin, and allowed tag IDs
//   - Computing range (`distanceMeters()`), horizontal bearing (`yawToTagRad()`),
//     elevation (`pitchToTagRad()`), and robot-relative WPILib Pose3d (`PDGeometry.toPose3d`)

package frc.robot;

import ca.pd.lib.Pipeline;
import ca.pd.lib.Raze;
import ca.pd.lib.TagDetection;
import ca.pd.lib.wpilib.PDGeometry;
import java.util.Comparator;
import java.util.Optional;
import java.util.Set;
import org.wpilib.math.geometry.Pose3d;

public final class AprilTagTrackingExample implements AutoCloseable {
    public record TagAimSolution(
        int tagId,
        double distanceMeters,
        double yawErrorRad,
        double pitchRad,
        Pose3d robotToTag
    ) {}

    private static final double MAX_AMBIGUITY = 0.18;
    private static final double MIN_DECISION_MARGIN = 35.0;

    private final Raze frontCam = new Raze("raze-front");
    private final Pipeline aprilTags = frontCam.pipeline("apriltag-live");

    /** True if a specific alliance hub / reef fiducial is currently visible. */
    public boolean seesTag(int fiducialId) {
        return aprilTags.hasTag(fiducialId);
    }

    /** Pick the closest trustworthy tag from `allowedIds` for auto-align / shooter aiming. */
    public Optional<TagAimSolution> bestTag(Set<Integer> allowedIds) {
        return aprilTags.aprilTags().stream()
            .filter(TagDetection -> allowedIds.contains(TagDetection.id))
            .filter(tag -> tag.hasPose)
            .filter(tag -> tag.ambiguity <= MAX_AMBIGUITY && tag.decisionMargin >= MIN_DECISION_MARGIN)
            .min(Comparator.comparingDouble(TagDetection::distanceMeters))
            .map(tag -> new TagAimSolution(
                tag.id,
                tag.distanceMeters(),
                tag.yawToTagRad(),
                tag.pitchToTagRad(),
                PDGeometry.toPose3d(tag.robotToTag)
            ));
    }

    /** Optional helper if your Daedalus graph emits raw tags on a custom port name. */
    public Optional<TagDetection> rawTagOnPort(String portName, int fiducialId) {
        return aprilTags.aprilTagsOn(portName).stream()
            .filter(tag -> tag.id == fiducialId)
            .findFirst();
    }

    /** Switch between short-range teleop and long-range auto exposure pipelines cleanly. */
    public void selectPipeline(String pipelineName) {
        frontCam.switchPipeline(pipelineName);
    }

    @Override
    public void close() {
        aprilTags.close();
        frontCam.close();
    }
}
