// Custom Daedalus pipeline, ML / depth output ports, live parameters, and triggers example.
// Requires ZERO WPILib dependencies (pure ca.pd.lib).
// Demonstrates:
//   - Binding any custom Daedalus graph by name
//   - Reading primitive outputs (asDoubleOrThrow, asBooleanOrThrow, asLongOrThrow) and JSON ports (asJson)
//   - Reading a secondary named PoseSignal with `poseOn("target_pose")`
//   - Discovering ports (`portsJson()`), updating live params (`setParamJson`), activating pipelines,
//     and sending named triggers (`trigger(...)` / `triggerJson(...)`)

package frc.robot;

import ca.pd.lib.Pipeline;
import ca.pd.lib.PortSignal;
import ca.pd.lib.PoseEstimate;
import ca.pd.lib.PoseSignal;
import ca.pd.lib.SignalException;

public final class CustomPipelineAndMlExample implements AutoCloseable {
    public record TargetReadout(
        boolean valid,
        double txRad,
        double distanceM,
        long targetClassId,
        double ageMs
    ) {}

    private final Pipeline gamePiecePipe = new Pipeline("raze-intake", "gamepiece-ml");
    private final PortSignal detected = gamePiecePipe.output("detected");
    private final PortSignal bearingRad = gamePiecePipe.output("bearing_rad");
    private final PortSignal depthM = gamePiecePipe.output("depth_m");
    private final PortSignal classId = gamePiecePipe.output("class_id");
    private final PortSignal detectionsJson = gamePiecePipe.output("detections_json");
    private final PoseSignal objectPose = gamePiecePipe.poseOn("object_pose");

    /** Switch to this graph, tune a runtime parameter, and trigger a fresh background capture. */
    public void prepareForIntake() {
        gamePiecePipe.activate();
        gamePiecePipe.setParamJson("confidence_threshold", "0.65");
        gamePiecePipe.triggerJson("capture.snapshot", "{\"reason\":\"intake_ready\"}");
    }

    public String availablePortsJson() {
        return gamePiecePipe.portsJson();
    }

    public TargetReadout pollLatestTarget() {
        boolean hasNew = detected.refresh().hasUpdated()
            | bearingRad.refresh().hasUpdated()
            | depthM.refresh().hasUpdated()
            | classId.refresh().hasUpdated();
        if (!hasNew && !detected.isFresh(0.20)) {
            return new TargetReadout(false, 0.0, 0.0, -1L, detected.ageMs());
        }
        try {
            if (!detected.asBooleanOrThrow()) {
                return new TargetReadout(false, 0.0, 0.0, -1L, detected.ageMs());
            }
            double tx = bearingRad.asDoubleOrThrow(0.20);
            double dist = depthM.asDoubleOrThrow(0.20);
            long cid = classId.asLongOrThrow();
            return new TargetReadout(true, tx, dist, cid, bearingRad.ageMs());
        } catch (SignalException ex) {
            return new TargetReadout(false, 0.0, 0.0, -1L, Double.POSITIVE_INFINITY);
        }
    }

    /** Optional 3D pose output exported by a custom Daedalus localization/depth node. */
    public PoseEstimate pollObjectPoseOrNull() {
        if (objectPose.refresh().isFresh(0.25)) {
            return objectPose.getOrThrow();
        }
        return null;
    }

    public String rawDetectionsJson() {
        detectionsJson.refresh();
        return detectionsJson.asJson();
    }

    @Override
    public void close() {
        gamePiecePipe.close();
    }
}
