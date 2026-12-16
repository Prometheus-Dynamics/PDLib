"""Custom Daedalus pipeline, ML / depth ports, live parameters, and triggers example (Python)."""

from __future__ import annotations

from dataclasses import dataclass

import pdlib


@dataclass(frozen=True, slots=True)
class TargetReadout:
    valid: bool
    tx_rad: float
    distance_m: float
    class_id: int
    age_ms: float


class CustomPipelineAndMlExample:
    def __init__(self) -> None:
        self.pipe = pdlib.Pipeline("raze-intake", "gamepiece-ml")
        self.detected = self.pipe.output("detected")
        self.bearing_rad = self.pipe.output("bearing_rad")
        self.depth_m = self.pipe.output("depth_m")
        self.class_id = self.pipe.output("class_id")
        self.object_pose = self.pipe.pose_on("object_pose")

    def prepare_for_intake(self) -> None:
        self.pipe.activate()
        self.pipe.set_param("confidence_threshold", 0.65)
        self.pipe.trigger("capture.snapshot", {"reason": "intake_ready"})

    def available_ports(self) -> list[dict[str, str]]:
        return self.pipe.ports()

    def poll_latest_target(self) -> TargetReadout:
        has_new = (
            self.detected.refresh().has_updated()
            or self.bearing_rad.refresh().has_updated()
            or self.depth_m.refresh().has_updated()
            or self.class_id.refresh().has_updated()
        )
        if not has_new and not self.detected.is_fresh(0.20):
            return TargetReadout(False, 0.0, 0.0, -1, self.detected.age_ms())
        try:
            if not self.detected.as_bool(strict=True):
                return TargetReadout(False, 0.0, 0.0, -1, self.detected.age_ms())
            tx = self.bearing_rad.as_float(strict=True)
            dist = self.depth_m.as_float(strict=True)
            cid = self.class_id.as_int(strict=True)
            assert tx is not None and dist is not None and cid is not None
            return TargetReadout(True, tx, dist, cid, self.bearing_rad.age_ms())
        except pdlib.SignalError:
            return TargetReadout(False, 0.0, 0.0, -1, float("inf"))
