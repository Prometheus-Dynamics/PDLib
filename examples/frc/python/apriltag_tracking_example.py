"""FRC 2027 AprilTag tracking & targeting example using PDLib + RobotPy."""

from __future__ import annotations

from dataclasses import dataclass
from typing import Iterable

import pdlib
import pdlib_wpilib


@dataclass(frozen=True, slots=True)
class TagAimSolution:
    tag_id: int
    distance_m: float
    yaw_error_rad: float
    robot_to_tag: object


class AprilTagTrackingExample:
    MAX_AMBIGUITY = 0.18
    MIN_DECISION_MARGIN = 35.0

    def __init__(self) -> None:
        self.front_cam = pdlib.Raze("raze-front")
        self.april_tags = self.front_cam.pipeline("apriltag-live")

    def sees_tag(self, fiducial_id: int) -> bool:
        return self.april_tags.has_tag(fiducial_id)

    def best_tag(self, allowed_ids: Iterable[int]) -> TagAimSolution | None:
        allowed = set(allowed_ids)
        candidates = [
            t
            for t in self.april_tags.april_tags()
            if t.id in allowed
            and t.has_pose
            and t.ambiguity <= self.MAX_AMBIGUITY
            and t.decision_margin >= self.MIN_DECISION_MARGIN
        ]
        if not candidates:
            return None
        best = min(candidates, key=lambda t: t.distance_m)
        return TagAimSolution(
            tag_id=best.id,
            distance_m=best.distance_m,
            yaw_error_rad=best.yaw_to_tag_rad,
            robot_to_tag=pdlib_wpilib.to_pose3d(best.robot_to_tag),
        )

    def raw_tags_on_port(self, port: str) -> list[pdlib.TagDetection]:
        return self.april_tags.april_tags_on(port)
