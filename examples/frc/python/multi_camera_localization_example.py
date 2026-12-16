"""Multi-camera WPILib 2027 localization integration example using PDLib + RobotPy."""

from __future__ import annotations

import math
from typing import Any

import pdlib
import pdlib_wpilib


class MultiCameraLocalizationExample:
    FIELD_LENGTH_M = 16.54
    FIELD_WIDTH_M = 8.21
    MAX_FRAME_AGE_S = 0.20
    MAX_SINGLE_TAG_AMBIGUITY = 0.15
    MAX_SINGLE_TAG_DIST_M = 4.25

    def __init__(self) -> None:
        self.front_cam = pdlib.Raze("raze-front")
        self.rear_cam = pdlib.Raze("raze-rear")
        self.front_loc = self.front_cam.pipeline("apriltag-loc")
        self.rear_loc = self.rear_cam.pipeline("apriltag-loc")
        self.front_pose = self.front_loc.pose()
        self.rear_pose = self.rear_loc.pose()

    def reset_vision_map(self) -> None:
        self.front_loc.trigger("trigger.mapping.reset", True)
        self.rear_loc.trigger("trigger.mapping.reset", True)

    def update_estimator(self, estimator: Any) -> None:
        self._ingest_camera(self.front_pose, estimator)
        self._ingest_camera(self.rear_pose, estimator)

    def _ingest_camera(self, signal: pdlib.PoseSignal, estimator: Any) -> None:
        if not signal.refresh().has_updated() or not signal.is_fresh(self.MAX_FRAME_AGE_S):
            return
        est = signal.require()
        if not self._is_acceptable(est):
            return
        estimator.addVisionMeasurement(
            pdlib_wpilib.to_pose2d(est.pose),
            est.timestamp_s,
            self._compute_std_devs(est),
        )

    def _is_acceptable(self, est: pdlib.PoseEstimate) -> bool:
        if est.tag_count <= 0:
            return False
        if est.tag_count == 1 and (
            est.ambiguity > self.MAX_SINGLE_TAG_AMBIGUITY
            or est.avg_tag_dist_m > self.MAX_SINGLE_TAG_DIST_M
        ):
            return False
        p = est.pose
        return (
            -0.25 <= p.x <= self.FIELD_LENGTH_M + 0.25
            and -0.25 <= p.y <= self.FIELD_WIDTH_M + 0.25
            and abs(p.z) <= 0.75
        )

    @staticmethod
    def _compute_std_devs(est: pdlib.PoseEstimate) -> tuple[float, float, float]:
        if est.has_std_devs:
            return (
                max(0.03, est.std_devs[0]),
                max(0.03, est.std_devs[1]),
                max(math.radians(2.0), est.std_devs[5]),
            )
        dist_factor = 1.0 + (est.avg_tag_dist_m * est.avg_tag_dist_m) / 10.0
        xy = (0.20 if est.tag_count >= 2 else 0.75) * dist_factor
        theta = math.radians(6.0) * dist_factor if est.tag_count >= 2 else math.inf
        return (xy, xy, theta)
