"""Complete FRC SystemCore RobotPy example using PDLib + wpimath directly.

- Zero connect() ceremony: lazy Orion runtime auto-connects over /run/orion/orion.sock on SystemCore.
- Zero WPILib proxy/wrapper: pass pdlib_wpilib.to_pose2d(est.pose) directly to SwerveDrive4PoseEstimator.
- Custom "algae-detector" Daedalus pipeline using chainable .refresh().as_float(strict=True) & has_updated().
"""

from __future__ import annotations

import math
from typing import Any

import pdlib
import pdlib_wpilib


class RobotVisionExample:
    def __init__(self) -> None:
        self.front_cam = pdlib.Raze("raze-front")
        self.reef_loc = self.front_cam.pipeline("reef-loc")
        self.algae_detector = pdlib.Pipeline("raze-front", "algae-detector")
        self.imu = pdlib.Imu("systemcore")

        self.reef_pose = self.reef_loc.pose()
        self.algae_x = self.algae_detector.output("algae_x")
        self.algae_seen = self.algae_detector.output("algae_seen")
        self.imu_sample = self.imu.sample()

    def update_vision(self, pose_estimator: Any) -> None:
        """Call from drivetrain subsystem periodic() (50-250 Hz)."""
        # 1. Localization pipeline -> feed RobotPy SwerveDrive4PoseEstimator directly:
        if self.reef_pose.refresh().has_updated() and self.reef_pose.is_fresh(0.20):
            est = self.reef_pose.require()
            if est.tag_count >= 1 and est.ambiguity < 0.15:
                xy_std = 0.35 if est.tag_count >= 2 else 0.90
                pose_estimator.addVisionMeasurement(
                    pdlib_wpilib.to_pose2d(est.pose),
                    est.timestamp_s,
                    (xy_std, xy_std, math.radians(15.0)),
                )

        # 2. Custom Daedalus pipeline ("algae-detector") -> chainable .refresh() + fail-loud reads:
        if self.algae_x.refresh().has_updated() and self.algae_seen.refresh().is_fresh(0.15):
            try:
                if self.algae_seen.as_bool(strict=True):
                    target_x = self.algae_x.as_float(strict=True)
                    age_ms = self.algae_x.age_ms()
                    assert target_x is not None
                    self._align_intake(target_x, age_ms)
            except pdlib.SignalError:
                self._stop_intake_alignment()

    def robot_yaw_rad(self) -> float:
        return self.imu_sample.refresh().require().yaw_rad

    def _align_intake(self, target_x: float, age_ms: float) -> None:
        _ = (target_x, age_ms)

    def _stop_intake_alignment(self) -> None:
        pass
