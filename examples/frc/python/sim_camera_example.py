"""RobotPy / WPILib desktop simulation example driving a live `helios-sim` Orion camera
over localhost (`127.0.0.1:9210`) while production vision code uses `pdlib.Raze` unchanged."""

from __future__ import annotations

import math
from typing import Any

import pdlib
import pdlib_wpilib


class SimCameraExample:
    SIM_TARGET = "127.0.0.1:9210"

    def __init__(self) -> None:
        # Production vision handles — unchanged between `helios-sim` and real Raze hardware.
        self.front_cam = pdlib.Raze(self.SIM_TARGET)
        self.apriltags = self.front_cam.pipeline("apriltag-live")
        self.vision_pose = self.apriltags.pose()

        # Live simulation bridge (drives `sim.robot_pose`, `sim.camera_pose`, `sim.sensor_config`).
        self.sim_cam = pdlib.SimCamera(self.SIM_TARGET)

    def simulation_init(self, robot_to_cam: Any) -> None:
        """Call once from robot.simulationInit()."""
        self.sim_cam.set_camera_pose(pdlib_wpilib.from_transform3d(robot_to_cam))
        self.sim_cam.set_sensor_config(
            width=1280,
            height=800,
            fps=60.0,
            hfov_deg=78.0,
            lens_model="pinhole",
            exposure_us=1500.0,
            gain_db=2.0,
            scene="frc2026_rebuilt",
        )

    def simulation_periodic(self, true_robot_pose: Any) -> None:
        """Call from robot.simulationPeriodic() with drivetrain sim Pose2d."""
        self.sim_cam.set_robot_pose(pdlib_wpilib.from_pose2d(true_robot_pose))

    def update_vision(self, pose_estimator: Any) -> None:
        """Call from drivetrain periodic() — identical in simulation and on the real robot."""
        if self.vision_pose.refresh().has_updated() and self.vision_pose.is_fresh(0.20):
            est = self.vision_pose.require()
            if est.tag_count >= 1 and est.ambiguity < 0.15:
                sx = est.std_devs[0] if est.has_std_devs else 0.40
                sy = est.std_devs[1] if est.has_std_devs else 0.40
                syaw = est.std_devs[5] if est.has_std_devs else math.radians(15.0)
                pose_estimator.addVisionMeasurement(
                    pdlib_wpilib.to_pose2d(est.pose),
                    est.timestamp_s,
                    (sx, sy, syaw),
                )
