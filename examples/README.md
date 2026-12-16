# PDLib Examples

Ready-to-use examples for FRC 2027 robot code, offline unit tests, and simulation.

## Common Use Cases

| Use Case | Java | C++20 | Python | Rust |
|---|---|---|---|---|
| **AprilTag Tracking & Targeting** (`aprilTags()`, `hasTag()`, distance & bearing) | [AprilTagTrackingExample.java](frc/java/AprilTagTrackingExample.java) | [apriltag_tracking_example.cpp](frc/cpp/apriltag_tracking_example.cpp) | [apriltag_tracking_example.py](frc/python/apriltag_tracking_example.py) | [apriltag_and_localization.rs](rust/apriltag_and_localization.rs) |
| **Multi-Camera Localization Integration** (`SwerveDrivePoseEstimator` + Eidos covariance) | [MultiCameraLocalizationExample.java](frc/java/MultiCameraLocalizationExample.java) | [multi_camera_localization_example.cpp](frc/cpp/multi_camera_localization_example.cpp) | [multi_camera_localization_example.py](frc/python/multi_camera_localization_example.py) | [apriltag_and_localization.rs](rust/apriltag_and_localization.rs) |
| **All-in-One Vision Subsystem** (Localization + custom Daedalus port) | [RobotVisionExample.java](frc/java/RobotVisionExample.java) | [robot_vision_example.cpp](frc/cpp/robot_vision_example.cpp) | [robot_vision_example.py](frc/python/robot_vision_example.py) | [quickstart.rs](rust/quickstart.rs) |
| **Custom Daedalus / ML / Depth Ports, Params & Triggers** | [CustomPipelineAndMlExample.java](frc/java/CustomPipelineAndMlExample.java) | [custom_pipeline_and_ml_example.cpp](frc/cpp/custom_pipeline_and_ml_example.cpp) | [custom_pipeline_and_ml_example.py](frc/python/custom_pipeline_and_ml_example.py) | [quickstart.rs](rust/quickstart.rs) |
| **IMU, LED Ring Animations & Lemnos Sensors** | [ImuLedAndSensorsExample.java](frc/java/ImuLedAndSensorsExample.java) | [imu_led_and_sensors_example.cpp](frc/cpp/imu_led_and_sensors_example.cpp) | [imu_led_and_sensors_example.py](frc/python/imu_led_and_sensors_example.py) | [quickstart.rs](rust/quickstart.rs) |
| **Live `helios-sim` Physics Simulation** (`SimCamera`) | [SimCameraExample.java](frc/java/SimCameraExample.java) | — | [sim_camera_example.py](frc/python/sim_camera_example.py) | [sim_camera.rs](rust/sim_camera.rs) |
| **Offline Deterministic Unit Tests** (`useSimulated()`) | [OfflineUnitTestExample.java](frc/java/OfflineUnitTestExample.java) | [offline_unit_test_example.cpp](frc/cpp/offline_unit_test_example.cpp) | [offline_unit_test_example.py](frc/python/offline_unit_test_example.py) | [quickstart.rs](rust/quickstart.rs) |
