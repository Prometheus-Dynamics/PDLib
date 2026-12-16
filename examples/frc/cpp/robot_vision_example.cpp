// Complete FRC SystemCore C++20 example using PDLib + WPILib directly.
// - Zero connect() ceremony: lazy Orion runtime auto-connects over /run/orion/orion.sock on SystemCore.
// - Zero WPILib proxy/wrapper: pass pdlib::wpilib::to_pose2d(est.pose) directly to SwerveDrivePoseEstimator.
// - Custom "algae-detector" Daedalus pipeline using chainable .Refresh().AsDoubleOrThrow() & HasUpdated().

#include <pdlib/pdlib.hpp>
#include <pdlib/wpilib_geom.hpp>

#include <wpi/math/estimator/SwerveDrivePoseEstimator.hpp>
#include <wpi/util/array.hpp>

class RobotVisionExample {
public:
    RobotVisionExample() = default;

    // Call from your drivetrain subsystem's Periodic() loop (50-250 Hz).
    template <size_t NumModules>
    void UpdateVision(wpi::math::SwerveDrivePoseEstimator<NumModules> &poseEstimator) {
        // 1. Localization pipeline -> feed WPILib SwerveDrivePoseEstimator directly:
        if (m_reefPose.Refresh().HasUpdated() && m_reefPose.IsFresh(0.20)) {
            pdlib::PoseEstimate est = m_reefPose.GetOrThrow();
            if (est.tag_count >= 1 && est.ambiguity < 0.15) {
                double xyStd = est.tag_count >= 2 ? 0.35 : 0.90;
                poseEstimator.AddVisionMeasurement(
                    pdlib::wpilib::to_pose2d(est.pose),
                    pdlib::wpilib::to_timestamp(est),
                    wpi::util::array<double, 3>{xyStd, xyStd, 0.26}
                );
            }
        }

        // 2. Custom Daedalus pipeline ("algae-detector") -> chainable .Refresh() + fail-loud reads:
        if (m_algaeX.Refresh().HasUpdated() && m_algaeSeen.Refresh().IsFresh(0.15)) {
            try {
                if (m_algaeSeen.AsBoolOrThrow()) {
                    double targetX = m_algaeX.AsDoubleOrThrow();
                    double ageS = m_algaeX.AgeSeconds();
                    AlignIntake(targetX, ageS);
                }
            } catch (const pdlib::SignalException &) {
                StopIntakeAlignment();
            }
        }
    }

    [[nodiscard]] double RobotYawRad() {
        return m_imuSample.Refresh().GetOrThrow().yaw_rad;
    }

private:
    void AlignIntake(double /*targetX*/, double /*ageS*/) {}
    void StopIntakeAlignment() {}

    pdlib::Raze m_frontCam{"raze-front"};
    pdlib::Pipeline m_reefLoc{m_frontCam.pipeline("reef-loc")};
    pdlib::Pipeline m_algaeDetector{"raze-front", "algae-detector"};
    pdlib::Imu m_imu{"systemcore"};

    pdlib::PoseSignal m_reefPose{m_reefLoc.Pose()};
    pdlib::PortSignal m_algaeX{m_algaeDetector.Output("algae_x")};
    pdlib::PortSignal m_algaeSeen{m_algaeDetector.Output("algae_seen")};
    pdlib::ImuSignal m_imuSample{m_imu.Sample()};
};
