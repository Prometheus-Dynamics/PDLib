// Multi-camera WPILib 2027 localization integration example using PDLib + C++20.
// Demonstrates:
//   - Fusing front & rear HeliOS Raze localization pipelines into SwerveDrivePoseEstimator
//   - Frame deduplication (.Refresh().HasUpdated()) and staleness check (.IsFresh(0.20))
//   - Applying Eidos 6x6 covariance std devs (est.has_std_devs() / est.std_devs[0, 1, 5])
//     with a smooth distance + tag-count fallback matrix

#include <pdlib/pdlib.hpp>
#include <pdlib/wpilib_geom.hpp>

#include <wpi/math/estimator/SwerveDrivePoseEstimator.hpp>
#include <wpi/util/array.hpp>

#include <algorithm>
#include <cmath>
#include <limits>

class MultiCameraLocalizationExample {
public:
    static constexpr double kFieldLengthM = 16.54;
    static constexpr double kFieldWidthM = 8.21;
    static constexpr double kMaxFrameAgeS = 0.20;
    static constexpr double kMaxSingleTagAmbiguity = 0.15;
    static constexpr double kMaxSingleTagDistM = 4.25;

    void ResetVisionMap() const {
        m_frontLoc.trigger_json("trigger.mapping.reset", "true");
        m_rearLoc.trigger_json("trigger.mapping.reset", "true");
    }

    template <size_t NumModules>
    void UpdateEstimator(wpi::math::SwerveDrivePoseEstimator<NumModules> &estimator) {
        IngestCamera(m_frontPose, estimator);
        IngestCamera(m_rearPose, estimator);
    }

private:
    template <size_t NumModules>
    static void IngestCamera(
        pdlib::PoseSignal &signal,
        wpi::math::SwerveDrivePoseEstimator<NumModules> &estimator
    ) {
        if (!signal.Refresh().HasUpdated() || !signal.IsFresh(kMaxFrameAgeS)) {
            return;
        }
        const pdlib::PoseEstimate est = signal.GetOrThrow();
        if (!IsAcceptable(est)) {
            return;
        }
        estimator.AddVisionMeasurement(
            pdlib::wpilib::to_pose2d(est.pose),
            pdlib::wpilib::to_timestamp(est),
            ComputeStdDevs(est)
        );
    }

    [[nodiscard]] static bool IsAcceptable(const pdlib::PoseEstimate &est) {
        if (est.tag_count == 0) {
            return false;
        }
        if (est.tag_count == 1
            && (est.ambiguity > kMaxSingleTagAmbiguity || est.avg_tag_dist_m > kMaxSingleTagDistM)) {
            return false;
        }
        const double x = est.pose.x();
        const double y = est.pose.y();
        const double z = est.pose.z();
        return x >= -0.25 && x <= kFieldLengthM + 0.25
            && y >= -0.25 && y <= kFieldWidthM + 0.25
            && std::abs(z) <= 0.75;
    }

    [[nodiscard]] static wpi::util::array<double, 3> ComputeStdDevs(const pdlib::PoseEstimate &est) {
        if (est.has_std_devs()) {
            return {
                std::max(0.03, est.std_devs[0]),
                std::max(0.03, est.std_devs[1]),
                std::max(0.035, est.std_devs[5]),
            };
        }
        const double dist_factor = 1.0 + (est.avg_tag_dist_m * est.avg_tag_dist_m) / 10.0;
        const double xy = (est.tag_count >= 2 ? 0.20 : 0.75) * dist_factor;
        const double theta = est.tag_count >= 2
            ? 0.105 * dist_factor
            : std::numeric_limits<double>::infinity();
        return {xy, xy, theta};
    }

    pdlib::Raze m_frontCam{"raze-front"};
    pdlib::Raze m_rearCam{"raze-rear"};
    pdlib::Pipeline m_frontLoc{m_frontCam.pipeline("apriltag-loc")};
    pdlib::Pipeline m_rearLoc{m_rearCam.pipeline("apriltag-loc")};
    pdlib::PoseSignal m_frontPose{m_frontLoc.Pose()};
    pdlib::PoseSignal m_rearPose{m_rearLoc.Pose()};
};
