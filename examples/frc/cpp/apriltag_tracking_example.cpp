// FRC 2027 AprilTag tracking & targeting example using PDLib + WPILib C++20.
// Demonstrates:
//   - Checking has_tag(id) on a Raze or specific Pipeline
//   - Reading full std::vector<PdTagDetection> from april_tags() / april_tags_on("detections")
//   - Filtering by ambiguity, decision_margin, and allowed IDs
//   - Converting robot_to_tag to wpi::math::Pose3d via pdlib::wpilib::to_pose3d

#include <pdlib/pdlib.hpp>
#include <pdlib/wpilib_geom.hpp>

#include <algorithm>
#include <cmath>
#include <optional>
#include <span>

struct TagAimSolution {
    int32_t tag_id;
    double distance_m;
    double yaw_error_rad;
    double pitch_rad;
    wpi::math::Pose3d robot_to_tag;
};

class AprilTagTrackingExample {
public:
    static constexpr double kMaxAmbiguity = 0.18;
    static constexpr double kMinDecisionMargin = 35.0;

    [[nodiscard]] bool SeesTag(int32_t fiducial_id) const {
        return m_aprilTags.has_tag(fiducial_id);
    }

    [[nodiscard]] std::optional<TagAimSolution> BestTag(std::span<const int32_t> allowed_ids) const {
        std::optional<TagAimSolution> best;
        for (const PdTagDetection &tag : m_aprilTags.april_tags()) {
            const bool allowed = std::find(allowed_ids.begin(), allowed_ids.end(), tag.id) != allowed_ids.end();
            if (!allowed || tag.has_pose == 0) {
                continue;
            }
            if (tag.ambiguity > kMaxAmbiguity || tag.decision_margin < kMinDecisionMargin) {
                continue;
            }
            const auto &c = tag.camera_to_tag.translation;
            const double dist = std::hypot(c.x, std::hypot(c.y, c.z));
            if (!best.has_value() || dist < best->distance_m) {
                const double yaw = std::atan2(c.y, c.x);
                const double pitch = std::atan2(c.z, std::hypot(c.x, c.y));
                best = TagAimSolution{
                    tag.id,
                    dist,
                    yaw,
                    pitch,
                    pdlib::wpilib::to_pose3d(pdlib::Pose3d{
                        {tag.robot_to_tag.translation.x, tag.robot_to_tag.translation.y, tag.robot_to_tag.translation.z},
                        {tag.robot_to_tag.rotation.w, tag.robot_to_tag.rotation.x, tag.robot_to_tag.rotation.y, tag.robot_to_tag.rotation.z},
                    }),
                };
            }
        }
        return best;
    }

    [[nodiscard]] std::vector<PdTagDetection> RawTagsOnPort(std::string_view port) const {
        return m_aprilTags.april_tags_on(port);
    }

private:
    pdlib::Raze m_frontCam{"raze-front"};
    pdlib::Pipeline m_aprilTags{m_frontCam.pipeline("apriltag-live")};
};
