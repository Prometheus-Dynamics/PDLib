// Custom Daedalus pipeline, ML / depth ports, live parameters, and triggers example (C++20).
// Requires zero WPILib headers.

#include <pdlib/pdlib.hpp>

#include <limits>
#include <string>

struct TargetReadout {
    bool valid{false};
    double tx_rad{0.0};
    double distance_m{0.0};
    int64_t class_id{-1};
    double age_s{std::numeric_limits<double>::infinity()};
};

class CustomPipelineAndMlExample {
public:
    void PrepareForIntake() const {
        m_gamePiecePipe.activate();
        m_gamePiecePipe.set_param_json("confidence_threshold", "0.65");
        m_gamePiecePipe.trigger_json("capture.snapshot", "{\"reason\":\"intake_ready\"}");
    }

    [[nodiscard]] std::string AvailablePortsJson() const {
        return m_gamePiecePipe.ports_json();
    }

    [[nodiscard]] TargetReadout PollLatestTarget() {
        const bool has_new = m_detected.Refresh().HasUpdated()
            | m_bearingRad.Refresh().HasUpdated()
            | m_depthM.Refresh().HasUpdated()
            | m_classId.Refresh().HasUpdated();
        if (!has_new && !m_detected.IsFresh(0.20)) {
            return TargetReadout{.age_s = m_detected.AgeSeconds()};
        }
        try {
            if (!m_detected.AsBoolOrThrow()) {
                return TargetReadout{.age_s = m_detected.AgeSeconds()};
            }
            return TargetReadout{
                .valid = true,
                .tx_rad = m_bearingRad.AsDoubleOrThrow(),
                .distance_m = m_depthM.AsDoubleOrThrow(),
                .class_id = m_classId.AsIntOrThrow(),
                .age_s = m_bearingRad.AgeSeconds(),
            };
        } catch (const pdlib::SignalException &) {
            return TargetReadout{};
        }
    }

private:
    pdlib::Pipeline m_gamePiecePipe{"raze-intake", "gamepiece-ml"};
    pdlib::PortSignal m_detected{m_gamePiecePipe.Output("detected")};
    pdlib::PortSignal m_bearingRad{m_gamePiecePipe.Output("bearing_rad")};
    pdlib::PortSignal m_depthM{m_gamePiecePipe.Output("depth_m")};
    pdlib::PortSignal m_classId{m_gamePiecePipe.Output("class_id")};
};

int main() {
    CustomPipelineAndMlExample ex;
    (void)ex.AvailablePortsJson();
    return 0;
}
