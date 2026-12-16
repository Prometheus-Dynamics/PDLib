// IMU, LED Ring animations, and Lemnos Sensor telemetry example (C++20, zero WPILib deps).

#include <pdlib/pdlib.hpp>

class ImuLedAndSensorsExample {
public:
    void ZeroHeading() const { m_imu.zero_yaw(); }

    [[nodiscard]] double HeadingRadOrFallback(double fallback_rad) {
        try {
            if (m_imuSig.Refresh().IsFresh(0.10)) {
                return m_imuSig.GetOrThrow().yaw_rad;
            }
        } catch (const pdlib::SignalException &) {
        }
        return fallback_rad;
    }

    void UpdateFeedback(bool target_locked, bool disabled) {
        try {
            const double volts = m_busVoltage.Refresh().GetOrThrow();
            const double temp_c = m_tempC.Refresh().GetOrThrow();
            if (volts < 10.5 || temp_c > 75.0) {
                m_led.set_blink(255, 40, 0, 0.25);
                m_lockedActive = false;
                return;
            }
        } catch (const pdlib::SignalException &) {
        }

        if (disabled) {
            m_led.set_rainbow(0.35);
            m_lockedActive = false;
        } else if (target_locked && !m_lockedActive) {
            m_led.play_animation("target", "interrupt", 90, 500);
            m_lockedActive = true;
        } else if (!target_locked && m_lockedActive) {
            m_led.release();
            m_led.set_breathe(0, 120, 255, 1.5);
            m_lockedActive = false;
        }
    }

private:
    pdlib::Imu m_imu{"systemcore"};
    pdlib::LedRing m_led{"raze-front"};
    pdlib::Sensor m_power{"lemnos.power"};
    pdlib::ImuSignal m_imuSig{m_imu.Sample()};
    pdlib::ScalarSignal m_busVoltage{m_power.Scalar("bus_voltage")};
    pdlib::ScalarSignal m_tempC{m_power.Scalar("temperature_c")};
    bool m_lockedActive{false};
};

int main() {
    pdlib::sim::use_simulated();
    ImuLedAndSensorsExample ex;
    ex.UpdateFeedback(true, false);
    ex.UpdateFeedback(false, true);
    return 0;
}
