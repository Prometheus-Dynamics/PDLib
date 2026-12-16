// IMU, LED Ring animations, and Lemnos Sensor example (zero WPILib dependency).
// Demonstrates:
//   - Reading SystemCore / Raze IMU orientation (roll, pitch, yaw) & gyro rates and zeroing yaw
//   - Driving HeliOS LED animation queue (`playAnimation`, `release`, `animationsJson`) + direct patterns
//   - Monitoring board telemetry via `Sensor("lemnos.power")` (`bus_voltage`, `current_a`, `temperature_c`)

package frc.robot;

import ca.pd.lib.Imu;
import ca.pd.lib.ImuSample;
import ca.pd.lib.ImuSignal;
import ca.pd.lib.LedRing;
import ca.pd.lib.ScalarSignal;
import ca.pd.lib.Sensor;
import ca.pd.lib.SignalException;

public final class ImuLedAndSensorsExample implements AutoCloseable {
    private final Imu imu = new Imu("systemcore");
    private final LedRing frontLed = new LedRing("raze-front");
    private final Sensor powerSensor = new Sensor("lemnos.power");

    private final ImuSignal imuSignal = imu.sample();
    private final ScalarSignal busVoltage = powerSensor.scalar("bus_voltage");
    private final ScalarSignal boardTempC = powerSensor.scalar("temperature_c");

    private boolean lockedFeedbackActive = false;

    public void zeroHeading() {
        imu.zeroYaw();
    }

    public double headingRadOrFallback(double fallbackRad) {
        try {
            if (imuSignal.refresh().isFresh(0.10)) {
                ImuSample s = imuSignal.getOrThrow();
                return s.yawRad;
            }
        } catch (SignalException ignored) {
        }
        return fallbackRad;
    }

    /** Signal target lock / end-of-match / brownout status cleanly on the camera's LED ring. */
    public void updateFeedback(boolean targetLocked, boolean disabled) {
        try {
            double volts = busVoltage.refresh().getOrThrow();
            double tempC = boardTempC.refresh().getOrThrow();
            if (volts < 10.5 || tempC > 75.0) {
                frontLed.setBlink(255, 40, 0, 0.25);
                lockedFeedbackActive = false;
                return;
            }
        } catch (SignalException ignored) {
            // Telemetry not present yet in sim or startup; continue driving status LED.
        }

        if (disabled) {
            frontLed.setRainbow(0.35);
            lockedFeedbackActive = false;
        } else if (targetLocked && !lockedFeedbackActive) {
            // Queue or interrupt with a named HeliOS LED Studio animation on the device.
            frontLed.playAnimation("target", "interrupt", 90, 500);
            lockedFeedbackActive = true;
        } else if (!targetLocked && lockedFeedbackActive) {
            frontLed.release();
            frontLed.setBreathe(0, 120, 255, 1.5);
            lockedFeedbackActive = false;
        }
    }

    public String listLedAnimations() {
        return frontLed.animationsJson();
    }

    @Override
    public void close() {
        frontLed.off();
        frontLed.close();
        imu.close();
        powerSensor.close();
    }
}
