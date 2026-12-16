"""IMU, LED Ring animations, and Lemnos Sensor telemetry example (Python, zero WPILib deps)."""

from __future__ import annotations

import pdlib


class ImuLedAndSensorsExample:
    def __init__(self) -> None:
        self.imu = pdlib.Imu("systemcore")
        self.led = pdlib.LedRing("raze-front")
        self.power = pdlib.Sensor("lemnos.power")
        self.imu_sig = self.imu.sample()
        self.bus_v = self.power.scalar("bus_voltage")
        self.temp_c = self.power.scalar("temperature_c")
        self._locked_active = False

    def zero_heading(self) -> None:
        self.imu.zero_yaw()

    def heading_rad_or_fallback(self, fallback_rad: float) -> float:
        try:
            if self.imu_sig.refresh().require(0.10):
                return self.imu_sig.get().yaw_rad
        except pdlib.SignalError:
            pass
        return fallback_rad

    def update_feedback(self, target_locked: bool, disabled: bool) -> None:
        try:
            volts = self.bus_v.refresh().require()
            temp = self.temp_c.refresh().require()
            if volts < 10.5 or temp > 75.0:
                self.led.set_blink(255, 40, 0, period_s=0.25)
                self._locked_active = False
                return
        except pdlib.SignalError:
            pass

        if disabled:
            self.led.set_rainbow(speed_hz=0.35)
            self._locked_active = False
        elif target_locked and not self._locked_active:
            self.led.play_animation("target", mode="interrupt", priority=90, duration_ms=500)
            self._locked_active = True
        elif not target_locked and self._locked_active:
            self.led.release()
            self.led.set_breathe(0, 120, 255, period_s=1.5)
            self._locked_active = False
