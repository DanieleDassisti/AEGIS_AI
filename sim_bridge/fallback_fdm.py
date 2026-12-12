"""Simplified 6-DOF aerodynamic fallback simulator (50 Hz, numpy + math only)."""

from __future__ import annotations

import math
from dataclasses import dataclass
from typing import Optional

import numpy as np


def _clamp(value: float, low: float, high: float) -> float:
    return float(max(low, min(high, value)))


@dataclass
class FDMState:
    """Snapshot of simulated aircraft and propulsion state."""

    time_sec: float
    roll_deg: float
    pitch_deg: float
    yaw_deg: float
    altitude_ft: float
    terrain_elevation_ft: float
    airspeed_kts: float
    vertical_speed_fpm: float
    engine1_n1: float
    engine2_n1: float
    roll_rate_dps: float
    pitch_rate_dps: float
    yaw_rate_dps: float
    aoa_deg: float


class Simplified6DOFFDM:
    """
    Lightweight 6-DOF twin-jet transport aerodynamic simulator.

    Models:
    - Nonlinear lift curve with smooth stall saturation above 15 deg AoA
    - Roll-pitch lift-vector coupling and turn-induced nose-drop
    - First-order turbine N1 spool dynamics and fuel-cutoff shutdown
    - Asymmetric thrust yawing moment and rudder yaw authority
    - External disturbance injection for fault scenarios
    """

    backend_name: str = "Simplified6DOFFDM"

    def __init__(self, dt_sec: float = 0.02) -> None:
        self.dt_sec: float = float(dt_sec)
        self.time_sec: float = 0.0

        # Attitude & angular rates
        self.roll_deg: float = 0.0
        self.pitch_deg: float = 1.5
        self.yaw_deg: float = 0.0
        self.roll_rate_dps: float = 0.0
        self.pitch_rate_dps: float = 0.0
        self.yaw_rate_dps: float = 0.0

        # Position & translational velocity
        self.altitude_ft: float = 10000.0
        self.terrain_elevation_ft: float = 0.0
        self.airspeed_kts: float = 250.0
        self.vertical_speed_fpm: float = 0.0
        self.aoa_deg: float = 1.5

        # Propulsion
        self.engine1_n1: float = 82.0
        self.engine2_n1: float = 82.0
        self.engine1_failed: bool = False
        self.engine2_failed: bool = False

        # Optional external disturbances (e.g., turbulence or roll upset)
        self.roll_disturbance_dps2: float = 0.0
        self.pitch_disturbance_dps2: float = 0.0

    def reset(
        self,
        altitude_ft: float = 10000.0,
        airspeed_kts: float = 250.0,
        roll_deg: float = 0.0,
        pitch_deg: float = 1.5,
        yaw_deg: float = 0.0,
        terrain_elevation_ft: float = 0.0,
        engine1_n1: float = 82.0,
        engine2_n1: float = 82.0,
    ) -> FDMState:
        """Reset all simulator states to specified initial flight conditions."""
        self.time_sec = 0.0
        self.roll_deg = float(roll_deg)
        self.pitch_deg = float(pitch_deg)
        self.yaw_deg = float(yaw_deg)
        self.roll_rate_dps = 0.0
        self.pitch_rate_dps = 0.0
        self.yaw_rate_dps = 0.0
        self.altitude_ft = float(altitude_ft)
        self.terrain_elevation_ft = float(terrain_elevation_ft)
        self.airspeed_kts = float(airspeed_kts)
        self.vertical_speed_fpm = 0.0
        self.aoa_deg = float(pitch_deg)
        self.engine1_n1 = float(engine1_n1)
        self.engine2_n1 = float(engine2_n1)
        self.engine1_failed = False
        self.engine2_failed = False
        self.roll_disturbance_dps2 = 0.0
        self.pitch_disturbance_dps2 = 0.0
        return self.get_state()

    def inject_engine_failure(self, engine_id: int) -> None:
        """Inject severe compressor/turbine failure on engine 1 or 2."""
        if engine_id == 1:
            self.engine1_failed = True
        elif engine_id == 2:
            self.engine2_failed = True
        else:
            raise ValueError(f"Invalid engine_id {engine_id}; expected 1 or 2.")

    def set_disturbance(
        self,
        roll_disturbance_dps2: float = 0.0,
        pitch_disturbance_dps2: float = 0.0,
    ) -> None:
        """Apply continuous aerodynamic disturbance torque (deg/s^2)."""
        self.roll_disturbance_dps2 = float(roll_disturbance_dps2)
        self.pitch_disturbance_dps2 = float(pitch_disturbance_dps2)

    def get_state(self) -> FDMState:
        """Return current aircraft telemetry state."""
        return FDMState(
            time_sec=self.time_sec,
            roll_deg=self.roll_deg,
            pitch_deg=self.pitch_deg,
            yaw_deg=self.yaw_deg,
            altitude_ft=self.altitude_ft,
            terrain_elevation_ft=self.terrain_elevation_ft,
            airspeed_kts=self.airspeed_kts,
            vertical_speed_fpm=self.vertical_speed_fpm,
            engine1_n1=self.engine1_n1,
            engine2_n1=self.engine2_n1,
            roll_rate_dps=self.roll_rate_dps,
            pitch_rate_dps=self.pitch_rate_dps,
            yaw_rate_dps=self.yaw_rate_dps,
            aoa_deg=self.aoa_deg,
        )

    def _update_engine_n1(
        self,
        current_n1: float,
        throttle_cmd: float,
        fuel_cutoff: bool,
        failed: bool,
        dt: float,
    ) -> float:
        if fuel_cutoff:
            target_n1 = 0.0
            tau = 0.9
        elif failed:
            target_n1 = min(12.0, 12.0 * _clamp(throttle_cmd, 0.0, 1.0) + 12.0)
            target_n1 = 12.0
            tau = 0.7
        else:
            target_n1 = 22.0 + 78.0 * _clamp(throttle_cmd, 0.0, 1.0)
            tau = 1.2
        return float(current_n1 + ((target_n1 - current_n1) / tau) * dt)

    def step(
        self,
        aileron_cmd: float,
        elevator_cmd: float,
        rudder_cmd: float,
        throttle_1_cmd: float = 0.75,
        throttle_2_cmd: float = 0.75,
        fuel_cutoff_1: bool = False,
        fuel_cutoff_2: bool = False,
        dt_sec: Optional[float] = None,
    ) -> FDMState:
        """Advance the 6-DOF nonlinear physics simulation by one time step."""
        dt = self.dt_sec if dt_sec is None else float(dt_sec)
        ail = _clamp(aileron_cmd, -1.0, 1.0)
        elev = _clamp(elevator_cmd, -1.0, 1.0)
        rud = _clamp(rudder_cmd, -1.0, 1.0)

        # 1. First-order turbine spool dynamics
        self.engine1_n1 = self._update_engine_n1(
            self.engine1_n1, throttle_1_cmd, fuel_cutoff_1, self.engine1_failed, dt
        )
        self.engine2_n1 = self._update_engine_n1(
            self.engine2_n1, throttle_2_cmd, fuel_cutoff_2, self.engine2_failed, dt
        )

        # Air density ratio (standard atmosphere approximation up to 45,000 ft)
        alt_km = max(0.0, self.altitude_ft) * 0.0003048
        sigma = float(np.clip(math.exp(-alt_km / 8.5), 0.15, 1.0))

        # True airspeed (ft/s) from indicated airspeed (kts)
        ias_fps = max(40.0, self.airspeed_kts * 1.68781)
        tas_fps = ias_fps / math.sqrt(sigma)
        dynamic_scale = float(np.clip((self.airspeed_kts / 200.0) ** 2, 0.45, 1.15))

        # 2. Rotational dynamics (roll, pitch, yaw) with roll-pitch coupling
        roll_rad = math.radians(self.roll_deg)
        pitch_rad = math.radians(self.pitch_deg)

        # Roll axis
        roll_accel = (
            (55.0 * dynamic_scale * ail)
            - (4.5 * self.roll_rate_dps)
            + self.roll_disturbance_dps2
        )
        self.roll_rate_dps = _clamp(self.roll_rate_dps + roll_accel * dt, -90.0, 90.0)
        self.roll_deg += self.roll_rate_dps * dt
        if self.roll_deg > 180.0:
            self.roll_deg -= 360.0
        elif self.roll_deg < -180.0:
            self.roll_deg += 360.0

        # Pitch axis with roll-induced nose-drop coupling
        bank_nose_drop = -1.6 * (1.0 - math.cos(roll_rad))
        trim_pitch_deg = 1.5
        pitch_accel = (
            (35.0 * dynamic_scale * elev)
            - (4.5 * self.pitch_rate_dps)
            - (1.50 * (self.pitch_deg - trim_pitch_deg))
            + bank_nose_drop
            + self.pitch_disturbance_dps2
        )
        self.pitch_rate_dps = _clamp(self.pitch_rate_dps + pitch_accel * dt, -45.0, 45.0)
        self.pitch_deg = _clamp(self.pitch_deg + self.pitch_rate_dps * dt, -60.0, 60.0)

        # Yaw axis: asymmetric thrust moment opposed by rudder effectiveness
        n1_diff = self.engine1_n1 - self.engine2_n1
        yaw_accel = (
            (0.13 * n1_diff)
            - (20.0 * dynamic_scale * rud)
            - (2.6 * self.yaw_rate_dps)
            + (0.45 * math.sin(roll_rad))
        )
        self.yaw_rate_dps = _clamp(self.yaw_rate_dps + yaw_accel * dt, -45.0, 45.0)
        self.yaw_deg = (self.yaw_deg + self.yaw_rate_dps * dt) % 360.0

        # 3. Nonlinear aerodynamics with smooth stall saturation
        vs_fps = self.vertical_speed_fpm / 60.0
        gamma_rad = math.atan2(vs_fps, max(tas_fps, 60.0))
        gamma_deg = math.degrees(gamma_rad)
        self.aoa_deg = _clamp(self.pitch_deg - gamma_deg, -30.0, 35.0)

        # Lift coefficient: linear below 15 deg, stall saturation above
        stall_deg = 15.0
        if abs(self.aoa_deg) <= stall_deg:
            cl_aoa = 0.22 + 0.085 * self.aoa_deg
            stall_drag = 0.0
        else:
            excess = abs(self.aoa_deg) - stall_deg
            sign_aoa = 1.0 if self.aoa_deg >= 0.0 else -1.0
            cl_peak = 0.22 + 0.085 * stall_deg * sign_aoa
            cl_aoa = cl_peak * math.exp(-0.08 * excess)
            stall_drag = 0.04 * excess

        # Normalize lift relative to 1g cruise trim (CL_trim ~= 0.35 at 220 KIAS)
        v_ref_kts = 220.0
        q_ratio = (max(self.airspeed_kts, 60.0) / v_ref_kts) ** 2
        cl_trim = 0.35
        lift_g = (cl_aoa / cl_trim) * q_ratio * math.cos(roll_rad) * math.cos(pitch_rad)
        lift_g = float(np.clip(lift_g, -2.0, 3.0))

        # 4. Translational dynamics (vertical speed, altitude, airspeed)
        g_fps2 = 32.174
        vertical_accel_fps2 = (lift_g - 1.0) * g_fps2
        vs_fps_new = float(np.clip(vs_fps + vertical_accel_fps2 * dt, -140.0, 140.0))
        self.vertical_speed_fpm = vs_fps_new * 60.0

        self.altitude_ft += vs_fps_new * dt
        if self.altitude_ft < self.terrain_elevation_ft:
            self.altitude_ft = self.terrain_elevation_ft
            if self.vertical_speed_fpm < 0.0:
                self.vertical_speed_fpm = 0.0

        # Longitudinal thrust vs drag and pitch gravity component (in KIAS)
        avg_n1 = 0.5 * (self.engine1_n1 + self.engine2_n1)
        thrust_accel_kts = 0.10 * (avg_n1 - 22.0)
        parasitic_drag_kts = 5.5 * ((self.airspeed_kts / 240.0) ** 2)
        induced_drag_kts = 1.4 * (cl_aoa ** 2) + stall_drag
        gravity_kts = -15.0 * math.sin(pitch_rad)

        airspeed_dot = thrust_accel_kts - parasitic_drag_kts - induced_drag_kts + gravity_kts
        self.airspeed_kts = _clamp(self.airspeed_kts + airspeed_dot * dt, 75.0, 420.0)

        self.time_sec += dt
        return self.get_state()
