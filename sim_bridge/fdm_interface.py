"""Unified Flight Dynamics Model factory supporting JSBSim with 6-DOF fallback."""

from __future__ import annotations

import logging
from typing import Any, Protocol

from .fallback_fdm import FDMState, Simplified6DOFFDM

logger = logging.getLogger(__name__)


class FDMBackend(Protocol):
    """Common interface implemented by JSBSim and Simplified6DOFFDM backends."""

    backend_name: str
    dt_sec: float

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
    ) -> FDMState: ...

    def step(
        self,
        aileron_cmd: float,
        elevator_cmd: float,
        rudder_cmd: float,
        throttle_1_cmd: float = 0.75,
        throttle_2_cmd: float = 0.75,
        fuel_cutoff_1: bool = False,
        fuel_cutoff_2: bool = False,
        dt_sec: float | None = None,
    ) -> FDMState: ...

    def inject_engine_failure(self, engine_id: int) -> None: ...


class JSBSimFDM:
    """Adapter wrapping JSBSim FDMExec to match the Simplified6DOFFDM interface."""

    backend_name: str = "JSBSim"

    def __init__(self, jsbsim_module: Any, aircraft_model: str = "737", dt_sec: float = 0.02) -> None:
        self._jsbsim = jsbsim_module
        self.dt_sec = float(dt_sec)
        self._fdm = self._jsbsim.FGFDMExec(None)
        self._fdm.set_dt(self.dt_sec)
        self._aircraft_model = aircraft_model
        if not self._fdm.load_model(aircraft_model):
            raise RuntimeError(f"JSBSim failed to load aircraft model '{aircraft_model}'")
        self._terrain_elevation_ft = 0.0
        self._engine1_failed = False
        self._engine2_failed = False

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
        self._terrain_elevation_ft = float(terrain_elevation_ft)
        self._engine1_failed = False
        self._engine2_failed = False

        self._fdm["ic/h-sl-ft"] = float(altitude_ft)
        self._fdm["ic/vc-kts"] = float(airspeed_kts)
        self._fdm["ic/phi-deg"] = float(roll_deg)
        self._fdm["ic/theta-deg"] = float(pitch_deg)
        self._fdm["ic/psi-true-deg"] = float(yaw_deg)
        self._fdm["propulsion/engine[0]/set-running"] = 1 if engine1_n1 > 15.0 else 0
        self._fdm["propulsion/engine[1]/set-running"] = 1 if engine2_n1 > 15.0 else 0
        self._fdm.run_ic()
        return self._read_state()

    def inject_engine_failure(self, engine_id: int) -> None:
        if engine_id == 1:
            self._engine1_failed = True
            self._fdm["propulsion/engine[0]/set-running"] = 0
        elif engine_id == 2:
            self._engine2_failed = True
            self._fdm["propulsion/engine[1]/set-running"] = 0
        else:
            raise ValueError(f"Invalid engine_id {engine_id}; expected 1 or 2.")

    def _read_state(self) -> FDMState:
        return FDMState(
            time_sec=float(self._fdm["simulation/sim-time-sec"]),
            roll_deg=float(self._fdm["attitude/phi-deg"]),
            pitch_deg=float(self._fdm["attitude/theta-deg"]),
            yaw_deg=float(self._fdm["attitude/psi-deg"]),
            altitude_ft=float(self._fdm["position/h-sl-ft"]),
            terrain_elevation_ft=self._terrain_elevation_ft,
            airspeed_kts=float(self._fdm["velocities/vc-kts"]),
            vertical_speed_fpm=float(self._fdm["velocities/h-dot-fps"]) * 60.0,
            engine1_n1=12.0 if self._engine1_failed else float(self._fdm["propulsion/engine[0]/n1"]),
            engine2_n1=12.0 if self._engine2_failed else float(self._fdm["propulsion/engine[1]/n1"]),
            roll_rate_dps=float(self._fdm["velocities/p-rad_sec"]) * 57.2957795,
            pitch_rate_dps=float(self._fdm["velocities/q-rad_sec"]) * 57.2957795,
            yaw_rate_dps=float(self._fdm["velocities/r-rad_sec"]) * 57.2957795,
            aoa_deg=float(self._fdm["aero/alpha-deg"]),
        )

    def step(
        self,
        aileron_cmd: float,
        elevator_cmd: float,
        rudder_cmd: float,
        throttle_1_cmd: float = 0.75,
        throttle_2_cmd: float = 0.75,
        fuel_cutoff_1: bool = False,
        fuel_cutoff_2: bool = False,
        dt_sec: float | None = None,
    ) -> FDMState:
        if dt_sec is not None:
            self._fdm.set_dt(float(dt_sec))
        self._fdm["fcs/aileron-cmd-norm"] = float(aileron_cmd)
        self._fdm["fcs/elevator-cmd-norm"] = float(-elevator_cmd)
        self._fdm["fcs/rudder-cmd-norm"] = float(rudder_cmd)
        self._fdm["fcs/throttle-cmd-norm[0]"] = 0.0 if (fuel_cutoff_1 or self._engine1_failed) else float(throttle_1_cmd)
        self._fdm["fcs/throttle-cmd-norm[1]"] = 0.0 if (fuel_cutoff_2 or self._engine2_failed) else float(throttle_2_cmd)
        self._fdm.run()
        return self._read_state()


def create_fdm(
    prefer_jsbsim: bool = True,
    dt_sec: float = 0.02,
    aircraft_model: str = "737",
) -> FDMBackend:
    """
    Create a physics backend. Uses JSBSim when requested and available;
    otherwise seamlessly falls back to Simplified6DOFFDM.
    """
    if prefer_jsbsim:
        try:
            import jsbsim  # type: ignore[import-not-found]

            return JSBSimFDM(jsbsim, aircraft_model=aircraft_model, dt_sec=dt_sec)
        except Exception as exc:
            logger.info("JSBSim unavailable (%s); falling back to Simplified6DOFFDM.", exc)

    return Simplified6DOFFDM(dt_sec=dt_sec)
