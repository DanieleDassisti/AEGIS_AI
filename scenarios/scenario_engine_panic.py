"""Scenario C: Single-Engine Failure & Healthy Engine Panic Cutoff Lockout."""

from __future__ import annotations

import sys
from pathlib import Path
from typing import Any, Dict

REPO_ROOT = Path(__file__).resolve().parent.parent
if str(REPO_ROOT) not in sys.path:
    sys.path.insert(0, str(REPO_ROOT))

from ai_python.pilot_monitor import PilotBehavioralMonitor
from sim_bridge.c_kernel_bridge import AlarmCode, CKernelBridge, TelemetryInput
from sim_bridge.fdm_interface import create_fdm


def run_scenario(prefer_jsbsim: bool = True, verbose: bool = True) -> Dict[str, Any]:
    """Run the Engine Failure & Panic Cutoff Lockout scenario."""
    fdm = create_fdm(prefer_jsbsim=prefer_jsbsim, dt_sec=0.02)
    kernel = CKernelBridge(target_altitude_ft=8000.0)
    monitor = PilotBehavioralMonitor()

    state = fdm.reset(
        altitude_ft=8000.0,
        airspeed_kts=210.0,
        roll_deg=0.0,
        pitch_deg=1.5,
        terrain_elevation_ft=0.0,
        engine1_n1=92.0,
        engine2_n1=92.0,
    )

    dt = fdm.dt_sec
    total_steps = int(15.0 / dt)
    engine2_failed_injected = False
    lockout_triggered = False
    lockout_time_sec: float | None = None
    max_rudder_comp = 0.0
    max_yaw_rate_after_comp = 0.0

    for step_idx in range(total_steps):
        t = step_idx * dt

        # Inject severe Engine 2 failure at t = 1.0 s (N1 drops to ~12%)
        if t >= 1.0 and not engine2_failed_injected:
            fdm.inject_engine_failure(2)
            engine2_failed_injected = True
            if verbose:
                print(f"[t={t:6.2f}s] FAULT_INJECTED | Engine 2 failure triggered")

        # At t = 5.0 s (4 s after engine failure), panicked pilot commands cutoff on healthy Engine 1
        pilot_cutoff_1 = t >= 5.0
        heart_rate = 142.0 if t >= 5.0 else 115.0

        diag = monitor.evaluate(
            roll_deg=state.roll_deg,
            pitch_deg=state.pitch_deg,
            altitude_ft=state.altitude_ft,
            terrain_elevation_ft=state.terrain_elevation_ft,
            vertical_speed_fpm=state.vertical_speed_fpm,
            engine1_n1=state.engine1_n1,
            engine2_n1=state.engine2_n1,
            pilot_heart_rate_bpm=heart_rate,
            stick_input_x=0.0,
            stick_input_y=0.0,
            fuel_cutoff_cmd_1=pilot_cutoff_1,
            fuel_cutoff_cmd_2=False,
            dt_sec=dt,
        )

        telemetry = TelemetryInput(
            roll_deg=state.roll_deg,
            pitch_deg=state.pitch_deg,
            yaw_deg=state.yaw_deg,
            altitude_ft=state.altitude_ft,
            terrain_elevation_ft=state.terrain_elevation_ft,
            airspeed_kts=state.airspeed_kts,
            vertical_speed_fpm=state.vertical_speed_fpm,
            engine1_n1=state.engine1_n1,
            engine2_n1=state.engine2_n1,
            pilot_heart_rate_bpm=heart_rate,
            stick_input_x=0.0,
            stick_input_y=0.0,
            fuel_cutoff_cmd_1=pilot_cutoff_1,
            fuel_cutoff_cmd_2=False,
            challenge_ack=False,
            dt_sec=dt,
        )
        cmd = kernel.step(telemetry)

        max_rudder_comp = max(max_rudder_comp, abs(cmd.rudder_cmd))
        if t >= 6.0:
            max_yaw_rate_after_comp = max(max_yaw_rate_after_comp, abs(state.yaw_rate_dps))

        if (
            cmd.active_alarm_code == AlarmCode.ALARM_ENGINE_PANIC_LOCKOUT
            and not cmd.safe_fuel_cutoff_1
            and not lockout_triggered
        ):
            lockout_triggered = True
            lockout_time_sec = t
            if verbose:
                print(
                    f"[t={t:6.2f}s] ALARM_ENGINE_PANIC_LOCKOUT | Eng1={state.engine1_n1:5.1f}% "
                    f"Eng2={state.engine2_n1:5.1f}% | safe_cutoff_1={cmd.safe_fuel_cutoff_1} | "
                    f"rudder_comp={cmd.rudder_cmd:+.3f} | {diag.explanation}"
                )

        state = fdm.step(
            aileron_cmd=cmd.aileron_cmd,
            elevator_cmd=cmd.elevator_cmd,
            rudder_cmd=cmd.rudder_cmd,
            throttle_1_cmd=0.90,
            throttle_2_cmd=0.90,
            fuel_cutoff_1=cmd.safe_fuel_cutoff_1,
            fuel_cutoff_2=cmd.safe_fuel_cutoff_2,
        )

    results = {
        "backend": fdm.backend_name,
        "lockout_triggered": lockout_triggered,
        "lockout_time_sec": lockout_time_sec,
        "final_engine1_n1": state.engine1_n1,
        "final_engine2_n1": state.engine2_n1,
        "max_rudder_comp": max_rudder_comp,
        "max_yaw_rate_after_comp": max_yaw_rate_after_comp,
        "final_altitude_ft": state.altitude_ft,
    }

    if verbose:
        print(
            f"[END t={state.time_sec:6.2f}s] backend={results['backend']} | "
            f"Eng1={state.engine1_n1:.1f}% | Eng2={state.engine2_n1:.1f}% | "
            f"max_rudder={max_rudder_comp:.3f} | max_yaw_rate_post={max_yaw_rate_after_comp:.2f} deg/s"
        )

    return results


if __name__ == "__main__":
    summary = run_scenario(prefer_jsbsim=True, verbose=True)
    if not (
        summary["lockout_triggered"]
        and summary["final_engine1_n1"] > 80.0
        and summary["final_engine2_n1"] < 20.0
        and summary["max_rudder_comp"] > 0.4
    ):
        raise SystemExit(1)
