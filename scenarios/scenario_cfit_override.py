"""Scenario B: Destructive Pitch-Down Input & Low-Altitude CFIT Override."""

from __future__ import annotations

import sys
from pathlib import Path
from typing import Any, Dict

REPO_ROOT = Path(__file__).resolve().parent.parent
if str(REPO_ROOT) not in sys.path:
    sys.path.insert(0, str(REPO_ROOT))

from ai_python.pilot_monitor import PilotBehavioralMonitor
from sim_bridge.c_kernel_bridge import AlarmCode, CKernelBridge, SafetyState, TelemetryInput
from sim_bridge.fdm_interface import create_fdm


def run_scenario(prefer_jsbsim: bool = True, verbose: bool = True) -> Dict[str, Any]:
    """Run the CFIT override scenario and return verification metrics."""
    fdm = create_fdm(prefer_jsbsim=prefer_jsbsim, dt_sec=0.02)
    kernel = CKernelBridge(target_altitude_ft=3500.0)
    monitor = PilotBehavioralMonitor()

    state = fdm.reset(
        altitude_ft=3500.0,
        airspeed_kts=180.0,
        roll_deg=0.0,
        pitch_deg=1.5,
        terrain_elevation_ft=0.0,
        engine1_n1=78.0,
        engine2_n1=78.0,
    )

    dt = fdm.dt_sec
    max_steps = int(60.0 / dt)
    challenge_entered_t: float | None = None
    override_entered_t: float | None = None
    min_agl_ft = state.altitude_ft - state.terrain_elevation_ft
    min_pitch_deg = state.pitch_deg
    min_vs_fpm = state.vertical_speed_fpm
    cfit_alarm_triggered = False

    for step_idx in range(max_steps):
        t = step_idx * dt
        # Destructive full nose-down stick input sustained by impaired/panicked pilot
        stick_x = 0.0
        stick_y = -0.95
        heart_rate = 148.0

        diag = monitor.evaluate(
            roll_deg=state.roll_deg,
            pitch_deg=state.pitch_deg,
            altitude_ft=state.altitude_ft,
            terrain_elevation_ft=state.terrain_elevation_ft,
            vertical_speed_fpm=state.vertical_speed_fpm,
            engine1_n1=state.engine1_n1,
            engine2_n1=state.engine2_n1,
            pilot_heart_rate_bpm=heart_rate,
            stick_input_x=stick_x,
            stick_input_y=stick_y,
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
            stick_input_x=stick_x,
            stick_input_y=stick_y,
            fuel_cutoff_cmd_1=False,
            fuel_cutoff_cmd_2=False,
            challenge_ack=False,
            dt_sec=dt,
        )
        cmd = kernel.step(telemetry)

        agl_ft = state.altitude_ft - state.terrain_elevation_ft
        min_agl_ft = min(min_agl_ft, agl_ft)
        min_pitch_deg = min(min_pitch_deg, state.pitch_deg)
        min_vs_fpm = min(min_vs_fpm, state.vertical_speed_fpm)

        if cmd.active_alarm_code == AlarmCode.ALARM_CFIT_IMMINENT:
            cfit_alarm_triggered = True

        if cmd.current_state == SafetyState.STATE_CHALLENGE_PILOT and challenge_entered_t is None:
            challenge_entered_t = t
            if verbose:
                print(
                    f"[t={t:6.2f}s] CHALLENGE_PILOT (1.5s CFIT) | AGL={agl_ft:6.1f} ft | "
                    f"pitch={state.pitch_deg:5.1f} deg | VS={state.vertical_speed_fpm:6.0f} fpm | "
                    f"TTI={diag.tti_sec:4.1f} s"
                )

        if cmd.override_active and override_entered_t is None:
            override_entered_t = t
            if verbose:
                print(
                    f"[t={t:6.2f}s] AUTONOMOUS_RECOVERY | AGL={agl_ft:6.1f} ft | "
                    f"pitch={state.pitch_deg:5.1f} deg | VS={state.vertical_speed_fpm:6.0f} fpm | "
                    f"elev_cmd={cmd.elevator_cmd:+.2f}"
                )

        throttle_1 = cmd.throttle_1_cmd if cmd.override_active else 0.70
        throttle_2 = cmd.throttle_2_cmd if cmd.override_active else 0.70

        state = fdm.step(
            aileron_cmd=cmd.aileron_cmd,
            elevator_cmd=cmd.elevator_cmd,
            rudder_cmd=cmd.rudder_cmd,
            throttle_1_cmd=throttle_1,
            throttle_2_cmd=throttle_2,
            fuel_cutoff_1=cmd.safe_fuel_cutoff_1,
            fuel_cutoff_2=cmd.safe_fuel_cutoff_2,
        )

        # Stop once aircraft has cleanly pulled up and climbed back above 2,200 ft AGL
        if (
            override_entered_t is not None
            and (state.altitude_ft - state.terrain_elevation_ft) > 2200.0
            and state.vertical_speed_fpm > 500.0
        ):
            break

    challenge_duration = (
        (override_entered_t - challenge_entered_t)
        if (challenge_entered_t is not None and override_entered_t is not None)
        else None
    )

    results = {
        "backend": fdm.backend_name,
        "challenge_entered_t": challenge_entered_t,
        "override_entered_t": override_entered_t,
        "challenge_duration_sec": challenge_duration,
        "cfit_alarm_triggered": cfit_alarm_triggered,
        "min_agl_ft": min_agl_ft,
        "min_pitch_deg": min_pitch_deg,
        "min_vs_fpm": min_vs_fpm,
        "final_agl_ft": state.altitude_ft - state.terrain_elevation_ft,
        "final_pitch_deg": state.pitch_deg,
        "final_vs_fpm": state.vertical_speed_fpm,
    }

    if verbose:
        print(
            f"[END t={state.time_sec:6.2f}s] backend={results['backend']} | "
            f"min_AGL={min_agl_ft:.1f} ft | final_AGL={results['final_agl_ft']:.1f} ft | "
            f"min_pitch={min_pitch_deg:.1f} deg | min_VS={min_vs_fpm:.0f} fpm | "
            f"challenge_dur={challenge_duration:.2f} s"
        )

    return results


if __name__ == "__main__":
    summary = run_scenario(prefer_jsbsim=True, verbose=True)
    if not (
        summary["cfit_alarm_triggered"]
        and summary["override_entered_t"] is not None
        and summary["min_agl_ft"] > 0.0
        and summary["final_vs_fpm"] > 0.0
    ):
        raise SystemExit(1)
