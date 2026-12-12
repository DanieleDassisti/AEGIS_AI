"""Scenario A: Cruise Hypoxia & Pilot Incapacitation Recovery."""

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
    """Run the Cruise Hypoxia scenario and return verification metrics."""
    fdm = create_fdm(prefer_jsbsim=prefer_jsbsim, dt_sec=0.02)
    kernel = CKernelBridge(target_altitude_ft=10000.0)
    monitor = PilotBehavioralMonitor()

    state = fdm.reset(
        altitude_ft=32000.0,
        airspeed_kts=280.0,
        roll_deg=0.0,
        pitch_deg=1.5,
        terrain_elevation_ft=0.0,
        engine1_n1=82.0,
        engine2_n1=82.0,
    )

    dt = fdm.dt_sec
    max_steps = int(600.0 / dt)
    challenge_entered_t: float | None = None
    override_entered_t: float | None = None
    peak_roll_deg = 0.0
    max_risk_score = 0.0
    seen_tachycardia = False
    seen_bradycardia = False
    stabilized_steps = 0

    for step_idx in range(max_steps):
        t = step_idx * dt

        # Simulated pilot physiological profile during acute hypoxia:
        # 0-8s: tachycardia (>135 bpm); 8s+: severe bradycardia (<45 bpm) + stick inactivity
        if t < 4.0:
            heart_rate = 95.0 + 12.0 * t
        elif t < 10.0:
            heart_rate = 144.0
            seen_tachycardia = True
        else:
            heart_rate = max(38.0, 144.0 - 22.0 * (t - 10.0))
            if heart_rate < 45.0:
                seen_bradycardia = True

        stick_x = 0.0
        stick_y = 0.0

        # Uncommanded roll upset during incapacitation before recovery engages
        if hasattr(fdm, "set_disturbance"):
            if 5.0 <= t and override_entered_t is None:
                fdm.set_disturbance(roll_disturbance_dps2=8.5)
            else:
                fdm.set_disturbance(roll_disturbance_dps2=0.0)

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
        max_risk_score = max(max_risk_score, diag.risk_score)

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

        if abs(state.roll_deg) > peak_roll_deg:
            peak_roll_deg = abs(state.roll_deg)

        if cmd.current_state == SafetyState.STATE_CHALLENGE_PILOT and challenge_entered_t is None:
            challenge_entered_t = t
            if verbose:
                print(
                    f"[t={t:6.2f}s] CHALLENGE_PILOT | alt={state.altitude_ft:7.1f} ft | "
                    f"roll={state.roll_deg:5.1f} deg | HR={heart_rate:5.1f} bpm | "
                    f"risk={diag.risk_score:.2f} | {diag.explanation}"
                )

        if cmd.override_active and override_entered_t is None:
            override_entered_t = t
            if verbose:
                print(
                    f"[t={t:6.2f}s] AUTONOMOUS_RECOVERY | alt={state.altitude_ft:7.1f} ft | "
                    f"roll={state.roll_deg:5.1f} deg | alarm={AlarmCode(cmd.active_alarm_code).name}"
                )

        if cmd.override_active:
            throttle_1 = cmd.throttle_1_cmd
            throttle_2 = cmd.throttle_2_cmd
        else:
            throttle_1 = 0.75
            throttle_2 = 0.75

        state = fdm.step(
            aileron_cmd=cmd.aileron_cmd,
            elevator_cmd=cmd.elevator_cmd,
            rudder_cmd=cmd.rudder_cmd,
            throttle_1_cmd=throttle_1,
            throttle_2_cmd=throttle_2,
            fuel_cutoff_1=cmd.safe_fuel_cutoff_1,
            fuel_cutoff_2=cmd.safe_fuel_cutoff_2,
        )

        # Check stabilization at breathable altitude (10,000 ft +/- 300 ft, wings level)
        if (
            override_entered_t is not None
            and 9700.0 <= state.altitude_ft <= 10300.0
            and abs(state.roll_deg) < 2.0
            and abs(state.vertical_speed_fpm) < 400.0
        ):
            stabilized_steps += 1
            if stabilized_steps >= int(5.0 / dt):
                break
        else:
            stabilized_steps = 0

    results = {
        "backend": fdm.backend_name,
        "challenge_entered_t": challenge_entered_t,
        "override_entered_t": override_entered_t,
        "peak_roll_deg": peak_roll_deg,
        "final_altitude_ft": state.altitude_ft,
        "final_roll_deg": state.roll_deg,
        "final_vs_fpm": state.vertical_speed_fpm,
        "max_risk_score": max_risk_score,
        "seen_tachycardia": seen_tachycardia,
        "seen_bradycardia": seen_bradycardia,
        "stabilized_at_10k": stabilized_steps >= int(5.0 / dt),
    }

    if verbose:
        print(
            f"[END t={state.time_sec:6.2f}s] backend={results['backend']} | "
            f"alt={results['final_altitude_ft']:.1f} ft | roll={results['final_roll_deg']:.2f} deg | "
            f"VS={results['final_vs_fpm']:.0f} fpm | peak_roll={peak_roll_deg:.1f} deg | "
            f"stabilized_10k={results['stabilized_at_10k']}"
        )

    return results


if __name__ == "__main__":
    summary = run_scenario(prefer_jsbsim=True, verbose=True)
    if not (
        summary["challenge_entered_t"] is not None
        and summary["override_entered_t"] is not None
        and summary["peak_roll_deg"] > 25.0
        and summary["stabilized_at_10k"]
    ):
        raise SystemExit(1)
