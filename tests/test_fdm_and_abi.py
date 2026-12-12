"""Unit tests for 6-DOF fallback physics, JSBSim factory fallback, ctypes ABI, and blackbox logger."""

from __future__ import annotations

import ctypes
import math
import sys
from pathlib import Path

import pytest

REPO_ROOT = Path(__file__).resolve().parent.parent
if str(REPO_ROOT) not in sys.path:
    sys.path.insert(0, str(REPO_ROOT))

from ai_python.blackbox_logger import BlackboxRecorder
from ai_python.pilot_monitor import PilotBehavioralMonitor
from sim_bridge.c_kernel_bridge import (
    AlarmCode,
    CKernelBridge,
    ControlOutput,
    SafetyContext,
    SafetyState,
    TelemetryInput,
)
from sim_bridge.fallback_fdm import Simplified6DOFFDM
from sim_bridge.fdm_interface import create_fdm


def test_ctypes_struct_alignment_and_fields() -> None:
    assert ctypes.sizeof(TelemetryInput) >= 13 * 4 + 3
    assert ctypes.sizeof(ControlOutput) >= 7 * 4 + 3
    assert ctypes.sizeof(SafetyContext) >= 7 * 4 + 1


def test_fdm_stall_saturation_and_spool_dynamics() -> None:
    fdm = Simplified6DOFFDM(dt_sec=0.02)
    fdm.reset(altitude_ft=10000.0, airspeed_kts=105.0, pitch_deg=1.5, engine1_n1=90.0, engine2_n1=90.0)

    # Pull nose high at low airspeed and idle thrust to exercise stall saturation (>15 deg AoA)
    peak_aoa = 0.0
    for _ in range(200):
        state = fdm.step(aileron_cmd=0.0, elevator_cmd=1.0, rudder_cmd=0.0, throttle_1_cmd=0.0, throttle_2_cmd=0.0)
        peak_aoa = max(peak_aoa, state.aoa_deg)
    assert math.isfinite(state.altitude_ft)
    assert math.isfinite(state.airspeed_kts)
    assert peak_aoa > 15.0

    # Inject Engine 1 failure and verify first-order N1 decay toward ~12%
    fdm.inject_engine_failure(1)
    for _ in range(250):
        state = fdm.step(aileron_cmd=0.0, elevator_cmd=0.0, rudder_cmd=0.0, throttle_1_cmd=0.9, throttle_2_cmd=0.9)
    assert state.engine1_n1 < 15.0
    assert state.engine2_n1 > 85.0
    assert abs(state.yaw_rate_dps) > 1.0  # Uncompensated asymmetric thrust induces yaw


def test_fdm_invalid_engine_id_raises() -> None:
    fdm = Simplified6DOFFDM()
    with pytest.raises(ValueError):
        fdm.inject_engine_failure(3)


def test_create_fdm_prefers_jsbsim_or_falls_back() -> None:
    fdm = create_fdm(prefer_jsbsim=True)
    assert fdm.backend_name in ("JSBSim", "Simplified6DOFFDM")


def test_kernel_bridge_dict_input_and_reset() -> None:
    kernel = CKernelBridge(target_altitude_ft=10000.0)
    out = kernel.step(
        {
            "roll_deg": 0.0,
            "pitch_deg": 1.5,
            "yaw_deg": 0.0,
            "altitude_ft": 8000.0,
            "terrain_elevation_ft": 0.0,
            "airspeed_kts": 210.0,
            "vertical_speed_fpm": 0.0,
            "engine1_n1": 92.0,
            "engine2_n1": 12.0,
            "pilot_heart_rate_bpm": 120.0,
            "stick_input_x": 0.0,
            "stick_input_y": 0.0,
            "fuel_cutoff_cmd_1": True,
            "fuel_cutoff_cmd_2": False,
            "challenge_ack": False,
            "dt_sec": 0.02,
        }
    )
    assert out.current_state == SafetyState.STATE_WARNING
    assert out.active_alarm_code == AlarmCode.ALARM_ENGINE_PANIC_LOCKOUT
    assert out.safe_fuel_cutoff_1 is False

    kernel.reset()
    assert kernel.ctx.state == SafetyState.STATE_NORMAL


def test_blackbox_recorder_writes_json(tmp_path: Path) -> None:
    monitor = PilotBehavioralMonitor()
    diag = monitor.evaluate(
        roll_deg=0.0,
        pitch_deg=1.5,
        altitude_ft=10000.0,
        terrain_elevation_ft=0.0,
        vertical_speed_fpm=0.0,
        engine1_n1=82.0,
        engine2_n1=82.0,
        pilot_heart_rate_bpm=75.0,
        stick_input_x=0.05,
        stick_input_y=0.0,
    )
    recorder = BlackboxRecorder("unit_test_trace", "Simplified6DOFFDM")
    recorder.record_step(
        time_sec=0.02,
        telemetry={"altitude_ft": 10000.0},
        control={"override_active": False},
        diagnostic=diag,
    )
    saved = recorder.save(output_dir=tmp_path)
    assert saved.is_file()
    content = saved.read_text(encoding="utf-8")
    assert '"scenario": "unit_test_trace"' in content
