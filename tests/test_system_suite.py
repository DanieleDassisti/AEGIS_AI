"""System-wide integration tests for ctypes ABI, AI monitor, scenarios, and OPSEC audit."""

from __future__ import annotations

import subprocess
import sys
from pathlib import Path

REPO_ROOT = Path(__file__).resolve().parent.parent
if str(REPO_ROOT) not in sys.path:
    sys.path.insert(0, str(REPO_ROOT))

from ai_python.pilot_monitor import PilotBehavioralMonitor
from scenarios.scenario_engine_panic import run_scenario as run_engine_panic
from scenarios.scenario_hypoxia import run_scenario as run_hypoxia
from sim_bridge.c_kernel_bridge import CKernelBridge
from sim_bridge.fdm_interface import create_fdm


def test_fdm_fallback_factory() -> None:
    fdm = create_fdm(prefer_jsbsim=False)
    state = fdm.reset(altitude_ft=10000.0, airspeed_kts=240.0)
    assert state.altitude_ft == 10000.0
    next_state = fdm.step(0.0, 0.0, 0.0)
    assert next_state.time_sec > 0.0


def test_pilot_monitor_diagnostics() -> None:
    monitor = PilotBehavioralMonitor()
    report = monitor.evaluate(
        roll_deg=30.0,
        pitch_deg=-20.0,
        altitude_ft=800.0,
        terrain_elevation_ft=0.0,
        vertical_speed_fpm=-4200.0,
        engine1_n1=80.0,
        engine2_n1=80.0,
        pilot_heart_rate_bpm=148.0,
        stick_input_x=0.0,
        stick_input_y=-0.95,
        dt_sec=0.02,
    )
    assert report.risk_score >= 0.80
    assert report.risk_level == "CRITICAL"
    assert report.biometric_anomaly is True
    assert report.panic_pattern_detected is True
    assert "terrain closure" in report.explanation.lower()


def test_kernel_bridge_initializes() -> None:
    kernel = CKernelBridge(target_altitude_ft=10000.0)
    assert kernel.ctx.initialized is True


def test_closed_loop_hypoxia_scenario() -> None:
    result = run_hypoxia(prefer_jsbsim=False, verbose=False)
    assert result["seen_tachycardia"] is True
    assert result["seen_bradycardia"] is True
    assert result["peak_roll_deg"] > 25.0
    assert result["challenge_entered_t"] is not None
    assert result["override_entered_t"] is not None
    assert result["stabilized_at_10k"] is True
    assert 9700.0 <= result["final_altitude_ft"] <= 10300.0
    assert abs(result["final_roll_deg"]) < 2.0


def test_closed_loop_engine_panic_scenario() -> None:
    result = run_engine_panic(prefer_jsbsim=False, verbose=False)
    assert result["lockout_triggered"] is True
    assert result["final_engine1_n1"] > 80.0
    assert result["final_engine2_n1"] < 20.0
    assert result["max_rudder_comp"] > 0.45
    assert result["max_yaw_rate_after_comp"] < 2.0


def test_security_audit_passes() -> None:
    audit_script = REPO_ROOT / "scripts" / "security_audit.py"
    proc = subprocess.run(
        [sys.executable, str(audit_script)],
        cwd=str(REPO_ROOT),
        capture_output=True,
        text=True,
        check=False,
    )
    assert proc.returncode == 0, f"Security audit failed:\n{proc.stdout}\n{proc.stderr}"
