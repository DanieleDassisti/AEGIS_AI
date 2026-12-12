"""Closed-loop integration test for Scenario B (CFIT override & recovery)."""

from __future__ import annotations

import sys
from pathlib import Path

REPO_ROOT = Path(__file__).resolve().parent.parent
if str(REPO_ROOT) not in sys.path:
    sys.path.insert(0, str(REPO_ROOT))

from scenarios.scenario_cfit_override import run_scenario


def test_closed_loop_cfit_recovery() -> None:
    """Verify CFIT detection (TTI < 12s), 1.5s challenge, autonomous pull-up, and AGL > 0."""
    result = run_scenario(prefer_jsbsim=False, verbose=False)

    assert result["cfit_alarm_triggered"] is True
    assert result["challenge_entered_t"] is not None
    assert result["override_entered_t"] is not None
    assert result["challenge_duration_sec"] is not None
    assert 1.4 <= result["challenge_duration_sec"] <= 1.7
    assert result["min_pitch_deg"] <= -18.0
    assert result["min_vs_fpm"] <= -3500.0
    assert result["min_agl_ft"] > 100.0
    assert result["final_vs_fpm"] > 500.0
    assert result["final_pitch_deg"] > 5.0


if __name__ == "__main__":
    test_closed_loop_cfit_recovery()
    print("Scenario B closed-loop CFIT recovery test PASSED.")
