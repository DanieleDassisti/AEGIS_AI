"""Run all AEGIS-AI fault-injection scenarios and print a consolidated summary."""

from __future__ import annotations

import argparse
import sys
from pathlib import Path

REPO_ROOT = Path(__file__).resolve().parent.parent
if str(REPO_ROOT) not in sys.path:
    sys.path.insert(0, str(REPO_ROOT))

from scenarios.scenario_cfit_override import run_scenario as run_cfit
from scenarios.scenario_engine_panic import run_scenario as run_engine_panic
from scenarios.scenario_hypoxia import run_scenario as run_hypoxia


def main() -> int:
    parser = argparse.ArgumentParser(description="Execute all AEGIS-AI fault scenarios.")
    parser.add_argument(
        "--fallback-only",
        action="store_true",
        help="Force Simplified6DOFFDM instead of attempting JSBSim.",
    )
    parser.add_argument(
        "--quiet",
        action="store_true",
        help="Suppress per-event trace output and print only the summary.",
    )
    args = parser.parse_args()

    prefer_jsbsim = not args.fallback_only
    verbose = not args.quiet

    print("=== Scenario A: Cruise Hypoxia ===")
    hypoxia = run_hypoxia(prefer_jsbsim=prefer_jsbsim, verbose=verbose)
    hypoxia_ok = (
        hypoxia["challenge_entered_t"] is not None
        and hypoxia["override_entered_t"] is not None
        and hypoxia["peak_roll_deg"] > 25.0
        and hypoxia["stabilized_at_10k"]
    )

    print("\n=== Scenario B: Low-Altitude CFIT Override ===")
    cfit = run_cfit(prefer_jsbsim=prefer_jsbsim, verbose=verbose)
    cfit_ok = (
        cfit["cfit_alarm_triggered"]
        and cfit["override_entered_t"] is not None
        and cfit["min_agl_ft"] > 0.0
        and cfit["final_vs_fpm"] > 0.0
    )

    print("\n=== Scenario C: Engine Failure & Panic Cutoff Lockout ===")
    engine = run_engine_panic(prefer_jsbsim=prefer_jsbsim, verbose=verbose)
    engine_ok = (
        engine["lockout_triggered"]
        and engine["final_engine1_n1"] > 80.0
        and engine["final_engine2_n1"] < 20.0
        and engine["max_rudder_comp"] > 0.4
    )

    print("\n=== Summary ===")
    print(f"Scenario A (Hypoxia):      {'PASS' if hypoxia_ok else 'FAIL'} [{hypoxia['backend']}]")
    print(f"Scenario B (CFIT):         {'PASS' if cfit_ok else 'FAIL'} [{cfit['backend']}]")
    print(f"Scenario C (Engine Panic): {'PASS' if engine_ok else 'FAIL'} [{engine['backend']}]")

    return 0 if (hypoxia_ok and cfit_ok and engine_ok) else 1


if __name__ == "__main__":
    raise SystemExit(main())
