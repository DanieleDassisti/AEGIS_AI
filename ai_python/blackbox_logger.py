"""Flight data and diagnostic telemetry recorder."""

from __future__ import annotations

import json
from dataclasses import asdict
from pathlib import Path
from typing import Any, Dict, List

from .pilot_monitor import DiagnosticReport

DEFAULT_BLACKBOX_DIR = Path(__file__).resolve().parent.parent / "blackbox_records"


class BlackboxRecorder:
    """In-memory flight telemetry recorder with JSON export."""

    def __init__(self, scenario_name: str, backend_name: str) -> None:
        self.scenario_name = scenario_name
        self.backend_name = backend_name
        self.records: List[Dict[str, Any]] = []

    def record_step(
        self,
        time_sec: float,
        telemetry: Dict[str, Any],
        control: Dict[str, Any],
        diagnostic: DiagnosticReport,
    ) -> None:
        """Append one simulation step snapshot."""
        self.records.append(
            {
                "time_sec": round(float(time_sec), 4),
                "telemetry": telemetry,
                "control": control,
                "diagnostic": asdict(diagnostic),
            }
        )

    def save(self, output_dir: Path | None = None) -> Path:
        """Persist recorded trace to a gitignored JSON file and return its path."""
        target_dir = output_dir if output_dir is not None else DEFAULT_BLACKBOX_DIR
        target_dir.mkdir(parents=True, exist_ok=True)
        out_path = target_dir / f"{self.scenario_name}.json"
        payload = {
            "scenario": self.scenario_name,
            "backend": self.backend_name,
            "sample_count": len(self.records),
            "frames": self.records,
        }
        out_path.write_text(json.dumps(payload, indent=2), encoding="utf-8")
        return out_path
