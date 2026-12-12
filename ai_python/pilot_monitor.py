"""Pilot behavioral/biometric anomaly monitor and dynamic risk scorer."""

from __future__ import annotations

from dataclasses import dataclass, field
from typing import Dict, List


@dataclass
class DiagnosticReport:
    """Rule-based diagnostic summary for crew alerting and telemetry logs."""

    risk_score: float
    risk_level: str
    agl_ft: float
    tti_sec: float
    inactivity_sec: float
    biometric_anomaly: bool
    panic_pattern_detected: bool
    factors: Dict[str, float] = field(default_factory=dict)
    recommended_action: str = "MONITOR"
    explanation: str = ""


class PilotBehavioralMonitor:
    """
    Continuous pilot behavioral and biometric risk monitor.

    Computes a bounded Dynamic Risk Score [0.0, 1.0] and readable diagnostic
    reasons from flight telemetry, stick activity, and heart-rate trends.
    """

    def __init__(self, stick_deadband: float = 0.01) -> None:
        self._stick_deadband = float(stick_deadband)
        self._inactivity_sec = 0.0
        self._prev_heart_rate = 75.0

    def reset(self) -> None:
        """Reset stateful monitoring accumulators."""
        self._inactivity_sec = 0.0
        self._prev_heart_rate = 75.0

    def evaluate(
        self,
        roll_deg: float,
        pitch_deg: float,
        altitude_ft: float,
        terrain_elevation_ft: float,
        vertical_speed_fpm: float,
        engine1_n1: float,
        engine2_n1: float,
        pilot_heart_rate_bpm: float,
        stick_input_x: float,
        stick_input_y: float,
        fuel_cutoff_cmd_1: bool = False,
        fuel_cutoff_cmd_2: bool = False,
        dt_sec: float = 0.02,
    ) -> DiagnosticReport:
        """Compute sub-risk factors, composite dynamic risk score, and diagnostic summary."""
        dt = max(0.001, float(dt_sec))
        agl_ft = float(altitude_ft - terrain_elevation_ft)

        # 1. Stick inactivity tracking
        inactive = (
            abs(stick_input_x) < self._stick_deadband
            and abs(stick_input_y) < self._stick_deadband
        )
        if inactive:
            self._inactivity_sec += dt
        else:
            self._inactivity_sec = 0.0
        inactivity_risk = min(1.0, self._inactivity_sec / 15.0)

        # 2. Biometric anomaly detection (tachycardia > 135 bpm, bradycardia < 45 bpm, or sharp drop)
        hr_drop_rate = (self._prev_heart_rate - pilot_heart_rate_bpm) / dt
        self._prev_heart_rate = float(pilot_heart_rate_bpm)

        tachycardia = pilot_heart_rate_bpm > 135.0
        bradycardia = pilot_heart_rate_bpm < 45.0
        biometric_anomaly = tachycardia or bradycardia
        if bradycardia:
            biometric_risk = 1.0
        elif tachycardia:
            biometric_risk = min(1.0, 0.55 + (pilot_heart_rate_bpm - 135.0) / 50.0)
        elif hr_drop_rate > 15.0:
            biometric_risk = 0.5
        else:
            biometric_risk = 0.0

        # 3. Attitude envelope risk
        roll_ratio = abs(roll_deg) / 35.0
        pitch_ratio = abs(pitch_deg) / 25.0
        attitude_risk = min(1.0, max(roll_ratio, pitch_ratio))

        # 4. CFIT / Time-to-Impact (TTI) risk
        if vertical_speed_fpm < -300.0:
            tti_sec = max(0.0, agl_ft * 60.0 / (-vertical_speed_fpm))
        else:
            tti_sec = 9999.0

        if tti_sec < 12.0 and agl_ft < 5000.0 and vertical_speed_fpm < -800.0:
            cfit_risk = 1.0
        elif tti_sec < 25.0 and agl_ft < 5000.0 and vertical_speed_fpm < -800.0:
            cfit_risk = max(0.0, min(1.0, (25.0 - tti_sec) / 13.0))
        else:
            cfit_risk = 0.0

        # 5. Propulsion & panic-action risk
        n1_diff = abs(engine1_n1 - engine2_n1)
        propulsion_risk = min(1.0, n1_diff / 80.0)
        panic_cutoff = (
            (fuel_cutoff_cmd_1 and engine1_n1 >= 40.0 and engine2_n1 < 35.0)
            or (fuel_cutoff_cmd_2 and engine2_n1 >= 40.0 and engine1_n1 < 35.0)
        )
        panic_sustained_dive = (stick_input_y <= -0.80 and agl_ft < 4000.0 and vertical_speed_fpm < -2500.0)
        panic_pattern = panic_cutoff or panic_sustained_dive
        if panic_cutoff:
            propulsion_risk = 1.0

        # Weighted fusion + dominant hazard floor so critical hazards never dilute
        weighted_score = (
            0.22 * inactivity_risk
            + 0.23 * biometric_risk
            + 0.20 * attitude_risk
            + 0.25 * cfit_risk
            + 0.10 * propulsion_risk
        )
        dominant_hazard = max(cfit_risk, 1.0 if panic_cutoff else 0.0, 0.85 * min(inactivity_risk, biometric_risk))
        risk_score = round(min(1.0, max(weighted_score, dominant_hazard)), 4)

        if risk_score >= 0.80:
            risk_level = "CRITICAL"
            recommended_action = "CHALLENGE_OR_AUTONOMOUS_RECOVERY"
        elif risk_score >= 0.55:
            risk_level = "HIGH"
            recommended_action = "WARNING_AND_ENVELOPE_GUARD"
        elif risk_score >= 0.30:
            risk_level = "ELEVATED"
            recommended_action = "ADVISORY_CREW_PROMPT"
        else:
            risk_level = "NOMINAL"
            recommended_action = "MONITOR"

        reasons: List[str] = []
        if panic_cutoff:
            reasons.append("Erroneous fuel-cutoff command on healthy engine during single-engine failure")
        if cfit_risk >= 0.6:
            reasons.append(f"Imminent terrain closure (AGL={agl_ft:.0f} ft, TTI={tti_sec:.1f} s, VS={vertical_speed_fpm:.0f} fpm)")
        if self._inactivity_sec >= 5.0:
            reasons.append(f"Flight control inactivity={self._inactivity_sec:.1f} s")
        if bradycardia:
            reasons.append(f"Severe bradycardia/incapacitation risk (HR={pilot_heart_rate_bpm:.0f} bpm)")
        elif tachycardia:
            reasons.append(f"Severe tachycardia/stress (HR={pilot_heart_rate_bpm:.0f} bpm)")
        if abs(roll_deg) > 25.0 or pitch_deg < -15.0 or pitch_deg > 25.0:
            reasons.append(f"Excessive attitude (roll={roll_deg:.1f} deg, pitch={pitch_deg:.1f} deg)")
        if n1_diff > 20.0:
            reasons.append(f"Asymmetric thrust (Eng1={engine1_n1:.1f}%, Eng2={engine2_n1:.1f}%)")

        explanation = "; ".join(reasons) if reasons else "All flight and crew parameters within nominal envelope."

        return DiagnosticReport(
            risk_score=risk_score,
            risk_level=risk_level,
            agl_ft=agl_ft,
            tti_sec=tti_sec,
            inactivity_sec=self._inactivity_sec,
            biometric_anomaly=biometric_anomaly,
            panic_pattern_detected=panic_pattern,
            factors={
                "inactivity": round(inactivity_risk, 3),
                "biometric": round(biometric_risk, 3),
                "attitude": round(attitude_risk, 3),
                "cfit": round(cfit_risk, 3),
                "propulsion": round(propulsion_risk, 3),
            },
            recommended_action=recommended_action,
            explanation=explanation,
        )
