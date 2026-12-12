"""Cross-platform ctypes bridge to the compiled C11 deterministic safety kernel."""

from __future__ import annotations

import ctypes
import platform
from enum import IntEnum
from pathlib import Path
from typing import Mapping, Union


class SafetyState(IntEnum):
    """Deterministic FSM escalation levels matching core_c/include/safety_fsm.h."""

    STATE_NORMAL = 0
    STATE_ADVISORY = 1
    STATE_WARNING = 2
    STATE_CHALLENGE_PILOT = 3
    STATE_AUTONOMOUS_RECOVERY = 4


class AlarmCode(IntEnum):
    """Diagnostic alarm codes matching core_c/include/safety_fsm.h."""

    ALARM_NONE = 0
    ALARM_PILOT_INACTIVITY = 101
    ALARM_BIOMETRIC_ANOMALY = 102
    ALARM_EXCESSIVE_ATTITUDE = 201
    ALARM_CFIT_IMMINENT = 301
    ALARM_ENGINE_PANIC_LOCKOUT = 401


class TelemetryInput(ctypes.Structure):
    """1:1 ABI-aligned mirror of C struct TelemetryInput."""

    _fields_ = [
        ("roll_deg", ctypes.c_float),
        ("pitch_deg", ctypes.c_float),
        ("yaw_deg", ctypes.c_float),
        ("altitude_ft", ctypes.c_float),
        ("terrain_elevation_ft", ctypes.c_float),
        ("airspeed_kts", ctypes.c_float),
        ("vertical_speed_fpm", ctypes.c_float),
        ("engine1_n1", ctypes.c_float),
        ("engine2_n1", ctypes.c_float),
        ("pilot_heart_rate_bpm", ctypes.c_float),
        ("stick_input_x", ctypes.c_float),
        ("stick_input_y", ctypes.c_float),
        ("fuel_cutoff_cmd_1", ctypes.c_bool),
        ("fuel_cutoff_cmd_2", ctypes.c_bool),
        ("challenge_ack", ctypes.c_bool),
        ("dt_sec", ctypes.c_float),
    ]


class ControlOutput(ctypes.Structure):
    """1:1 ABI-aligned mirror of C struct ControlOutput."""

    _fields_ = [
        ("aileron_cmd", ctypes.c_float),
        ("elevator_cmd", ctypes.c_float),
        ("rudder_cmd", ctypes.c_float),
        ("throttle_1_cmd", ctypes.c_float),
        ("throttle_2_cmd", ctypes.c_float),
        ("safe_fuel_cutoff_1", ctypes.c_bool),
        ("safe_fuel_cutoff_2", ctypes.c_bool),
        ("override_active", ctypes.c_bool),
        ("current_state", ctypes.c_int32),
        ("active_alarm_code", ctypes.c_int32),
    ]


class SafetyContext(ctypes.Structure):
    """1:1 ABI-aligned mirror of C struct SafetyContext."""

    _fields_ = [
        ("state", ctypes.c_int32),
        ("challenge_timer_sec", ctypes.c_float),
        ("inactivity_timer_sec", ctypes.c_float),
        ("prev_roll_err", ctypes.c_float),
        ("prev_pitch_err", ctypes.c_float),
        ("pitch_integral", ctypes.c_float),
        ("target_altitude_ft", ctypes.c_float),
        ("initialized", ctypes.c_bool),
    ]


def find_shared_library(repo_root: Path | None = None) -> Path:
    """Locate the compiled libaegis_core shared library relative to repository root."""
    root = repo_root if repo_root is not None else Path(__file__).resolve().parent.parent
    system = platform.system()

    if system == "Windows":
        candidate_names = ("aegis_core.dll", "libaegis_core.dll")
    elif system == "Darwin":
        candidate_names = ("libaegis_core.dylib",)
    else:
        candidate_names = ("libaegis_core.so",)

    search_dirs = (
        root / "build",
        root / "build" / "Release",
        root / "build" / "Debug",
        root / "core_c" / "build",
        root / "core_c",
        root,
    )

    for directory in search_dirs:
        for name in candidate_names:
            candidate = directory / name
            if candidate.is_file():
                return candidate

    raise FileNotFoundError(
        "Compiled AEGIS-AI C safety kernel library not found. "
        "Build it with CMake (`cmake -B build && cmake --build build`) or gcc."
    )


class CKernelBridge:
    """Python ctypes wrapper around the deterministic C11 safety kernel."""

    def __init__(
        self,
        library_path: Path | str | None = None,
        target_altitude_ft: float = 10000.0,
    ) -> None:
        lib_path = Path(library_path) if library_path is not None else find_shared_library()
        self.library_path: Path = lib_path
        self._lib = ctypes.CDLL(str(lib_path))

        self._lib.safety_fsm_init.argtypes = [ctypes.POINTER(SafetyContext), ctypes.c_float]
        self._lib.safety_fsm_init.restype = None

        self._lib.safety_fsm_reset.argtypes = [ctypes.POINTER(SafetyContext)]
        self._lib.safety_fsm_reset.restype = None

        self._lib.safety_fsm_step.argtypes = [
            ctypes.POINTER(SafetyContext),
            ctypes.POINTER(TelemetryInput),
            ctypes.POINTER(ControlOutput),
        ]
        self._lib.safety_fsm_step.restype = ctypes.c_int32

        self.ctx = SafetyContext()
        self._lib.safety_fsm_init(ctypes.byref(self.ctx), ctypes.c_float(target_altitude_ft))

    def reset(self, target_altitude_ft: float | None = None) -> None:
        """Reset the C safety FSM context back to STATE_NORMAL."""
        if target_altitude_ft is not None:
            self._lib.safety_fsm_init(ctypes.byref(self.ctx), ctypes.c_float(target_altitude_ft))
        else:
            self._lib.safety_fsm_reset(ctypes.byref(self.ctx))

    def step(self, telemetry: Union[TelemetryInput, Mapping[str, object]]) -> ControlOutput:
        """Execute one deterministic safety evaluation cycle in the C kernel."""
        if isinstance(telemetry, TelemetryInput):
            c_in = telemetry
        else:
            c_in = TelemetryInput(
                roll_deg=float(telemetry["roll_deg"]),
                pitch_deg=float(telemetry["pitch_deg"]),
                yaw_deg=float(telemetry["yaw_deg"]),
                altitude_ft=float(telemetry["altitude_ft"]),
                terrain_elevation_ft=float(telemetry["terrain_elevation_ft"]),
                airspeed_kts=float(telemetry["airspeed_kts"]),
                vertical_speed_fpm=float(telemetry["vertical_speed_fpm"]),
                engine1_n1=float(telemetry["engine1_n1"]),
                engine2_n1=float(telemetry["engine2_n1"]),
                pilot_heart_rate_bpm=float(telemetry["pilot_heart_rate_bpm"]),
                stick_input_x=float(telemetry["stick_input_x"]),
                stick_input_y=float(telemetry["stick_input_y"]),
                fuel_cutoff_cmd_1=bool(telemetry["fuel_cutoff_cmd_1"]),
                fuel_cutoff_cmd_2=bool(telemetry["fuel_cutoff_cmd_2"]),
                challenge_ack=bool(telemetry["challenge_ack"]),
                dt_sec=float(telemetry["dt_sec"]),
            )

        c_out = ControlOutput()
        rc = self._lib.safety_fsm_step(
            ctypes.byref(self.ctx),
            ctypes.byref(c_in),
            ctypes.byref(c_out),
        )
        if rc != 0:
            raise RuntimeError(f"safety_fsm_step failed with error code {rc}")
        return c_out
