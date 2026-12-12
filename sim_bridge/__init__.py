"""Simulation bridge package: 6-DOF fallback physics, JSBSim adapter, and C kernel ctypes bridge."""

from .c_kernel_bridge import CKernelBridge, ControlOutput, SafetyContext, TelemetryInput
from .fallback_fdm import FDMState, Simplified6DOFFDM
from .fdm_interface import create_fdm

__all__ = [
    "CKernelBridge",
    "ControlOutput",
    "FDMState",
    "SafetyContext",
    "Simplified6DOFFDM",
    "TelemetryInput",
    "create_fdm",
]
