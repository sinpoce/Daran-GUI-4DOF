# -*- coding: utf-8 -*-
"""Official GUI kinematics for the four-axis arm.

Supports live switching between:
  * ``"none"``    — 无夹爪模式 (bare J4 wrist flange TCP & wide collision-free limits)
  * ``"ps_cafr"`` — 同轴行星涡旋自锁_三指手性超材料夹爪 (coaxial 3-finger metamaterial gripper TCP & limits)
  * ``"two_finger"`` — 两指齿轮夹爪 (two-finger geared gripper TCP & limits)
"""
from __future__ import annotations

import math
from typing import Dict, List, Sequence, Tuple

import numpy as np

from . import kinematics_chain as _chain
from .urdf_model import URDF_FILENAME_BY_MODE, get_urdf_path


A1 = _chain.A1_MM
A2 = _chain.A2_MM
A3 = _chain.A3_MM
O3 = 0.0
VERTICAL_PITCH_DEG = -90.0
Z0_WORLD_MM: float | None = 267.9

GRIPPER_MODE_NONE = _chain.GRIPPER_MODE_NONE
GRIPPER_MODE_PS_CAFR = _chain.GRIPPER_MODE_PS_CAFR
GRIPPER_MODE_TWO_FINGER = _chain.GRIPPER_MODE_TWO_FINGER
GRIPPER_MODES = _chain.GRIPPER_MODES

FLANGE_TCP_J4_MM = _chain.FLANGE_TCP_J4_MM.copy()
PS_CAFR_TCP_J4_MM = _chain.PS_CAFR_TCP_J4_MM.copy()
CAD_TCP_J4_MM = PS_CAFR_TCP_J4_MM.copy()
CALIBRATED_TCP_J4_MM = PS_CAFR_TCP_J4_MM.copy()

_ACTIVE_GRIPPER_MODE: str = GRIPPER_MODE_PS_CAFR
TCP_J4_MM: np.ndarray = _chain.mode_tcp_j4_mm(_ACTIVE_GRIPPER_MODE)
ACTIVE_MOTOR_LIMITS: Tuple[Tuple[float, float], ...] = _chain.mode_motor_limits(_ACTIVE_GRIPPER_MODE)
L_TOOL_MM: float = float(math.hypot(TCP_J4_MM[0], TCP_J4_MM[1]))
MODEL_LIMITS: Dict[int, Tuple[float, float]] = {}

TCP_STATUS = (
    "CNC nominal links (0 / 224 / 224 mm), skyward 0° zero reference, "
    "Z0_WORLD = 267.9 mm, selectable No-Gripper / PS-CAFR 3-finger / two-finger gripper"
)


def _compute_model_limits(
    motor_limits: Sequence[Tuple[float, float]],
) -> Dict[int, Tuple[float, float]]:
    out: Dict[int, Tuple[float, float]] = {}
    for idx, (lo_m, hi_m) in enumerate(motor_limits):
        d_lo = _chain.DH_REFERENCE_DEG[idx] + _chain.MOTOR_SIGNS[idx] * (lo_m - _chain.MOTOR_REFERENCE_DEG[idx])
        d_hi = _chain.DH_REFERENCE_DEG[idx] + _chain.MOTOR_SIGNS[idx] * (hi_m - _chain.MOTOR_REFERENCE_DEG[idx])
        out[idx + 1] = (min(d_lo, d_hi), max(d_lo, d_hi))
    return out


def set_gripper_mode(mode: str | None) -> str:
    """Switch active kinematics TCP and joint limits to one of ``GRIPPER_MODES``."""
    global _ACTIVE_GRIPPER_MODE, TCP_J4_MM, ACTIVE_MOTOR_LIMITS, L_TOOL_MM, MODEL_LIMITS
    norm = _chain.normalize_gripper_mode(mode)
    _ACTIVE_GRIPPER_MODE = norm
    TCP_J4_MM = _chain.mode_tcp_j4_mm(norm)
    ACTIVE_MOTOR_LIMITS = _chain.mode_motor_limits(norm)
    L_TOOL_MM = float(math.hypot(TCP_J4_MM[0], TCP_J4_MM[1]))
    MODEL_LIMITS = _compute_model_limits(ACTIVE_MOTOR_LIMITS)
    return norm


def get_gripper_mode() -> str:
    return _ACTIVE_GRIPPER_MODE


def get_active_urdf_path(mode: str | None = None) -> str:
    """Return the resolved path of the URDF file matching the active (or specified) gripper mode."""
    return get_urdf_path(_ACTIVE_GRIPPER_MODE if mode is None else mode)


def get_mode_motor_limits_dict(mode: str | None = None) -> Dict[int, Tuple[float, float]]:
    lims = _chain.mode_motor_limits(_ACTIVE_GRIPPER_MODE if mode is None else mode)
    return {i + 1: (float(lims[i][0]), float(lims[i][1])) for i in range(4)}


def gripper_opening_range(mode: str | None = None) -> Tuple[float, float]:
    """Opening range in motor degrees (0 = closed) for the active or given mode."""
    norm = _ACTIVE_GRIPPER_MODE if mode is None else _chain.normalize_gripper_mode(mode)
    if norm == GRIPPER_MODE_TWO_FINGER:
        return 0.0, _chain.TWO_FINGER_OPEN_DEG
    return 0.0, 810.0


def gripper_motor_limits(mode: str | None = None,
                         reversed_dir: bool = False) -> Tuple[float, float] | None:
    """Allowed raw gripper motor angles, or None when the mode has no hard range.

    ``reversed_dir`` is for a two-finger gripper motor that opens in the negative
    direction.
    """
    norm = _ACTIVE_GRIPPER_MODE if mode is None else _chain.normalize_gripper_mode(mode)
    if norm != GRIPPER_MODE_TWO_FINGER:
        return None
    top = _chain.TWO_FINGER_OPEN_DEG
    return (-top, 0.0) if reversed_dir else (0.0, top)


# Initialize MODEL_LIMITS at import time
set_gripper_mode(_ACTIVE_GRIPPER_MODE)


def motor_to_model(m: Sequence[float]) -> List[float]:
    """Raw J1..J4 motor readings -> standard-DH total angles, degrees."""
    return _chain.motor_to_dh(m)


def model_to_motor(j: Sequence[float]) -> List[float]:
    """Standard-DH total angles -> raw J1..J4 motor targets, degrees."""
    return _chain.dh_to_motor(j)


def base_to_gripper(motor_angles: Sequence[float]) -> np.ndarray:
    """Raw motor readings -> T_base_J4, metres."""
    return _chain.base_to_j4(motor_angles)


def fk(j1: float, j2: float, j3: float, j4: float) -> Tuple[float, float, float, float]:
    """DH model angles -> J4 origin and tool pitch."""
    motor = model_to_motor([j1, j2, j3, j4])
    transform = _chain.base_to_j4(motor)
    xyz = transform[:3, 3] * 1000.0
    return float(xyz[0]), float(xyz[1]), float(xyz[2]), float(j2 + j3 + j4)


def fk_tcp(j1: float, j2: float, j3: float, j4: float) -> Tuple[float, float, float, float]:
    """DH model angles -> active mode TCP position and pitch."""
    motor = model_to_motor([j1, j2, j3, j4])
    xyz = _chain.tcp_base_mm(motor, TCP_J4_MM)
    return float(xyz[0]), float(xyz[1]), float(xyz[2]), float(j2 + j3 + j4)


def fk_from_motor(m: Sequence[float]) -> Tuple[float, float, float, float]:
    """Raw motor readings -> active mode TCP position and pitch."""
    return fk_tcp(*motor_to_model(m))


def world_z(z_model: float) -> float | None:
    return None if Z0_WORLD_MM is None else float(z_model) + Z0_WORLD_MM


def has_self_collision(motor_angles: Sequence[float]) -> bool:
    """Return True if the active gripper mode detects a coupled 3-D self-collision."""
    return _chain.has_gripper_self_collision(_ACTIVE_GRIPPER_MODE, motor_angles)


def ik(x: float, y: float, z: float, pitch: float,
       current: Sequence[float] | None = None,
       tol_mm: float = 0.5) -> List[float] | None:
    """Active end-effector TCP IK using the active mode's TCP and motor limits.

    Returns DH/model angles (degrees), matching the GUI API.
    """
    current_motor = model_to_motor(current) if current is not None else None
    motor = _chain.ik_tcp(
        [x, y, z],
        pitch,
        current_motor_deg=current_motor,
        tcp_j4_mm=TCP_J4_MM,
        motor_limits=ACTIVE_MOTOR_LIMITS,
        gripper_mode=_ACTIVE_GRIPPER_MODE,
    )
    if motor is None:
        return None
    if np.linalg.norm(_chain.tcp_base_mm(motor, TCP_J4_MM) - [x, y, z]) > tol_mm:
        return None
    return motor_to_model(motor)
