# -*- coding: utf-8 -*-
"""Validated four-axis physical-chain kinematics (CNC nominal links + dual gripper modes).

This module contains the standard-DH chain used by the controller,
calibration solver and Cartesian motion interface.

Frame/convention
----------------
* Motor 0° reference is skyward upright: ``DH_REFERENCE_DEG = (0.0, 90.0, 0.0, 0.0)``,
  with ``MOTOR_SIGNS = (1.0, 1.0, -1.0, 1.0)``.
* ``base_to_j4`` returns ``T_base_j4`` (J4 frame expressed in the shoulder-origin
  DH base frame, where Z_model = 0 is at the J2 axis height and ``Z0_WORLD_MM = 267.9``
  gives height above the table).
* Link lengths follow exact CNC drawing bore-to-bore dimensions:
  ``A1_MM = 0.0``, ``A2_MM = 224.0``, ``A3_MM = 224.0``.
* Supports three selectable end-effector modes with dedicated TCP vectors,
  joint soft limits, and 3-D self-collision checks:
  1) ``"none"``    — No Gripper (J4 wrist flange centre only)
  2) ``"ps_cafr"`` — 同轴行星涡旋自锁_三指手性超材料夹爪 (PS-CAFR 3-finger metamaterial gripper)
  3) ``"two_finger"`` — 两指齿轮夹爪 (two-finger geared gripper, motor on top)
"""
from __future__ import annotations

import math
from typing import Dict, Iterable, List, Sequence, Tuple

import numpy as np


# Exact CNC SolidWorks/CAD bore-to-bore link lengths (mm).
A1_MM = 0.0
A2_MM = 224.0
A3_MM = 224.0

# Motor readings at the mechanically upright skyward 0° reference and the
# corresponding total standard-DH angles.
MOTOR_REFERENCE_DEG = (0.0, 0.0, 0.0, 0.0)
DH_REFERENCE_DEG = (0.0, 90.0, 0.0, 0.0)
MOTOR_SIGNS = (1.0, 1.0, -1.0, 1.0)

# End-effector mode identifiers
GRIPPER_MODE_NONE = "none"
GRIPPER_MODE_PS_CAFR = "ps_cafr"
GRIPPER_MODE_TWO_FINGER = "two_finger"
GRIPPER_MODES = (GRIPPER_MODE_NONE, GRIPPER_MODE_PS_CAFR, GRIPPER_MODE_TWO_FINGER)

# Exact J4-frame TCP vectors [lx, ly, lz] in mm (local +X = tool forward,
# local +Z = J4 pitch axis = -Y_base at q1=0, total lateral offset = 59.40 mm):
#   - Flange-only ("none"): A4_FLANGE = 29.00 mm, lateral = 59.40 mm
#   - PS-CAFR Gripper ("ps_cafr"): 29.00 + 111.50 (nominal 3-8 cm pad centre) = 140.50 mm
#     (distal fingertip apex is at 29.00 + 147.50 = 176.50 mm)
#   - Two-finger gripper ("two_finger"): 29.00 + 151.00 = 180.00 mm, grip plane 1.99 mm
#     off the flange centre (closed fingertip apex is at 189.5 mm).  Rebuilt from CAD in
#     robot/daran_4dof_cad; assumes no adapter between flange and gripper.
FLANGE_TCP_J4_MM = np.array([29.0, 0.0, 59.4], dtype=float)
PS_CAFR_TCP_J4_MM = np.array([140.5, 0.0, 59.4], dtype=float)
TWO_FINGER_TCP_J4_MM = np.array([180.0, 1.99, 59.4], dtype=float)
CAD_TCP_J4_MM = PS_CAFR_TCP_J4_MM.copy()

# Mode-specific raw motor soft limits (degrees around skyward 0°):
#   1) "none" (No Gripper / Bare J4 Wrist Flange):
#      - J1: [-165, +165]° (base trunk harness protection)
#      - J2: [-122, +122]° (477 mm bare-flange straight-arm table touch is ±124.2°)
#      - J3: [-155, +155]° (J4 cup R=38.5 mm contacts J2/Link1 R=45 mm at ±158.1°)
#      - J4: [-360, +360]° (Link4 clears Link3 by 6.9 mm laterally; no gripper cable)
#   2) "ps_cafr" (同轴行星涡旋自锁_三指手性超材料夹爪, Ø121 mm × 147.5 mm):
#      - J1: [-160, +160]° (trunk + gripper CAN/power harness protection)
#      - J2: [-112, +112]° (624.5 mm fingertip straight-arm table touch is ±115.4°)
#      - J3: [-145, +145]° (prevents Ø121 mm gripper body folding into Link2/J2)
#      - J4: [-128, +128]° (Ø121 mm front bridge contacts forearm Link3 at ±134.6° + PDA-01 cable protection)
#   3) "two_finger": same ranges as "ps_cafr" (CAD mesh scan: >= 25 mm to the arm when J3 or
#      J4 alone is at its limit; folding both is caught by has_two_finger_self_collision)
MOTOR_LIMITS_BY_MODE: Dict[str, Tuple[Tuple[float, float], ...]] = {
    GRIPPER_MODE_NONE: (
        (-165.0, 165.0),
        (-122.0, 122.0),
        (-155.0, 155.0),
        (-360.0, 360.0),
    ),
    GRIPPER_MODE_PS_CAFR: (
        (-160.0, 160.0),
        (-112.0, 112.0),
        (-145.0, 145.0),
        (-128.0, 128.0),
    ),
    GRIPPER_MODE_TWO_FINGER: (
        (-160.0, 160.0),
        (-112.0, 112.0),
        (-145.0, 145.0),
        (-128.0, 128.0),
    ),
}

TCP_BY_MODE: Dict[str, np.ndarray] = {
    GRIPPER_MODE_NONE: FLANGE_TCP_J4_MM,
    GRIPPER_MODE_PS_CAFR: PS_CAFR_TCP_J4_MM,
    GRIPPER_MODE_TWO_FINGER: TWO_FINGER_TCP_J4_MM,
}

# Two-finger gripper: 17-tooth pinion 1:1 with both fingers, so motor angle = finger
# angle.  0° = closed, 50° = fully open (108.8 mm between the fingertips).
TWO_FINGER_OPEN_DEG = 50.0

# Default motor limits correspond to the active PS-CAFR gripper mode.
DEFAULT_MOTOR_LIMITS = MOTOR_LIMITS_BY_MODE[GRIPPER_MODE_PS_CAFR]


def normalize_gripper_mode(mode: str | None) -> str:
    return mode if mode in GRIPPER_MODES else GRIPPER_MODE_PS_CAFR


def mode_motor_limits(mode: str | None) -> Tuple[Tuple[float, float], ...]:
    return MOTOR_LIMITS_BY_MODE[normalize_gripper_mode(mode)]


def mode_tcp_j4_mm(mode: str | None) -> np.ndarray:
    return TCP_BY_MODE[normalize_gripper_mode(mode)].copy()


def _wrap180(angle_deg: float) -> float:
    return (float(angle_deg) + 180.0) % 360.0 - 180.0


def motor_to_dh(motor_deg: Sequence[float]) -> List[float]:
    """Map J1..J4 motor readings to total standard-DH angles (degrees)."""
    if len(motor_deg) != 4:
        raise ValueError("expected four motor angles")
    return [
        DH_REFERENCE_DEG[i]
        + MOTOR_SIGNS[i] * (float(motor_deg[i]) - MOTOR_REFERENCE_DEG[i])
        for i in range(4)
    ]


def dh_to_motor(dh_deg: Sequence[float]) -> List[float]:
    """Inverse of :func:`motor_to_dh`."""
    if len(dh_deg) != 4:
        raise ValueError("expected four DH angles")
    return [
        MOTOR_REFERENCE_DEG[i]
        + MOTOR_SIGNS[i] * (float(dh_deg[i]) - DH_REFERENCE_DEG[i])
        for i in range(4)
    ]


def _dh(theta_deg: float, a_mm: float, alpha_deg: float = 0.0) -> np.ndarray:
    """Standard DH row with d=0; translation remains in millimetres."""
    th = math.radians(float(theta_deg))
    al = math.radians(float(alpha_deg))
    ct, st = math.cos(th), math.sin(th)
    ca, sa = math.cos(al), math.sin(al)
    return np.array([
        [ct, -st * ca, st * sa, float(a_mm) * ct],
        [st, ct * ca, -ct * sa, float(a_mm) * st],
        [0.0, sa, ca, 0.0],
        [0.0, 0.0, 0.0, 1.0],
    ], dtype=float)


def base_to_j4(motor_deg: Sequence[float]) -> np.ndarray:
    """Return ``T_base_j4`` for motor readings; translation is in metres."""
    q1, q2, q3, q4 = motor_to_dh(motor_deg)
    transform = (
        _dh(q1, A1_MM, 90.0)
        @ _dh(q2, A2_MM)
        @ _dh(q3, A3_MM)
        @ _dh(q4, 0.0)
    )
    transform[:3, 3] /= 1000.0
    return transform


def joint_origins_base_mm(motor_deg: Sequence[float]) -> np.ndarray:
    """Return the four successive DH-frame origins in base coordinates (mm)."""
    q1, q2, q3, q4 = motor_to_dh(motor_deg)
    rows = (
        _dh(q1, A1_MM, 90.0),
        _dh(q2, A2_MM),
        _dh(q3, A3_MM),
        _dh(q4, 0.0),
    )
    transform = np.eye(4)
    origins = []
    for row in rows:
        transform = transform @ row
        origins.append(transform[:3, 3].copy())
    return np.asarray(origins, dtype=float)


def tcp_base_mm(
    motor_deg: Sequence[float],
    tcp_j4_mm: Sequence[float] = CAD_TCP_J4_MM,
) -> np.ndarray:
    """Return the TCP position in the DH base frame (millimetres)."""
    transform = base_to_j4(motor_deg)
    tcp = np.asarray(tcp_j4_mm, dtype=float).reshape(3) / 1000.0
    return (transform[:3, :3] @ tcp + transform[:3, 3]) * 1000.0


def tool_pitch_deg(motor_deg: Sequence[float]) -> float:
    """Tool +X pitch in the arm plane; +90 up and -90 down."""
    return float(sum(motor_to_dh(motor_deg)[1:]))


def within_motor_limits(
    motor_deg: Sequence[float],
    limits: Sequence[Tuple[float, float]] = DEFAULT_MOTOR_LIMITS,
) -> bool:
    return len(motor_deg) == 4 and all(
        float(limits[i][0]) <= float(motor_deg[i]) <= float(limits[i][1])
        for i in range(4)
    )


def has_ps_cafr_self_collision(motor_deg: Sequence[float]) -> bool:
    """Check coupled (J3, J4) 3-D self-collision of the PS-CAFR gripper against Link2/J2.

    Because the PS-CAFR gripper spans Y_arm in [-119.9, +1.1] mm, it shares the
    same lateral plane as Link2 (Y_arm in [-92.5, -49.5] mm).  Simultaneously
    folding both J3 and J4 inward toward Link2 can bring the Ø121 mm housing or
    176.5 mm fingers into Link2 even when individual J3/J4 angles are in range.
    """
    _, _, q3_deg, q4_deg = motor_to_dh(motor_deg)
    q3 = math.radians(q3_deg)
    q34 = math.radians(q3_deg + q4_deg)
    jx = A2_MM + A3_MM * math.cos(q3)
    jy = A3_MM * math.sin(q3)
    for u_mm, r_grip in (
        (75.0, 60.5),
        (100.5, 60.5),
        (140.0, 52.0),
        (176.5, 48.0),
    ):
        cx = jx + u_mm * math.cos(q34)
        cy = jy + u_mm * math.sin(q34)
        if math.hypot(cx, cy) < 45.0 + r_grip + 3.0:
            return True
        if 35.0 <= cx <= 189.0 and abs(cy) < 26.0 + r_grip + 3.0:
            return True
    return False


# Two-finger gripper outline in the J4 plane: (forward, motor side, radius) in mm.
_TWO_FINGER_OUTLINE = (
    (34.0, 0.0, 21.0),                              # flange
    (60.0, 20.5, 39.5), (100.0, 20.5, 39.5),        # housing + motor on top
    (130.0, 2.5, 19.0), (150.0, 2.0, 13.0),         # fingers
    (170.0, 2.0, 13.0), (183.0, 2.0, 11.0),
)


def has_two_finger_self_collision(motor_deg: Sequence[float]) -> bool:
    """Coupled (J3, J4) check of the two-finger gripper against the shoulder and upper arm.

    The outline is asymmetric because the motor sticks out 54.5 mm on one side.
    Checked against the CAD meshes over the whole J3/J4 range (gripper open and
    closed): every pose passed here keeps at least 10 mm of clearance.
    """
    _, _, q3_deg, q4_deg = motor_to_dh(motor_deg)
    q3 = math.radians(q3_deg)
    q34 = math.radians(q3_deg + q4_deg)
    jx = A2_MM + A3_MM * math.cos(q3)
    jy = A3_MM * math.sin(q3)
    c, s = math.cos(q34), math.sin(q34)
    for u_mm, v_mm, r_mm in _TWO_FINGER_OUTLINE:
        cx = jx + u_mm * c - v_mm * s
        cy = jy + u_mm * s + v_mm * c
        reach = r_mm + 3.0
        if math.hypot(cx, cy) < 71.0 + reach:               # shoulder bracket + J2 motor
            return True
        if math.hypot(cx - A2_MM, cy) < 45.0 + reach:       # elbow motor
            return True
        if 0.0 <= cx <= A2_MM and abs(cy) < 30.0 + reach:   # upper arm
            return True
    return False


def has_gripper_self_collision(mode: str | None, motor_deg: Sequence[float]) -> bool:
    """Dispatch the coupled J3/J4 check for ``mode`` (no gripper: never collides)."""
    if mode == GRIPPER_MODE_PS_CAFR:
        return has_ps_cafr_self_collision(motor_deg)
    if mode == GRIPPER_MODE_TWO_FINGER:
        return has_two_finger_self_collision(motor_deg)
    return False


def ik_tcp_all(
    xyz_base_mm: Sequence[float],
    pitch_deg: float,
    *,
    tcp_j4_mm: Sequence[float] = CAD_TCP_J4_MM,
    motor_limits: Sequence[Tuple[float, float]] = DEFAULT_MOTOR_LIMITS,
    gripper_mode: str | None = None,
    tolerance_mm: float = 1e-5,
) -> List[List[float]]:
    """Solve the four-axis task ``(x, y, z, pitch)`` for all valid branches."""
    x, y, z = np.asarray(xyz_base_mm, dtype=float).reshape(3)
    lx, ly, lz = np.asarray(tcp_j4_mm, dtype=float).reshape(3)
    rho = math.hypot(x, y)
    if rho + 1e-9 < abs(lz):
        return []

    collision_mode = gripper_mode
    if gripper_mode is None and lx > 80.0:
        collision_mode = GRIPPER_MODE_PS_CAFR
    signed_radial_abs = math.sqrt(max(0.0, rho * rho - lz * lz))
    pitch = math.radians(float(pitch_deg))
    tool_radial = lx * math.cos(pitch) - ly * math.sin(pitch)
    tool_vertical = lx * math.sin(pitch) + ly * math.cos(pitch)
    candidates: List[List[float]] = []

    for signed_tcp_radial in (signed_radial_abs, -signed_radial_abs):
        # [x,y] = Rz(q1) * [signed_tcp_radial, -lz].
        q1 = _wrap180(math.degrees(
            math.atan2(y, x) - math.atan2(-lz, signed_tcp_radial)))
        wrist_r = signed_tcp_radial - tool_radial - A1_MM
        wrist_z = z - tool_vertical
        cosine_elbow = (
            wrist_r * wrist_r + wrist_z * wrist_z - A2_MM * A2_MM - A3_MM * A3_MM
        ) / (2.0 * A2_MM * A3_MM)
        if abs(cosine_elbow) > 1.0 + 1e-9:
            continue
        cosine_elbow = max(-1.0, min(1.0, cosine_elbow))
        sine_abs = math.sqrt(max(0.0, 1.0 - cosine_elbow * cosine_elbow))

        for sine_elbow in (sine_abs, -sine_abs):
            q3 = math.atan2(sine_elbow, cosine_elbow)
            q2 = (
                math.atan2(wrist_z, wrist_r)
                - math.atan2(A3_MM * sine_elbow,
                             A2_MM + A3_MM * cosine_elbow)
            )
            q4 = pitch - q2 - q3
            dh_angles = [q1, math.degrees(q2), math.degrees(q3), math.degrees(q4)]
            motor = dh_to_motor(dh_angles)
            if not within_motor_limits(motor, motor_limits):
                continue
            if has_gripper_self_collision(collision_mode, motor):
                continue
            if np.linalg.norm(tcp_base_mm(motor, tcp_j4_mm) - [x, y, z]) > tolerance_mm:
                continue
            candidates.append(motor)
    return candidates


def ik_tcp(
    xyz_base_mm: Sequence[float],
    pitch_deg: float,
    *,
    current_motor_deg: Sequence[float] | None = None,
    tcp_j4_mm: Sequence[float] = CAD_TCP_J4_MM,
    motor_limits: Sequence[Tuple[float, float]] = DEFAULT_MOTOR_LIMITS,
    gripper_mode: str | None = None,
) -> List[float] | None:
    """Return the valid IK branch closest to ``current_motor_deg``."""
    candidates = ik_tcp_all(
        xyz_base_mm,
        pitch_deg,
        tcp_j4_mm=tcp_j4_mm,
        motor_limits=motor_limits,
        gripper_mode=gripper_mode,
    )
    if not candidates:
        return None
    if current_motor_deg is None:
        return candidates[0]
    current = np.asarray(current_motor_deg, dtype=float).reshape(4)

    def score(motor: Iterable[float]) -> float:
        delta = np.asarray(list(motor), dtype=float) - current
        delta[0] = _wrap180(delta[0])
        return float(abs(delta[0]) + 1.2 * abs(delta[1])
                     + 1.2 * abs(delta[2]) + 0.3 * abs(delta[3]))

    return min(candidates, key=score)
