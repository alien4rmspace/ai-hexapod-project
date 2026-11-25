"""Analytic kinematics for one 3-DOF leg (coxa yaw, femur pitch, tibia pitch).

Leg frame: origin at the coxa joint, x along the leg's outward direction,
z up. Coxa rotates about +z. Femur and tibia rotate about -y, so a positive
femur angle raises the leg and a positive tibia angle swings the foot
outward. Zero pose: femur horizontal, tibia pointing straight down.
"""

from __future__ import annotations

import math

import numpy as np

from .config import LegMount, RobotConfig

_EPS = 1e-6


def leg_fk(angles: np.ndarray, cfg: RobotConfig) -> np.ndarray:
    """Foot centre position in the leg frame for joint angles [coxa, femur, tibia]."""
    coxa, femur, tibia = angles
    f, t = cfg.femur_length, cfg.tibia_length
    r = f * math.cos(femur) + t * math.sin(femur + tibia)
    z = f * math.sin(femur) - t * math.cos(femur + tibia)
    reach = cfg.coxa_length + r
    return np.array([reach * math.cos(coxa), reach * math.sin(coxa), z])


def leg_ik(foot: np.ndarray, cfg: RobotConfig) -> tuple[np.ndarray, bool]:
    """Joint angles that put the foot centre at `foot` (leg frame), knee-up solution.

    Unreachable targets are pulled onto the workspace boundary along the same
    direction from the femur joint; the flag says whether that happened.
    """
    x, y, z = foot
    f, t = cfg.femur_length, cfg.tibia_length
    coxa = math.atan2(y, x)
    r = math.hypot(x, y) - cfg.coxa_length

    d = math.hypot(r, z)
    d_min, d_max = abs(f - t) + _EPS, f + t - _EPS
    reachable = d_min <= d <= d_max
    if not reachable:
        d_clamped = min(max(d, d_min), d_max)
        if d > 0:
            r, z = r * d_clamped / d, z * d_clamped / d
        else:
            r, z = d_clamped, 0.0
        d = d_clamped

    cos_q2 = (d * d - f * f - t * t) / (2 * f * t)
    q2 = -math.acos(min(1.0, max(-1.0, cos_q2)))
    femur = math.atan2(z, r) - math.atan2(t * math.sin(q2), f + t * math.cos(q2))
    tibia = q2 + math.pi / 2
    return np.array([coxa, femur, tibia]), reachable


def _yaw_matrix(yaw: float) -> np.ndarray:
    c, s = math.cos(yaw), math.sin(yaw)
    return np.array([[c, -s, 0.0], [s, c, 0.0], [0.0, 0.0, 1.0]])


def body_to_leg(p_body: np.ndarray, mount: LegMount) -> np.ndarray:
    """Body-frame point -> leg frame (hip at z = 0 in the body frame)."""
    hip = np.array([mount.hip_xy[0], mount.hip_xy[1], 0.0])
    return _yaw_matrix(mount.yaw).T @ (np.asarray(p_body, dtype=float) - hip)


def leg_to_body(p_leg: np.ndarray, mount: LegMount) -> np.ndarray:
    """Leg-frame point -> body frame."""
    hip = np.array([mount.hip_xy[0], mount.hip_xy[1], 0.0])
    return _yaw_matrix(mount.yaw) @ np.asarray(p_leg, dtype=float) + hip
