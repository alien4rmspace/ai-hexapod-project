"""Load cases and allowable stresses for the leg redesign (Task 1).

The leg plane has u the horizontal distance from the femur's pitch axis toward the foot, and w up; the knee and the
foot come from the leg's link frames at the stance (coxa angle 0, so the leg lies in the frame's x-z plane).

- LC1: the vertical foot force at the stance, for the stiffness targets.
- LC2: the same force with a sideways force (LATERAL_FACTOR x the sim's peak), for fatigue.
- LC3: the foot force that stalls the hip (STS3250) and the knee (STS3215) together, in each of the four sign pairs,
  with the sideways force the coxa's stall torque allows, for the ultimate strength and buckling.

Units: mm, N, MPa; torques in N*m from hexapod.config.
"""
from __future__ import annotations

from typing import NamedTuple

import numpy as np

from cad import leg
from cad import params as P
from cad.stances import STANCES
from hexapod.config import STS3215, STS3250


class LegPlane(NamedTuple):
    hip: np.ndarray       # the femur axis, (0, 0)
    knee: np.ndarray
    contact: np.ndarray   # the foot centre less FOOT_R in w
    # each (u, w) in mm


def leg_plane(stance: str) -> LegPlane:
    angles = STANCES[stance].sim_angles_deg()
    locs = leg.link_locations(angles)
    femur, knee, foot = locs["femur"].position, locs["tibia"].position, leg.foot_centre(angles)
    hip = np.array([femur.X, femur.Z])
    return LegPlane(np.zeros(2), np.array([knee.X, knee.Z]) - hip, np.array([foot.X, foot.Z - P.FOOT_R]) - hip)


def _cross2(a: np.ndarray, b: np.ndarray) -> float:   # numpy 2 deprecates np.cross on 2-vectors
    return a[0] * b[1] - a[1] * b[0]


def stall_forces(stance: str) -> list[np.ndarray]:
    """The foot forces (u, w), N, that bring the hip to +-STS3250's stall torque and the knee to +-STS3215's together;
    sign pairs (+, +), (+, -), (-, +), (-, -). The moment of f about a joint is cross(contact - joint, f)."""
    lp = leg_plane(stance)
    rows = np.array([[-r[1], r[0]] for r in (lp.contact - lp.hip, lp.contact - lp.knee)])
    hip_nmm, knee_nmm = STS3250.stall_torque * 1000.0, STS3215.stall_torque * 1000.0
    return [np.linalg.solve(rows, np.array([sh * hip_nmm, sk * knee_nmm])) for sh in (1, -1) for sk in (1, -1)]


def lateral_cap(stance: str) -> float:
    """N, the sideways foot force the coxa servo (STS3215) holds at its stall torque."""
    return STS3215.stall_torque * 1000.0 / (P.COXA_LEN + leg_plane(stance).contact[0])


class LoadCase(NamedTuple):
    name: str
    stance: str
    force: tuple[float, float]   # (u, w), N
    lateral: float               # N
    kind: str                    # "LC1" | "LC2" | "LC3"


def load_cases(vertical: float) -> list[LoadCase]:
    stances = ("walk", "low")
    lateral = P.LATERAL_FACTOR * P.FOOT_LATERAL_SIM_N
    cases = [LoadCase(f"LC1 {s}", s, (0.0, vertical), 0.0, "LC1") for s in stances]
    cases += [LoadCase(f"LC2 {s}", s, (0.0, vertical), lateral, "LC2") for s in stances]
    for s in stances:
        for k, f in enumerate(stall_forces(s)):
            cases.append(LoadCase(f"LC3 {s} {k}", s, (float(f[0]), float(f[1])), lateral_cap(s), "LC3"))
    return cases


def allowable_mpa(kind: str, along: bool) -> float:
    """MPa: the strength (along the layers or across them) over the case's factor."""
    factor = {"LC2": P.FATIGUE_FACTOR, "LC3": P.ULTIMATE_FACTOR}.get(kind)
    if factor is None:
        raise ValueError(f"no allowable stress for load case kind {kind!r}")
    return (P.PETG_STRENGTH_ALONG_MPA if along else P.PETG_STRENGTH_MPA) / factor
