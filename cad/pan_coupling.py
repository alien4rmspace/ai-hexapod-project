"""The pan coupling's calculation and its sizes (spec 5.5).

The pan servo hangs under the arm pad and its horn drives the turntable's hub through two flat PETG flexure discs and
a floating spacer, nested in the hub's bore. Each disc has 4 bosses on the bolt circle radius R, joined by 4 straight
links (each l long, b wide in the disc's plane and t thick); opposite bosses bolt to the same side. The lower disc
runs from a horn adapter to the spacer, the upper from the spacer to the hub's web. The links are stiff along their
length (the twist) and soft out of plane (the offset and the float).

The model: each link is a fixed-guided beam, the two discs act in series, and a disc's rotational stiffness is
2 k_a R^2 along the links. It is an estimate. b/l is near 1, so the links are barely beams and the hand formulas err
(by how much only a test shows). The real check is to twist the hub by hand against the held servo before the arm is
fitted. The twist is at the sustained torque, the stall (the arm blocked mid-pan) goes through the tension links
alone, and the offset's cyclic bend adds to both.

`discs_search` measures `TT_DISCS`; `test_discs_are_the_searchs` pins it. `oldham_min_contact_r` and `jaw_side_n`
say why an Oldham coupling and a jaw coupling lost.
"""
from __future__ import annotations

import math
from typing import NamedTuple

from cad import params as P
from cad import turntable
from hexapod.config import STS3215


class Discs(NamedTuple):
    R: float   # the bolt circle radius, mm
    b: float   # a link's width, in the disc's plane
    t: float   # its thickness
    L: float   # the spacer's length, between the discs' mid-planes


class Result(NamedTuple):
    twist_deg: float
    side_n: float
    float_n: float
    stall_mpa: float
    fatigue_mpa: float


def sustained_nm() -> float:
    """The servo's sustained torque, N*m."""
    return STS3215.stall_torque * STS3215.sustained_fraction


def stall_nm() -> float:
    """The servo's stall torque, N*m."""
    return STS3215.stall_torque


def link_length(d: Discs) -> float:
    """A link's free length: the boss centres' chord, less one boss."""
    return d.R * math.sqrt(2) - P.TT_DISC_BOSS_D


def discs(d: Discs) -> Result:
    E = P.PETG_E
    T = sustained_nm() * 1000
    Tst = stall_nm() * 1000
    delta = P.TT_COUPLING_OFFSET
    l = link_length(d)
    k_a = E * d.b * d.t / l                    # a link along its length
    k_b = E * d.b * d.t ** 3 / l ** 3          # a link out of plane, fixed-guided
    twist_deg = math.degrees(2 * T / (2 * k_a * d.R ** 2))     # two discs in series, each 2 k_a R^2
    side_n = 2 * (4 * k_b * d.R ** 2) * delta / d.L ** 2       # each disc tilts delta / L; the spacer's couple
    float_n = 2 * k_b * P.TT_COUPLING_FLOAT                    # two discs in series, each 4 k_b
    w = d.R * delta / d.L                                      # a link's out-of-plane bend at the offset
    fatigue_mpa = 3 * E * d.t * w / l ** 2
    stall_mpa = Tst / (math.sqrt(2) * d.R) / (d.b * d.t) + fatigue_mpa   # the tension links alone at the stall
    return Result(twist_deg, side_n, float_n, stall_mpa, fatigue_mpa)


def problems(r: Result) -> list[str]:
    """One line per broken limit, naming it and both numbers."""
    out = []
    if r.twist_deg > P.TT_COUPLING_TWIST_DEG:
        out.append(f"twist {r.twist_deg:.3f} deg > {P.TT_COUPLING_TWIST_DEG} deg at the sustained torque")
    if r.side_n > P.TT_COUPLING_SIDE_N:
        out.append(f"side load {r.side_n:.1f} N > {P.TT_COUPLING_SIDE_N} N at the {P.TT_COUPLING_OFFSET} mm offset")
    if r.float_n > P.TT_COUPLING_FLOAT_N:
        out.append(f"float force {r.float_n:.1f} N > {P.TT_COUPLING_FLOAT_N} N over {P.TT_COUPLING_FLOAT} mm")
    if r.stall_mpa > P.PETG_YIELD_MPA:
        out.append(f"stall stress {r.stall_mpa:.1f} MPa > PETG yield {P.PETG_YIELD_MPA} MPa")
    if r.fatigue_mpa > P.PETG_YIELD_MPA / P.FATIGUE_FACTOR:
        out.append(f"fatigue stress {r.fatigue_mpa:.1f} MPa > {P.PETG_YIELD_MPA / P.FATIGUE_FACTOR:.1f} MPa "
                   f"(yield / {P.FATIGUE_FACTOR})")
    return out


def room_problems(d: Discs) -> list[str]:
    room = turntable.coupling_room()
    out = []
    if d.R + P.TT_DISC_BOSS_D / 2 > room.r:
        out.append(f"bosses reach r {d.R + P.TT_DISC_BOSS_D / 2:.2f} > the room's {room.r}")
    h = d.L + 2 * (P.M3_HEAD_H + d.t + P.M3_NUT_H)
    if h > room.z1 - room.z0:
        out.append(f"stack {h:.2f} mm > the room's {room.z1 - room.z0:.2f} mm")
    if d.b > link_length(d):
        out.append(f"link width {d.b} > its length {link_length(d):.2f}: not a beam")
    return out


def discs_search() -> Discs:
    """The discs with no problems and the least float force; ties go to the least side load (the longest spacer)."""
    best, best_key = None, None
    for i in range(400):
        R = 8.0 + 0.25 * i
        if R + P.TT_DISC_BOSS_D / 2 > turntable.coupling_room().r:
            break
        for j in range(40):
            b = 2.0 + 0.5 * j
            for k in range(round((1.2 - 0.6) / P.PRINT_LAYER_H) + 1):
                t = round(0.6 + P.PRINT_LAYER_H * k, 6)
                for L in range(5, 60):
                    d = Discs(R, b, t, float(L))
                    if room_problems(d):
                        continue
                    r = discs(d)
                    if problems(r):
                        continue
                    key = (round(r.float_n, 9), round(r.side_n, 9))
                    if best_key is None or key < best_key:
                        best, best_key = d, key
    if best is None:
        raise ValueError("no two-disc coupling meets every limit in the room")
    return best


def design() -> Result:
    return discs(Discs(*P.TT_DISCS))


def oldham_min_contact_r() -> float:
    """The least radius of an Oldham coupling's tongue contacts: preload >= T / (2 r), friction 4 mu preload, taking the
    side load limit as the preload."""
    T = sustained_nm() * 1000
    return 2 * P.PETG_FRICTION * T / P.TT_COUPLING_SIDE_N


def jaw_side_n(r_m: float) -> float:
    """A jaw coupling's side load at the offset with TPU legs (shear G = E / 3) at the mean radius r_m."""
    T = sustained_nm() * 1000
    return (T / math.radians(P.TT_COUPLING_TWIST_DEG)) * P.TT_COUPLING_OFFSET / (3 * r_m ** 2)
