"""The pan coupling's calculation, its sizes and its assembly order (spec 5.5).

The pan servo hangs under the arm pad and its horn drives the turntable's hub through two flat PETG flexure discs and
a floating spacer, nested in the hub's bore. The discs are PETG, the spacer ASA (P.ARM_MATERIAL). Each disc has 4 bosses on the bolt circle radius R, joined by 4 straight
links (each l long, b wide in the disc's plane and t thick); opposite bosses bolt to the same side. The lower disc
runs from a horn adapter to the spacer, the upper from the spacer to the hub's web. The links are stiff along their
length (the twist) and soft out of plane (the offset and the float).

The parts (cad.parts): arm_pan_horn_adapter on the horn; the lower arm_pan_disc on its pads (the A axes,
TT_COUPLING_DEG and + 180), with arm_pan_nut_keeper on its top holding the A nuts (R18); arm_pan_spacer on the lower
disc's other pair (the B axes, 90 on); the upper arm_pan_disc on the spacer (B') and under the hub's web (A').

The model: each link is a fixed-guided beam, the two discs act in series, and a disc's rotational stiffness is
2 k_a R^2 along the links. The twist adds the spacer's torsion in series (R9): its body (`spacer_length`) twisting
at the weakest section of the built spacer (cad.parts.arm_pan_spacer), measured as cad.stiffness measures a link's:
the section rastered, its PRINT_LINE_W x walls skin carrying the torque and the infill as void (cad.torsion,
`spacer_j`). That holds the whole body at its weakest section, which errs on the safe side. It is an estimate. b/l is
near 1, so the links are barely beams and the hand formulas err (by how much only a test shows). The real check is to
twist the hub by hand against the held servo before the arm is fitted. The twist is at the sustained torque, the stall
(the arm blocked mid-pan) goes through the tension links alone, and the offset's cyclic bend adds to both.

`discs_search` measures `TT_DISCS`; `test_discs_are_the_searchs` pins it (but the spacer's length, kept at the 17 mm
the parts were drawn with when the spacer went to ASA). It holds the spacer's section at the built
one's (at TT_DISCS[0]), so a search that moved R would be re-run on the spacer rebuilt there. `stack` gives the
levels the discs set in the built parts; `room_problems` checks them. `oldham_min_contact_r` and `jaw_side_n` say why
an Oldham coupling and a jaw coupling lost.

Assembly. Everything inside the hub's bore is reached from below, through the housing, before the carrier and servo
go in. The A' screws go in before the A screws, because the A' key's way up is the A axis. Tools: a 2.5 mm hex key;
a 5.5 mm spanner; and a slim 5.5 mm nut driver, OD TT_NUT_DRIVER_D (8.3) or less, for the B nuts from below.
1. The hub up through both bearings, then the clamp ring. The A' nuts go into the web's slots before the bracket, then
   the bracket and its hub bolts (cad.parts.arm_pan_hub).
2. On the bench: the A' screws head down into the spacer's grooves. The upper disc goes on top, its raised B' bosses on
   the spacer and its A' holes over the A' screws. Put the B/B' bolts down through both, and the B' nuts on under the
   spacer's pads. Tighten them with the key in the bolt and the spanner on the nut.
3. Offer it up into the hub's bore, the A' screws under the web pads' holes. Put the 2.5 mm key up each key hole,
   push the A' screw into its nut, and tighten it.
4. Put the keeper on the lower disc's flat top, its peg in the disc's open centre, and drop the A nuts into its
   pockets. Offer the lower disc up, raised A bosses down, its B holes over the bolts' ends and its B bosses against the
   B' nuts. Put the B nuts on from below with the slim nut driver and snug them, no tighter than the B' nuts, which
   hold the bolts from turning.
5. On the bench: the horn onto the horn adapter, its screws down from the top. Offer the adapter up under the lower
   disc, its pads on the raised A bosses. Push the A screws up the notches with the key, into the keeper's nuts, and
   tighten them.
6. The carrier brings the servo up, its spline into the horn (cad.parts.arm_pan_carrier).
"""
from __future__ import annotations

import functools
import math
from typing import NamedTuple

from build123d import Plane

from cad import params as P
from cad import torsion, turntable
from cad.fasteners import screw_length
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


_Z_DP = 6   # decimals a face's height is read to, so one height isn't two bands (not a part dimension)


def spacer_length(d: Discs) -> float:
    """The spacer's body, which twists: the discs' mid-planes L apart, less half of each disc, the upper disc's
    raised bosses it carries, and under it the lower disc's B nuts and the pads that stand on them
    (cad.parts.arm_pan_spacer)."""
    return d.L - d.t - 2 * P.TT_DISC_BOSS_H - P.M3_NUT_H


def spacer_sections() -> list[tuple[float, float]]:
    """(arm z, J in mm^4) of the built spacer's body, one section in each band between the heights where one of its
    faces starts or ends: the skin (the link print class's walls) carrying the torque, the infill as void."""
    from cad.parts import arm_pan_spacer   # here: the spacer's module reads this one's sizes
    solid = arm_pan_spacer.build().solid
    z0, z1 = (round(z, _Z_DP) for z in arm_pan_spacer.body_span())
    zs = {z0, z1}
    for f in solid.faces():
        fb = f.bounding_box()
        zs.update(z for z in (round(fb.min.Z, _Z_DP), round(fb.max.Z, _Z_DP)) if z0 < z < z1)
    zs = sorted(zs)
    skin = P.PRINT_SETTINGS["link"][0] * P.PRINT_LINE_W
    out = []
    for a, b in zip(zs, zs[1:]):
        r = torsion.raster(solid, Plane.XY.offset((a + b) / 2))
        out.append(((a + b) / 2, torsion.prandtl(torsion.skin(r, skin), r.res)[0]))
    return out


@functools.cache
def spacer_j() -> float:
    """The built spacer's weakest section's J, mm^4 (R9)."""
    return min(j for _, j in spacer_sections())


def twist_split(d: Discs, j_spacer: float | None = None) -> tuple[float, float]:
    """(the discs', the spacer's) twist in degrees at the sustained torque; the spacer at `j_spacer` (mm^4), by
    default the built one's (`spacer_j`)."""
    T = sustained_nm() * 1000
    k_a = P.PETG_E * d.b * d.t / link_length(d)                # a link along its length
    j = spacer_j() if j_spacer is None else j_spacer
    return (math.degrees(2 * T / (2 * k_a * d.R ** 2)),           # two discs in series, each 2 k_a R^2
            math.degrees(T * spacer_length(d) / (P.ASA_G * j)))      # the spacer prints in ARM_MATERIAL, ASA


def discs(d: Discs, j_spacer: float | None = None) -> Result:
    E = P.PETG_E
    Tst = stall_nm() * 1000
    delta = P.TT_COUPLING_OFFSET
    l = link_length(d)
    k_b = E * d.b * d.t ** 3 / l ** 3          # a link out of plane, fixed-guided
    twist_deg = sum(twist_split(d, j_spacer))  # the discs and the spacer in series (R9)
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


def _screw(grip: float) -> float:
    """The stocked M3 for the grip (cad.fasteners.screw_length), or inf when none reaches."""
    try:
        return screw_length(grip)
    except ValueError:
        return math.inf


def stack(d: Discs) -> dict[str, float]:
    """Torso z of the levels the discs set in the built stack (cad.parts.arm_pan_spacer, arm_pan_horn_adapter): the
    upper disc's flat top on the web's pads; the spacer's body bottom, on its pads on the B' nuts on the lower disc;
    the A' grooves' floor, an A' screw's reach under the web's nut face; the B/B' bolts' tips; the horn adapter's pad
    tops under the lower disc's raised A bosses; and its plate's top. A screw no stocked length reaches puts its level
at -inf."""
    top = P.TT_WEB_BOSS_Z - P.TT_DISC_BOSS_H
    nut_face = P.TT_WEB_BOSS_Z + P.M3_NUT_WALL
    return {"top": top,
            "spacer_bottom": top - d.L + P.M3_NUT_H + P.TT_DISC_BOSS_H,
            "groove_floor": nut_face - _screw(nut_face - (top - d.t)) - P.M3_HEAD_H,
            "bolt_tip": top - _screw(d.L + d.t),
            "pad_top": top - d.t - d.L - P.TT_DISC_BOSS_H,
            "plate_top": P.TT_HORN_Z + P.TT_HORN_PLATE_T}


def room_problems(d: Discs) -> list[str]:
    """One line per way the discs don't fit the room or the built stack (`stack`)."""
    room = turntable.coupling_room()
    out = []
    if d.R + P.TT_DISC_BOSS_D / 2 > room.r:
        out.append(f"bosses reach r {d.R + P.TT_DISC_BOSS_D / 2:.2f} > the room's {room.r}")
    s = stack(d)
    if s["spacer_bottom"] >= s["groove_floor"]:
        out.append(f"the spacer's bottom {s['spacer_bottom']:.2f} is not under its A' grooves' floor "
                   f"{s['groove_floor']:.2f}: no key hole")
    if s["pad_top"] <= s["plate_top"]:
        out.append(f"the horn adapter's pads' top {s['pad_top']:.2f} is not over its plate's {s['plate_top']:.2f}")
    if s["bolt_tip"] < s["plate_top"] + P.TT_RUN_CLEAR:
        out.append(f"the B bolts' tips {s['bolt_tip']:.2f} come within TT_RUN_CLEAR of the horn adapter's plate "
                   f"{s['plate_top']:.2f}")
    if d.b > link_length(d):
        out.append(f"link width {d.b} > its length {link_length(d):.2f}: not a beam")
    return out


def discs_search() -> Discs:
    """The discs with no problems and the least float force; ties go to the least side load (the longest spacer).
    The spacer twists at the built one's weakest section throughout (`spacer_j`)."""
    j_sp = spacer_j()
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
                    if spacer_length(d) <= 0:
                        continue
                    r = discs(d, j_sp)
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
