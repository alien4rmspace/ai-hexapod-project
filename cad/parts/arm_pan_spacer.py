"""The pan coupling's floating spacer (spec 5.5; cad.pan_coupling): the stiff piece between the two flexure discs
(cad.parts.arm_pan_disc), nested in the hub's bore. Its twist counts in the coupling's (R9): cad.pan_coupling
measures its weakest section (spacer_j), the body (body_span) held at that section throughout.

Arm frame (cad.turntable.ARM_FRAME); arm.pan_output() places it in the torso. The discs' mid-planes are TT_DISC_Z.
- Body: a cylinder of the coupling's room radius (cad.turntable.coupling_room), from its B pads up to the upper disc's
  raised B' bosses, which sit on its top face.
- Two B/B' bolts (on the B axes, TT_COUPLING_DEG + 90 and + 270, on TT_DISCS[0]) run through it: each from its head
  on the upper disc's B' boss, through the spacer, a B' nut under the spacer's B pad, the lower disc's flush B boss and
  a B nut under that. The B' nut clamps the upper disc to the spacer and stands for the lower disc's pad, so the
  lower disc's links clear the spacer by more than TT_DISC_BOSS_H. The B nut clamps the lower disc to the B' nut.
- The pads (TT_DISC_BOSS_D, TT_DISC_BOSS_H) stand on the B' nuts, so the A nuts and their keeper under the spacer
  clear its underside by TT_DISC_BOSS_H. The A screws' tips, M3_PROTRUDE and a little past their nuts, end 0.4 mm
  under the key holes.
- On the A axes (TT_COUPLING_DEG and + 180), a groove in the top, M3_HEAD_D + FIT_SLIP wide, open outward. It holds
  an A' screw's head below its working place by the screw's full reach past the web's nut, so the spacer and upper
  disc go up past the nut. Its floor is flat, and a key hole (M3_CLEAR) runs from the floor down through the body,
  the 2.5 mm key's way up to the A' head. Nothing of the spacer holds a nut. At TT_DISCS[0] a walled nut slot
  (M3_NUT_WALL round its hex) would pass the room's radius, and a trap under the spacer would face the hub's bore,
  where no nut can be fed in (R10's A-nut trap: R18 holds the A nuts in cad.parts.arm_pan_nut_keeper instead).

Assembly: cad.pan_coupling's order. On the bench, the A' screws go head down into the grooves, the upper disc on
top and the B/B' bolts down through both, their B' nuts tightened under the pads. Once it's offered up, a 2.5 mm key
up each key hole pushes its A' screw into the web's nut and tightens it, before the lower disc covers the key holes.

Hardware booked here: the two B/B' bolts, the two A' screws, and the four nuts on the bolts (loose, none in a pocket).
The hub books the A' nuts; the horn adapter books the A screws, and the A-nut keeper their nuts.

The deliberate MIN_WALL exception: outside the bolt and key holes, the body leaves (room radius - TT_DISCS[0] -
M3_CLEAR / 2) = 1.55 mm. The discs' bosses set the room's radius at TT_DISCS[0] + TT_DISC_BOSS_D / 2, so the wall
matches a boss's own.

Print pose: on its top face, turned so the grooves lie along x. The grooves' floors are flat bridges M3_HEAD_D +
FIT_SLIP across, carried along their long edges. The pads stand up.
"""
from __future__ import annotations

import functools
import math

from build123d import Align, Box, Location, Part

from cad import params as P
from cad import turntable
from cad.fasteners import screw_length
from cad.part import BuiltPart
from cad.parts.femur import _OVER, _zcyl


def _pan_z() -> float:
    """The arm frame's origin, torso z."""
    return P.BODY_TOP_Z + P.ARM_BASE_PAN_Z


def _axes(deg: float) -> list[tuple[float, float]]:
    """The pair of coupling axes at deg and deg + 180, arm-frame xy, on TT_DISCS[0]."""
    R = P.TT_DISCS[0]
    return [(R * math.cos(math.radians(a)), R * math.sin(math.radians(a))) for a in (deg, deg + 180.0)]


def a_axes() -> list[tuple[float, float]]:
    return _axes(P.TT_COUPLING_DEG)


def b_axes() -> list[tuple[float, float]]:
    return _axes(P.TT_COUPLING_DEG + 90.0)


def _heights() -> dict[str, float]:
    """Arm z of the spacer's levels."""
    pz = _pan_z()
    t = P.TT_DISCS[2]
    z_lo, z_up = (z - pz for z in P.TT_DISC_Z)
    pad_bottom = z_lo + t / 2 + P.M3_NUT_H                       # on the B' nuts, on the lower disc's flat top
    nut_face = P.TT_WEB_BOSS_Z + P.M3_NUT_WALL - pz              # the A' nut's face in the web
    head_face = z_up - t / 2                                     # the A' head's seat: the upper disc's flush A' boss
    return {"pad_bottom": pad_bottom, "bottom": pad_bottom + P.TT_DISC_BOSS_H,
            "top": z_up - t / 2 - P.TT_DISC_BOSS_H,               # under the upper disc's raised B' bosses
            "floor": nut_face - a_screw() - P.M3_HEAD_H,         # the A' head, its tip at the nut's face
            "upper_flat": z_up + t / 2, "lower_flat": z_lo - t / 2, "nut_face": nut_face, "head_face": head_face}


def a_screw() -> int:
    """The A' screws: head on the upper disc's flush A' boss, through the web's pad and boss into its nut."""
    pz = _pan_z()
    return screw_length(P.TT_WEB_BOSS_Z + P.M3_NUT_WALL - pz - (P.TT_DISC_Z[1] - pz - P.TT_DISCS[2] / 2))


def bolt_screw() -> int:
    """The B/B' bolts: head on the upper disc's top, B nut under the lower disc's flush B boss."""
    return screw_length(P.TT_DISC_Z[1] - P.TT_DISC_Z[0] + P.TT_DISCS[2])


def body_span() -> tuple[float, float]:
    """(arm z) the body's bottom and top: what twists (cad.pan_coupling.spacer_length)."""
    h = _heights()
    return h["bottom"], h["top"]


@functools.cache
def build() -> BuiltPart:
    h = _heights()
    room = turntable.coupling_room()
    if not h["bottom"] < h["floor"] < h["top"]:
        raise ValueError(f"the A' grooves' floor {h['floor']:.2f} is not in the body {h['bottom']:.2f}..{h['top']:.2f}")
    w = P.M3_HEAD_D + P.FIT_SLIP
    solid = _zcyl(room.r, h["bottom"], h["top"])
    for x, y in b_axes():
        solid += _zcyl(P.TT_DISC_BOSS_D / 2, h["pad_bottom"], h["bottom"], x, y)
    for (x, y), a in zip(a_axes(), (P.TT_COUPLING_DEG, P.TT_COUPLING_DEG + 180.0)):
        out = Box(room.r, w, h["top"] - h["floor"] + _OVER, align=(Align.MIN, Align.CENTER, Align.MIN))
        solid -= _zcyl(w / 2, h["floor"], h["top"] + _OVER, x, y)
        solid -= Part(out.moved(Location((x, y, h["floor"]), (0, 0, a))).wrapped)
        solid -= _zcyl(P.M3_CLEAR / 2, h["bottom"] - _OVER, h["floor"] + _OVER, x, y)
    for x, y in b_axes():
        solid -= _zcyl(P.M3_CLEAR / 2, h["pad_bottom"] - _OVER, h["top"] + _OVER, x, y)
    solid = Part(solid.wrapped)
    pose = Location((0, 0, 0), (0, 0, P.TT_COUPLING_DEG)) * Location((0, 0, 0), (180.0, 0, 0))  # top down, grooves on x
    bb = solid.moved(pose).bounding_box()
    return BuiltPart(
        name="arm_pan_spacer", solid=solid, material=P.ARM_MATERIAL, print_class="link",
        print_location=Location((-bb.min.X, -bb.min.Y, -bb.min.Z)) * pose,
        datums={"top": Location((0, 0, h["top"])), "bottom": Location((0, 0, h["bottom"])),
                "floor": Location((0, 0, h["floor"]))},
        screws=[bolt_screw()] * len(b_axes()) + [a_screw()] * len(a_axes()), nuts=0, nut_pockets=[],
        loose_nuts=2 * len(b_axes()))
