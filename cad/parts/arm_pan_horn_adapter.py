"""The pan coupling's horn adapter (spec 5.5; cad.pan_coupling): it joins the pan STS3215's horn to the lower flexure
disc's raised A bosses (cad.parts.arm_pan_disc).

Arm frame (cad.turntable.ARM_FRAME); arm.pan_output() places it in the torso.
- Plate (TT_HORN_PLATE_T, the coupling's room radius) on the horn face (TT_HORN_Z). It carries four horn screws,
  counterbored from the top over SERVO_SCREW_GRIP of plate, on the horn's bolt circle at TT_COUPLING_DEG - 45 and
  every 90 deg on from there: 0, 90, 180 and 270, midway between the coupling's axes (R10). The horn's spline lets the
  real horn be set at that clocking. The vendor STS3215's horn is fused into its solid, so the model's horn holes stay
  where the STEP has them (R11). The horn screws are the servo's own (HORN_SCREW_CLEAR), not in the BOM. The centre
  hole (HORN_CENTRE_HOLE_D) goes through. The horn's centre screw is left out, so the servo slides off its spline.
- Two columns on the A axes (TT_COUPLING_DEG and + 180, on TT_DISCS[0]), MIN_WALL round an A screw's head, up to
  TT_RUN_CLEAR under the hub's shoulder. Past the plate's edge they flare out at 45 deg. Above them, pads the
  coupling's room radius at most, up to the lower disc's raised A bosses.
- Each A screw comes up from below through a notch open outward (M3_HEAD_D + FIT_SLIP wide, through the plate and the
  column's side) to its seat, MIN_WALL under the pad's top. It runs through the pad and the disc's raised boss to an A
  nut on the disc's flat top, held in the A-nut keeper (cad.parts.arm_pan_nut_keeper, R18). The adapter books the A
  screws; the keeper books the nuts. A nut clears the spacer's underside by TT_DISC_BOSS_H
  (cad.parts.arm_pan_spacer).

Assembly: cad.pan_coupling's order. The horn goes onto the plate on the bench, its screws down from the top, since
the lower disc's links cover them once it's in. The adapter goes up last of the coupling, and the A screws come up
the notches with a 2.5 mm key into the keeper's nuts. On their way up, the A screws' heads pass the horn's rim
(STS3215_GEOM.horn_d / 2) with nothing to spare.

The deliberate MIN_WALL exception is the pads. They stop at the coupling's room radius, inside the hub's bore, so they
leave (room radius - TT_DISCS[0] - M3_CLEAR / 2) = 1.55 mm outside the A screw's hole. That matches the disc's boss on
them.

Print pose: on the plate's underside, turned so the notches lie along x. The seats are flat bridges M3_HEAD_D +
FIT_SLIP across, carried along their long edges.
"""
from __future__ import annotations

import functools
import math

from build123d import Align, Box, Cone, Location, Part

from cad import params as P
from cad import turntable
from cad.fasteners import counterbore, screw_length
from cad.part import BuiltPart
from cad.parts.femur import _EPS, _OVER, _zcyl


def _pan_z() -> float:
    """The arm frame's origin, torso z."""
    return P.BODY_TOP_Z + P.ARM_BASE_PAN_Z


def a_axes() -> list[tuple[float, float]]:
    """The coupling's A axes, arm-frame xy, on TT_DISCS[0]."""
    R = P.TT_DISCS[0]
    return [(R * math.cos(math.radians(a)), R * math.sin(math.radians(a)))
            for a in (P.TT_COUPLING_DEG, P.TT_COUPLING_DEG + 180.0)]


def horn_holes() -> list[tuple[float, float]]:
    """The horn screws, arm-frame xy: on the horn's bolt circle at TT_COUPLING_DEG - 45 and every 90 deg on (R10)."""
    r = P.STS3215_GEOM.horn_bolt_circle / 2
    return [(r * math.cos(math.radians(P.TT_COUPLING_DEG - 45.0 + 90.0 * k)),
             r * math.sin(math.radians(P.TT_COUPLING_DEG - 45.0 + 90.0 * k))) for k in range(P.STS3215_GEOM.horn_bolts)]


def heights() -> dict[str, float]:
    """Arm z of the adapter's levels."""
    pz = _pan_z()
    t = P.TT_DISCS[2]
    face = P.TT_HORN_Z - pz
    pad_top = P.TT_DISC_Z[0] - pz - t / 2 - P.TT_DISC_BOSS_H     # the lower disc's raised A bosses
    col_top = min(P.TT_HUB_BOTTOM_Z - pz - P.TT_RUN_CLEAR, pad_top)
    return {"face": face, "plate_top": face + P.TT_HORN_PLATE_T, "col_top": col_top, "pad_top": pad_top,
            "seat": pad_top - P.MIN_WALL}


def a_screw() -> int:
    """The A screws: head on the seat, up through the pad and the lower disc's raised A boss to the nut on its top."""
    h = heights()
    return screw_length(h["pad_top"] - h["seat"] + P.TT_DISC_BOSS_H + P.TT_DISCS[2])


@functools.cache
def build() -> BuiltPart:
    h = heights()
    room = turntable.coupling_room()
    w = P.M3_HEAD_D + P.FIT_SLIP
    r_col = w / 2 + P.MIN_WALL
    if h["seat"] - P.M3_HEAD_H < h["face"] or h["col_top"] <= h["plate_top"]:
        raise ValueError(f"no room for the A screws' heads and columns between the horn and the lower disc: {h}")
    solid = _zcyl(room.r, h["face"], h["plate_top"])
    rise = h["col_top"] - h["plate_top"] + _EPS
    flare = Part(Cone(room.r, room.r + rise, rise, align=(Align.CENTER, Align.CENTER, Align.MIN)).moved(
        Location((0, 0, h["plate_top"] - _EPS))).wrapped)        # out from the plate's edge at 45 deg
    for x, y in a_axes():
        solid += _zcyl(r_col, h["plate_top"] - _EPS, h["col_top"], x, y) & flare
        if h["pad_top"] > h["col_top"]:
            pad = _zcyl(r_col, h["col_top"] - _EPS, h["pad_top"], x, y)
            solid += pad & _zcyl(room.r, h["col_top"] - _EPS, h["pad_top"])          # inside the hub's bore
    for x, y in horn_holes():
        solid -= _zcyl(P.HORN_SCREW_CLEAR / 2, h["face"] - _OVER, h["plate_top"] + _OVER, x, y)
        solid -= counterbore(P.TT_HORN_PLATE_T - P.SERVO_SCREW_GRIP + _OVER).moved(
            Location((x, y, h["face"] + P.SERVO_SCREW_GRIP)))
    solid -= _zcyl(P.HORN_CENTRE_HOLE_D / 2, h["face"] - _OVER, h["plate_top"] + _OVER)
    for (x, y), a in zip(a_axes(), (P.TT_COUPLING_DEG, P.TT_COUPLING_DEG + 180.0)):
        notch = Box(r_col + _OVER, w, h["seat"] - h["face"] + _OVER, align=(Align.MIN, Align.CENTER, Align.MIN))
        solid -= _zcyl(w / 2, h["face"] - _OVER, h["seat"], x, y)
        solid -= Part(notch.moved(Location((x, y, h["face"] - _OVER), (0, 0, a))).wrapped)
        solid -= _zcyl(P.M3_CLEAR / 2, h["seat"] - _EPS, h["pad_top"] + _OVER, x, y)
    solid = Part(solid.wrapped)
    turn = Location((0, 0, 0), (0, 0, -P.TT_COUPLING_DEG))          # the notches along x
    bb = solid.moved(turn).bounding_box()
    return BuiltPart(
        name="arm_pan_horn_adapter", solid=solid, material=P.ARM_MATERIAL, print_class="link",
        print_location=Location((-bb.min.X, -bb.min.Y, -bb.min.Z)) * turn,
        datums={"horn_face": Location((0, 0, h["face"])), "pad_top": Location((0, 0, h["pad_top"]))},
        screws=[a_screw()] * len(a_axes()), nuts=0, nut_pockets=[])
