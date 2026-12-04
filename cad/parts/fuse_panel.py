"""Fuse access panel: the fuse's seat, a structural panel bolted under the floor (spec 2026-12-02 section 4a).

Body frame (cad.body). Once the box is closed the fuse inside the main box can't be reached from above, so it rides
on this panel, which closes an opening in the bottom plate under it (`body_bottom.fuse_opening`) and drops out with it.
- A FUSE_PANEL_T doubler under the floor, z bottom_z()[0] - FUSE_PANEL_T .. bottom_z()[0] (a lap, not a flush rebate:
  the plan's call, Ruling 4), FUSE_PANEL_LIP past the opening's long sides. At the rear it stops at the XT60's
  finger opening (`body_bottom.xt60_opening`), at the front at the arm pad's footprint, and it leaves M3_HEAD_D / 2 +
  MIN_WALL round W2's foot bolt head it would cover (`outline`).
- A plug rises from it into the opening to BODY_FLOOR_TOP_Z, FIT_SLIP / 2 inside the opening's edge all round (a slip
  fit), so it bears on the edge and carries the floor's shear in bearing; it is solid where the fuse sits.
- The fuse stands on the plug, strapped down through a FEMUR_TIE_SLOT pair either side of it, one through each of the
  plug's tabs (FUSE_PANEL_NOTCH, Ruling 31), the strap flush in a TIE_STRAP_RECESS channel across the underside.
- Four M3 up from below (`bolt_points`, two on each long side, FUSE_PANEL_BOLT_DX either side of the fuse's middle),
  heads counterbored flush in the underside, each into a nut in a pocket opening on the floor's top face. The panel
  owns the screws, the bottom plate the nuts.
Print pose: on its underside; the counterbores' steps and the strap channel are short bridges.
"""
from __future__ import annotations

import functools

from build123d import Face, Location, Part, Vector

from cad import body
from cad import params as P
from cad.fasteners import clearance_hole, counterbore, screw_length
from cad.part import BuiltPart
from cad.parts import body_bottom
from cad.parts.femur import _EPS, _OVER, _box


def _z() -> tuple[float, float]:
    """The panel's underside and top (the floor's underside)."""
    z0 = body.bottom_z()[0]
    return z0 - P.FUSE_PANEL_T, z0


def bolt_points() -> list[tuple[float, float]]:
    """The panel's bolts' axes (x, y), body frame: on the middle of the lip along each of the opening's long sides,
    FUSE_PANEL_BOLT_DX either side of the fuse's middle."""
    fx, fy, *_ = P.COMPONENT_POS["fuse"]
    off = P.VENDOR["fuse"].size[1] / 2 + P.FIT_SLIP + P.FUSE_PANEL_LIP / 2
    return [(fx + sx * P.FUSE_PANEL_BOLT_DX, fy + sy * off) for sy in (1, -1) for sx in (-1, 1)]


def tie_slots() -> list[Face]:
    """The strap's two slots (plan, body frame): FEMUR_TIE_SLOT turned (its length along the fuse), one in each of the
    plug's tabs, DECK_TIE_GAP off the fuse's long sides at its middle."""
    fx, fy, *_ = P.COMPONENT_POS["fuse"]
    w, length, _ = P.FEMUR_TIE_SLOT
    half = P.VENDOR["fuse"].size[1] / 2 + P.DECK_TIE_GAP
    return [body._rect(fx - length / 2, fx + length / 2, *sorted((fy + sy * half, fy + sy * (half + w))))
            for sy in (-1, 1)]


def lap() -> Face:
    """The panel's lap's rectangle under the floor: FUSE_PANEL_LIP past the opening's long sides; from the XT60's
    opening's front edge (the floor between the two openings) to the arm pad's footprint (kept whole)."""
    fx, fy, *_ = P.COMPONENT_POS["fuse"]
    half = P.VENDOR["fuse"].size[1] / 2 + P.FIT_SLIP + P.FUSE_PANEL_LIP
    x0 = body_bottom.xt60_opening().bounding_box().max.X
    return body._rect(x0, P.ARM_PAD_X - P.ARM_PAD_HALF, fy - half, fy + half)


@functools.cache
def outline() -> Face:
    """The panel's plan under the floor: its lap (`lap`), M3_HEAD_D / 2 + MIN_WALL clear of every wall foot bolt's head
    (W2's at (66.5, -38))."""
    face = lap()
    r = P.M3_HEAD_D / 2 + P.MIN_WALL
    for x, y in body_bottom.wall_bolt_holes():
        if face.distance_to(Vector(x, y, 0)) < r:
            face = body._one(face.cut(body._disc(r, x, y)))
    return face


@functools.cache
def build() -> BuiltPart:
    z_under, z0 = _z()
    solid = body.prism(outline(), z_under, z0)
    solid += body.prism(body_bottom.fuse_seat(P.FIT_SLIP / 2), z0 - _EPS, P.BODY_FLOOR_TOP_Z)
    solid -= body.prism(tie_slots(), z_under - _OVER, P.BODY_FLOOR_TOP_Z + _OVER)
    fx = P.COMPONENT_POS["fuse"][0]
    ys = [s.center().Y for s in tie_slots()]
    a = P.FEMUR_TIE_SLOT[1] / 2
    solid -= _box(fx - a, fx + a, min(ys), max(ys), z_under - _OVER, z_under + P.TIE_STRAP_RECESS)   # the strap
    for x, y in bolt_points():
        at = Location((x, y, z_under - _OVER))
        solid -= clearance_hole(P.FUSE_PANEL_T + 2 * _OVER).moved(at)
        solid -= counterbore(P.M3_HEAD_H + _OVER).moved(at)
    solid = Part(solid.wrapped)

    bb = solid.bounding_box()
    print_location = Location((-bb.min.X, -bb.min.Y, -bb.min.Z))       # print pose: on its underside
    z_bot0, z_bot1 = body.bottom_z()
    grip = (P.FUSE_PANEL_T - P.M3_HEAD_H) + (z_bot1 - z_bot0 - P.M3_NUT_DEPTH)   # the panel over the head, the floor
    return BuiltPart(                                                            # under the nut
        name="fuse_panel", solid=solid, material=P.BODY_MATERIAL, print_class="frame",
        print_location=print_location, datums={}, screws=[screw_length(grip)] * len(bolt_points()),
        nuts=0, nut_pockets=[],
    )
