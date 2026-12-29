"""The turntable's hub (spec 5.4, R8): the printed tube that turns in the two 6808s' inner races and carries the new
bracket on its top face, with the coupling's hub-side half in its web.

Arm frame (cad.turntable.ARM_FRAME: origin on the pan output, torso axes); arm.pan_output() places it in the torso.
Heights below are torso z.
- Shoulder (TT_HUB_LIP_T, TT_HUB_BOTTOM_Z up to the lower bearing's bottom): under the lower inner race, out to
  TT_RACE_FACE_D (43), the inner ring's abutment (R17): the 2RS seal lies outside it, and nothing of the hub reaches
  past it, so the hub clears the seal's face. The land is unverified: measure the inner ring's shoulder on the
  bearings in hand. It is the hub's hard stop: the hub goes into the bearings from below (R8), so above its shoulder
  nothing of it is wider than the seat; the outer races' seating error (Task 3's carry-forward) becomes the hub's
  axial play, not preload.
- Tube (TT_HUB_SEAT_D, the races' 40 mm bore: R14, a light press, since a printed outside comes out at or a little
  over nominal; unverified until printed) through both inner races, up to the top face (TT_HUB_TOP_Z), where the clamp
  ring (cad.parts.arm_pan_clamp) slides over it onto the upper inner race. Between the two seats it is relieved
  TT_HUB_RELIEF (45 deg ends), so each race presses on its own seat's width only. Its top outer edge has a
  TT_BED_CHAMFER lead-in: the bed edge, and the edge that enters the races.
- Bore (TT_HUB_BORE_D, MIN_WALL inside the relief): r 16.9, the coupling's room (r 16, cad.turntable.coupling_room)
  and 0.9 more, not TT_RUN_CLEAR: the coupling turns with the hub, so only its offset and float (TT_COUPLING_OFFSET,
  TT_COUPLING_FLOAT) move it against the bore.
- Web (TT_CLAMP_T, beside the clamp ring) across the bore's top, the new bracket's seat:
  - three M3s up through it into the bracket's flange (cad.turntable.hub_bolts, R10). Their heads sit on its
    underside in the empty bore, a counterbore's clearance (M3_HEAD_D + FIT_SLIP) inside the bore's wall. The hub
    books the screws; the bracket books their nuts (Task 5).
  - two bosses under it on the coupling's A axes (TT_COUPLING_DEG and +180, on TT_DISCS[0]), down to TT_WEB_BOSS_Z,
    each with a pad TT_DISC_BOSS_D across and TT_DISC_BOSS_H tall under it. The upper disc's top face bears on the
    pads, so its links clear the bosses.
  - In each boss is a side-loaded NutSlot for the A' nut, walled all round (M3_NUT_WALL), its top the web's underside,
    so the A' screw's tip goes up into the web's hole. Its channel runs along x toward the axis, a nut's length past
    the boss, under the web (R15): the nut is offered up beside the boss through the empty bore and slid in under the
    web, and nothing is cut in the web's underside, which the hub's bolts' heads bear on. The A' screws are the
    coupling's to book; the hub books the nuts.
  - The bolts stay at 90, 180 and 270 deg (R15). A groove in the web's underside for the A' nuts' path would pass 0.38
    from the 90 and 270 deg holes, and turning them the 36 deg it takes to leave MIN_WALL would put their heads on the
    coupling's B' heads at 135 and 315; with the slots under the web there is no groove.

Assembly (R8, R10; the A' nuts before the bracket):
1. Press the hub up through both bearings from below (back the upper inner race from above), its shoulder under the
   lower one.
2. Clamp ring over the top.
3. The A' nuts into the web's slots, through the empty bore: each goes up beside its boss, its corner clear of the
   boss's inner face (its centre within 0.18 mm of the arm's y-z plane), to under the web, then slides along its
   channel into the slot, where it rests on the slot's floor. The hub's bolts aren't in yet: the heads of those at 90
   and 270 deg would stand in that way.
4. The bracket, its flange on the hub's top, with the hub's bolts from below through the bore.
5. The coupling from below (cad.pan_coupling's order).

Print pose: upside down, on the top face. The bed chamfer is on the tube's edge. The web's underside, the bosses and
the pads face up. The NutSlots' floors are flat bridges a nut's width (M3_NUT_AF) across, carried along their long
edges, their channels square to y.

The one exception to the print rules is the shoulder's race face. It faces down in this pose: a flat ring
(TT_RACE_FACE_D - TT_HUB_SEAT_D) / 2 = 1.5 mm wide (about four perimeters) out from the tube, which the slicer prints
unsupported. Upright, the web's 33.8 mm underside would be a far wider bridge, and a 45 deg support under the ring
would fill the lower inner race's seat. The face is the hard stop under the lower race, so any droop on it shows as
the hub's axial play.
"""
from __future__ import annotations

import functools
import math

from build123d import Align, Axis, Cone, Location, Part, Plane, Polygon, revolve

from cad import params as P
from cad import turntable
from cad.fasteners import NutSlot, clearance_hole, nut_slot, screw_length
from cad.part import BuiltPart
from cad.parts.femur import _OVER, _box, _zcyl


def _pan_z() -> float:
    """The arm frame's origin, torso z."""
    return P.BODY_TOP_Z + P.ARM_BASE_PAN_Z


def a_axes() -> list[tuple[float, float]]:
    """The coupling's A axes (arm-frame xy) the web's bosses stand on: TT_COUPLING_DEG and +180, on TT_DISCS[0]."""
    R = P.TT_DISCS[0]
    return [(R * math.cos(math.radians(a)), R * math.sin(math.radians(a)))
            for a in (P.TT_COUPLING_DEG, P.TT_COUPLING_DEG + 180.0)]


def a_slots() -> list[NutSlot]:
    """The web's A' NutSlots, arm frame: each on the web's underside (its face toward the A' screw's free end), +z down
    toward its head, the channel (+x) along the arm's x toward the axis."""
    z = P.TT_HUB_TOP_Z - P.TT_CLAMP_T - _pan_z()
    # 180 about y turns +x to -x and +z down; 180 about x keeps +x and turns +z down
    return [NutSlot(Location((x, y, z), (0.0, 180.0, 0.0) if x > 0 else (180.0, 0.0, 0.0))) for x, y in a_axes()]


def bolt_screw() -> int:
    """The hub's bolts' length (cad.turntable.hub_bolts): head on the web's underside, nut pocketed in the bracket's
    flange top."""
    return screw_length(P.TT_CLAMP_T + P.TT_FLANGE_T - P.M3_NUT_DEPTH)


def _relief(r: float, z0: float, z1: float) -> Part:
    """Cutter for the tube's relief between its seats: TT_HUB_RELIEF inside radius r from z0 to z1, its ends 45 deg (so
    the step facing the bed in the print pose isn't a flat overhang)."""
    d = P.TT_HUB_RELIEF
    pts = [(r, z0), (r - d, z0 + d), (r - d, z1 - d), (r, z1), (r + _OVER, z1), (r + _OVER, z0)]
    return Part(revolve(Polygon(*pts, align=None).moved(Plane.XZ.location), Axis.Z).wrapped)


def _lead_in(r: float, z_top: float) -> Part:
    """Cutter for a TT_BED_CHAMFER 45 deg chamfer round a tube of radius r at its top edge z_top."""
    c = P.TT_BED_CHAMFER
    ring = _zcyl(r + _OVER, z_top - c, z_top + _OVER)
    keep = Cone(r, r - c - _OVER, c + _OVER, align=(Align.CENTER, Align.CENTER, Align.MIN)).moved(
        Location((0.0, 0.0, z_top - c)))
    return Part((ring - keep).wrapped)


@functools.cache
def build() -> BuiltPart:
    pz = _pan_z()
    z_bot = P.TT_HUB_BOTTOM_Z - pz                          # the shoulder's underside
    z_race = P.TT_BEARING_Z[0] - pz                         # its race face: the lower inner race's bottom
    z_web = P.TT_HUB_TOP_Z - P.TT_CLAMP_T - pz              # the web's underside: the upper inner race's top
    z_top = P.TT_HUB_TOP_Z - pz
    z_boss = P.TT_WEB_BOSS_Z - pz
    z_pad = z_boss - P.TT_DISC_BOSS_H
    r_seat, r_bore = P.TT_HUB_SEAT_D / 2, P.TT_HUB_BORE_D / 2

    solid = _zcyl(P.TT_RACE_FACE_D / 2, z_bot, z_race) + _zcyl(r_seat, z_race, z_top)
    solid -= _zcyl(r_bore, z_bot - _OVER, z_web)
    solid -= _relief(r_seat, P.TT_BEARING_Z[0] + P.BEARING_6808[2] - pz, P.TT_BEARING_Z[1] - pz)
    solid -= _lead_in(r_seat, z_top)

    gx = (P.M3_NUT_AF + 2 * P.M3_NUT_WALL) / math.sqrt(3)  # a NutSlot's walled hex: corners along its x
    gy = (P.M3_NUT_AF + 2 * P.M3_NUT_WALL) / 2               # flats across its y
    run = gx + 2 * P.M3_NUT_AF / math.sqrt(3)                # past the boss's inner edge by a nut's length
    slots = a_slots()
    for (x, y), slot in zip(a_axes(), slots):
        solid += _box(x - gx, x + gx, y - gy, y + gy, z_boss, z_web + _OVER) & _zcyl(r_seat, z_boss, z_web + _OVER)
        solid += _zcyl(P.TT_DISC_BOSS_D / 2, z_pad, z_boss, x, y)
    for (x, y), slot in zip(a_axes(), slots):
        solid -= nut_slot(run, slot.depth).moved(slot)
        solid -= _zcyl(P.M3_CLEAR / 2, z_pad - _OVER, z_top + _OVER, x, y)
    for x, y in turntable.hub_bolts():
        solid -= clearance_hole(P.TT_CLAMP_T + 2 * _OVER).moved(Location((x, y, z_web - _OVER)))

    solid = Part(solid.wrapped)
    flip = Location((0.0, 0.0, 0.0), (180.0, 0.0, 0.0))     # upside down: the top face on the bed
    bb = solid.moved(flip).bounding_box()
    return BuiltPart(
        name="arm_pan_hub", solid=solid, material=P.ARM_MATERIAL, print_class="link",
        print_location=Location((-bb.min.X, -bb.min.Y, -bb.min.Z)) * flip,
        datums={"pan_output": Location(), "race_lower": Location((0.0, 0.0, z_race)),   # the lower inner race's bottom
                "top": Location((0.0, 0.0, z_top))},
        screws=[bolt_screw()] * len(turntable.hub_bolts()), nuts=len(slots), nut_pockets=slots)
