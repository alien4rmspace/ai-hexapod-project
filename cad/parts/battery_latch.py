"""Battery latch: a paddle behind the pack's rear face that swings a quarter turn down under the pack.

Battery frame (cad.body.battery_location places it, with the rail). The paddle (LATCH_T thick, LATCH_W
wide, its pivot end round) stands on the centre line against the rail's rear bar, LATCH_UP above the
pack's underside, so the pack can't slide out rearward. Its pivot is an M3 along x: the head on the
paddle's rear face, the nut in the rail's rear bar (battery_rail.pivot_slot). The pack pushes along that
screw, not about it, so it can't swing the paddle open; the screw, snug, holds it upright.
Release (from behind the robot, one tool): back the screw off a turn with a hex key, swing the paddle a
quarter turn about it (`open_location`) so it lies across the bar's rear face, under the pack's
underside (LATCH_CLEAR), and slide the pack out over it.
Print pose: on its front face; the pivot hole stands vertical.
"""
from __future__ import annotations

import functools

from build123d import Location, Part

from cad import params as P
from cad.fasteners import clearance_hole, screw_length
from cad.part import BuiltPart
from cad.parts import battery_rail
from cad.parts.coxa_bracket import _zcyl
from cad.parts.femur import _OVER, _box, _frame


def open_location() -> Location:
    """The open paddle relative to the closed one (battery frame): a quarter turn about the pivot screw."""
    p = (battery_rail.rear_face_x(), 0.0, battery_rail.pivot_z())
    return Location(p) * Location((0, 0, 0), (90, 0, 0)) * Location(tuple(-c for c in p))


@functools.cache
def build() -> BuiltPart:
    x1 = battery_rail.rear_face_x()
    x0 = x1 - P.LATCH_T
    zp, r = battery_rail.pivot_z(), P.LATCH_W / 2
    solid = _box(x0, x1, -r, r, zp, P.LATCH_UP)
    end = _zcyl(r, -P.LATCH_T / 2, P.LATCH_T / 2).moved(Location((x0 + P.LATCH_T / 2, 0, zp), (0, 90, 0)))
    solid += end                                                        # round about the pivot: it swings clear
    solid -= clearance_hole(P.LATCH_T + 2 * _OVER).moved(Location((x0 - _OVER, 0, zp), (0, 90, 0)))
    solid = Part(solid.wrapped)

    turn = Location((0, 0, 0), (0, 90, 0))                              # print pose: the front (+x) face down
    bb = solid.moved(turn).bounding_box()
    head = _frame((x0, 0.0, zp), (-1, 0, 0), (0, 0, 1))                  # the pivot screw's head seat, +z out of it
    return BuiltPart(
        name="battery_latch", solid=solid, material=P.BODY_MATERIAL, print_class="frame",
        print_location=Location((-bb.min.X, -bb.min.Y, -bb.min.Z)) * turn,
        datums={"pivot_head": head},
        screws=[screw_length(P.LATCH_T + P.M3_NUT_WALL)], nuts=0, nut_pockets=[],
    )
