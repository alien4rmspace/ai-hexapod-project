"""Body spacer wall: ties the bottom and top plates together (one at each of BODY_SPACERS).

Local frame: the wall's centre, its columns along x, z = body z; cad.body.spacer_locations places it.
It stands from the bottom plate's top (z -4.85) to the top plate's thickened underside over it
(z 31.15: the plate is BODY_TOP_SPACER_T there).
- Two bolt columns (BODY_SPACER_BOSS) BODY_SPACER_PITCH apart, joined by a web BODY_SPACER_T thick,
  flush with the columns' +y faces.
- Each column takes two M3 bolts, heads counterbored flush with MIN_WALL under them: one from above
  through the top plate (M3 x 8), one from below through the bottom plate (M3 x 10). Nothing stands on
  the top plate, so the arm pad's keep-out and the deck stay clear. Every printed-to-printed joint is
  a through-bolt with a nut, no threads in plastic.
- Each bolt's nut sits in a side-loaded slot (R21) near the column's end, its channel running out of the
  column's end face along x; the slot keeps the yaw stack's 2.1 mm faces (R24) toward the column's end,
  so the bolt pulls the nut onto PETG. The nuts go in from the ends before the wall is bolted up.
Print pose: on its flat +y face, so the slots' faces stand vertical (no bridges) and the bolt holes lie
along y (M3, below PRINT_TEARDROP_MIN_D).
"""
from __future__ import annotations

import functools

from build123d import Location, Part

from cad import body
from cad import params as P
from cad.fasteners import NutSlot, clearance_hole, nut_slot, screw_length
from cad.part import BuiltPart
from cad.parts.femur import _OVER, _box, _frame, pitch_stack


def columns() -> tuple[float, float]:
    """The two bolt columns' x in the wall's frame."""
    return (-P.BODY_SPACER_PITCH / 2, P.BODY_SPACER_PITCH / 2)


def slot_face() -> float:
    """PETG between a nut slot and the column's end: the yaw stack's slot faces (R24)."""
    return (P.PITCH_ARM_T - P.M3_NUT_DEPTH) / 2


@functools.cache
def build() -> BuiltPart:
    zb, zt = body.bottom_z()[1], body.top_z()[1] - P.BODY_TOP_SPACER_T
    bx, by = P.BODY_SPACER_BOSS
    wall, d = slot_face(), P.M3_NUT_DEPTH
    c0, c1 = columns()
    if bx / 2 < (P.M3_NUT_AF + 2 * P.M3_NUT_WALL) / 3 ** 0.5 or by < P.M3_NUT_AF + 2 * P.M3_NUT_WALL:
        raise ValueError("BODY_SPACER_BOSS leaves under M3_NUT_WALL round a column's nut slots")

    solid = _box(c0 - bx / 2, c1 + bx / 2, by / 2 - P.BODY_SPACER_T, by / 2, zb, zt)     # web
    for c in (c0, c1):
        solid += _box(c - bx / 2, c + bx / 2, -by / 2, by / 2, zb, zt)

    slots = []
    for c in (c0, c1):
        out = (1.0 if c > 0 else -1.0, 0.0, 0.0)                     # the channel runs out of this end
        solid -= clearance_hole(zt - zb + 2 * _OVER).moved(Location((c, 0, zb - _OVER)))
        top = NutSlot(_frame((c, 0, zt - wall - d), (0, 0, 1), out))   # bolt from above: +z toward its head
        bot = NutSlot(_frame((c, 0, zb + wall + d), (0, 0, -1), out))  # bolt from below
        for slot in (top, bot):
            solid -= nut_slot(bx / 2 + _OVER).moved(slot)
            slots.append(slot)
    solid = Part(solid.wrapped)

    # print pose: the +y face down on the bed (a quarter turn about x)
    turn = Location((0, 0, 0), (-90, 0, 0))
    bb = solid.moved(turn).bounding_box()
    print_location = Location((-bb.min.X, -bb.min.Y, -bb.min.Z)) * turn

    s = pitch_stack(P.STS3215_GEOM)
    top_grip = P.BODY_TOP_SPACER_T - P.M3_HEAD_H + wall               # top plate under the head, then the slot face
    bottom_grip = (s.arm_in - s.arm_out) - P.M3_HEAD_H + wall        # bottom plate above its counterbore, the face
    return BuiltPart(
        name="body_spacer", solid=solid, material="PETG", print_class="frame",
        print_location=print_location, datums={"column_0": Location((c0, 0, 0)), "column_1": Location((c1, 0, 0))},
        screws=[screw_length(top_grip), screw_length(bottom_grip)] * len(columns()), nuts=len(slots),
        nut_pockets=slots,
    )
