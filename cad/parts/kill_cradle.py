"""Kill switch cradle: holds the kill switch at the deck's rear edge (R31).

It is what is left of the lidar mast's foot: the lidar and its mast came off on 2026-12-04 (the arm's wrist camera
is the robot's only sensor), and the foot, its bolts and the cradle stay as they were.

Local frame: origin on the deck's top face under the kill switch's centre (COMPONENT_POS "kill_switch"), z up;
`location()` places it in the body frame.
- Foot (KILL_FOOT, KILL_FOOT_T) on the deck, over the battery bay: four M3 up from under the deck into hex
  pockets in bosses on its top (KILL_FOOT_BOLTS, KILL_BOSS_T); their heads sit in the room DECK_Z leaves over
  the pack.
- Cradle at the deck's rear edge: MIN_WALL walls round the switch's sides and front, KILL_CRADLE_H tall, its
  operating face (-x) flush with the body's rear (BODY_REAR_X), clear of the pack's path (over the deck) and of the
  rear legs' sweep. A strap (KILL_STRAP) holds it down: over its top, down outside each side wall, through a slot in
  the foot and the deck beside the wall (`strap_slots`), and across under the deck. Pressing the switch pushes it
  onto the front wall.
Print pose: on its foot; nothing overhangs.
"""
from __future__ import annotations

import functools

from build123d import Location, Part

from cad import body
from cad import params as P
from cad.fasteners import clearance_hole, nut_pocket, screw_length
from cad.part import BuiltPart
from cad.parts.femur import _EPS, _OVER, _box


def _origin() -> tuple[float, float]:
    """The kill switch's centre in plan, body frame: the cradle's local origin."""
    return P.COMPONENT_POS["kill_switch"][0], P.COMPONENT_POS["kill_switch"][1]


def location() -> Location:
    """The cradle's frame in the body frame."""
    x, y = _origin()
    return Location((x, y, P.DECK_Z + P.DECK_T))


def _local(x: float, y: float) -> tuple[float, float]:
    ox, oy = _origin()
    return x - ox, y - oy


def cradle() -> tuple[float, float]:
    """The cradle's side walls: the |y| of their inner and outer faces off the switch's centre line (FIT_SLIP round
    the switch, MIN_WALL thick)."""
    inner = P.VENDOR["kill_switch"].size[1] / 2 + P.FIT_SLIP / 2
    return inner, inner + P.MIN_WALL


def strap_slots():
    """The kill switch strap's two slots (plan, body frame): DECK_TIE_SLOT, DECK_TIE_GAP outside each side wall at
    the switch's middle; they run through the cradle's foot and the deck."""
    a, c = P.DECK_TIE_SLOT
    x, y0 = _origin()
    y = cradle()[1] + P.DECK_TIE_GAP + c / 2
    return [body._rect(x - a / 2, x + a / 2, y0 + sy * y - c / 2, y0 + sy * y + c / 2) for sy in (-1, 1)]


@functools.cache
def build() -> BuiltPart:
    fx0, fx1, half = P.KILL_FOOT
    (x0, y0), (x1, y1) = _local(fx0, -half), _local(fx1, half)
    f, w = P.KILL_FOOT_T, P.MIN_WALL
    ks_y = cradle()[0]
    ks_x1 = P.VENDOR["kill_switch"].size[0] / 2 + P.FIT_SLIP / 2  # the switch's front face, FIT_SLIP off it
    boss = (P.M3_NUT_AF + 2 * P.M3_NUT_WALL) / 3 ** 0.5          # a boss's half-size: the walled hex's corner
    bolts = [_local(bx, by) for bx, by in P.KILL_FOOT_BOLTS]
    solid = _box(x0, x1, y0, y1, 0, f)                            # the cradle and the bolts' bosses fill it
    for lx, ly in bolts:
        solid += _box(lx - boss, lx + boss, ly - boss, ly + boss, f - _EPS, P.KILL_BOSS_T)

    # the cradle: walls round the switch's sides and front, its rear (operating) face on the body's rear
    z_top = f + P.KILL_CRADLE_H
    for sgn in (-1, 1):
        solid += _box(x0, ks_x1 + w, sgn * ks_y, sgn * (ks_y + w), f - _EPS, z_top)
    solid += _box(ks_x1, ks_x1 + w, -ks_y - w, ks_y + w, f - _EPS, z_top)
    ox, oy = _origin()
    for f_slot in strap_slots():                                  # the strap's slots through the foot
        solid -= body.prism(f_slot.moved(Location((-ox, -oy, 0))), -_OVER, f + _OVER)

    pockets = []
    for lx, ly in bolts:                                          # M3 up from under the deck, nuts on top
        solid -= clearance_hole(P.KILL_BOSS_T + 2 * _OVER).moved(Location((lx, ly, -_OVER)))
        loc = Location((lx, ly, P.KILL_BOSS_T), (180, 0, 0))     # pocket opening on the boss's top, +z down into it
        solid -= nut_pocket().moved(Location((lx, ly, P.KILL_BOSS_T + _EPS), (180, 0, 0)))
        pockets.append(loc)
    solid = Part(solid.wrapped)

    bb = solid.bounding_box()
    grip = P.DECK_T + P.KILL_BOSS_T - P.M3_NUT_DEPTH              # the deck under the head, then the boss under the nut
    return BuiltPart(
        name="kill_cradle", solid=solid, material=P.BODY_MATERIAL, print_class="frame",
        print_location=Location((-bb.min.X, -bb.min.Y, -bb.min.Z)),
        datums={"switch": Location((0, 0, f))},
        screws=[screw_length(grip)] * len(P.KILL_FOOT_BOLTS), nuts=len(pockets), nut_pockets=pockets,
    )
