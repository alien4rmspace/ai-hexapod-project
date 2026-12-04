"""Lidar mast: lifts the D500 so its scan plane clears the legs; its foot also holds the kill switch.

Local frame: origin on the deck's top face under the lidar's centre (LIDAR_XY), z up; `location()` places
it in the body frame. Its height is cad.body.lidar_mast_h(): the lidar's base (COMPONENT_POS "d500", the
scan plane LIDAR_SCAN_Z less D500_SCAN_H) over the deck's top; zero if the deck already clears the legs.
- Foot (MAST_FOOT, MAST_FOOT_T) on the deck, over the battery bay: four M3 up from under the deck into hex
  pockets in bosses on its top (MAST_FOOT_BOLTS, MAST_BOSS_T); their heads sit in the room DECK_Z leaves over
  the pack.
- Tube (MAST_COLUMN square, MIN_WALL walls) up from the foot; the lidar's lead runs inside it and leaves by
  a window at its foot (MAST_CABLE_WINDOW) toward the Jetson. At the top it flares at PRINT_OVERHANG_DEG to a
  square seat (MAST_SEAT, MAST_SEAT_T) under the lidar, whose own screws come up through it (D500_HOLE_PITCH,
  ESTIMATE). The seat is a ring: its opening keeps MIN_WALL round those holes.
- Kill switch cradle at the deck's rear edge (R31): MIN_WALL walls round the switch's sides and front,
  KILL_CRADLE_H tall, its operating face (-x) flush with the body's rear (BODY_REAR_X), clear of the pack's
  path (over the deck) and of the rear legs' sweep. A strap (KILL_STRAP) holds it down: over its top, down
  outside each side wall, through a slot in the foot and the deck beside the wall (`strap_slots`), and across
  under the deck. Pressing the switch pushes it onto the front wall.
Print pose: on its foot; the flare and the seat rise at 45 deg, nothing overhangs.
"""
from __future__ import annotations

import functools

from build123d import Location, Part, Plane, Rectangle, loft

from cad import body
from cad import params as P
from cad.fasteners import clearance_hole, nut_pocket, screw_length
from cad.part import BuiltPart
from cad.parts.femur import _EPS, _OVER, _box


def location() -> Location:
    """The mast's frame in the body frame."""
    return Location((P.LIDAR_XY[0], P.LIDAR_XY[1], P.DECK_Z + P.DECK_T))


def _frustum(a0: float, a1: float, z0: float, z1: float) -> Part:
    """A square frustum, side a0 at z0 to side a1 at z1, centred on the z axis."""
    return Part(loft([Plane.XY.offset(z0) * Rectangle(a0, a0), Plane.XY.offset(z1) * Rectangle(a1, a1)]).wrapped)


def _local(x: float, y: float) -> tuple[float, float]:
    return x - P.LIDAR_XY[0], y - P.LIDAR_XY[1]


def cradle() -> tuple[float, float]:
    """The kill switch cradle's side walls, body frame: the |y| of their inner and outer faces (FIT_SLIP round
    the switch, MIN_WALL thick)."""
    inner = P.VENDOR["kill_switch"].size[1] / 2 + P.FIT_SLIP / 2
    return inner, inner + P.MIN_WALL


def strap_slots():
    """The kill switch strap's two slots (plan, body frame): DECK_TIE_SLOT, DECK_TIE_GAP outside each side wall at
    the switch's middle; they run through the mast's foot and the deck."""
    a, c = P.DECK_TIE_SLOT
    x = P.COMPONENT_POS["kill_switch"][0]
    y = cradle()[1] + P.DECK_TIE_GAP + c / 2
    return [body._rect(x - a / 2, x + a / 2, sy * y - c / 2, sy * y + c / 2) for sy in (-1, 1)]


@functools.cache
def build() -> BuiltPart:
    h = body.lidar_mast_h()
    c, s, t = P.MAST_COLUMN, P.MAST_SEAT, P.MAST_SEAT_T
    bore = c - 2 * P.MIN_WALL
    flare = (s - c) / 2                                           # 45 deg: as tall as it is wide
    z_flare = h - t - flare
    if z_flare < P.MAST_FOOT_T:
        raise ValueError(f"the lidar mast is {h:.2f} mm tall, too short for its foot, flare and seat (they need "
                         f"{P.MAST_FOOT_T + flare + t:.2f}: MAST_FOOT_T + (MAST_SEAT - MAST_COLUMN) / 2 + "
                         "MAST_SEAT_T): raise LIDAR_SCAN_Z or make the seat smaller or thinner; the model has no "
                         "lidar seated on the deck without a mast")
    fx0, fx1, half = P.MAST_FOOT
    (x0, _), (x1, _) = _local(fx0, 0), _local(fx1, 0)
    f, w = P.MAST_FOOT_T, P.MIN_WALL
    kx = _local(P.COMPONENT_POS["kill_switch"][0], 0)[0]          # the kill switch's cradle (its walls below)
    ks_y = cradle()[0]
    ks_x1 = kx + P.VENDOR["kill_switch"].size[0] / 2 + P.FIT_SLIP / 2
    boss = (P.M3_NUT_AF + 2 * P.M3_NUT_WALL) / 3 ** 0.5          # a boss's half-size: the walled hex's corner
    bolts = [_local(bx, by) for bx, by in P.MAST_FOOT_BOLTS]
    solid = _box(x0, x1, -half, half, 0, f)        # the cradle, the tube and the bolts' bosses fill it: no windows
    for lx, ly in bolts:
        solid += _box(lx - boss, lx + boss, ly - boss, ly + boss, f - _EPS, P.MAST_BOSS_T)
    solid += _box(-c / 2, c / 2, -c / 2, c / 2, f - _EPS, z_flare + _EPS)
    solid += _frustum(c, s, z_flare, z_flare + flare)
    solid += _box(-s / 2, s / 2, -s / 2, s / 2, h - t - _EPS, h)
    ring = 2 * (P.D500_HOLE_PITCH[0] / 2 - P.M3_CLEAR / 2 - P.MIN_WALL)   # the seat's opening, MIN_WALL off the holes
    solid -= _box(-bore / 2, bore / 2, -bore / 2, bore / 2, P.MAST_FOOT_T, z_flare + _EPS)
    solid -= _frustum(bore, bore + 2 * flare, z_flare, z_flare + flare) & _box(-ring / 2, ring / 2, -ring / 2,
                                                                               ring / 2, z_flare, h)
    solid -= _box(-ring / 2, ring / 2, -ring / 2, ring / 2, z_flare + (ring - bore) / 2, h + _OVER)
    ww, wh = P.MAST_CABLE_WINDOW                                  # the lead's window, toward the Jetson (+x)
    solid -= _box(bore / 2 - _EPS, c / 2 + _OVER, -ww / 2, ww / 2, P.MAST_FOOT_T, P.MAST_FOOT_T + wh)
    for sx in (-1, 1):                                            # the lidar's screws through the seat
        for sy in (-1, 1):
            solid -= clearance_hole(t + 2 * _OVER).moved(Location((sx * P.D500_HOLE_PITCH[0] / 2,
                                                                  sy * P.D500_HOLE_PITCH[1] / 2, h - t - _OVER)))

    # kill switch cradle: walls round its sides and front, its rear (operating) face on the body's rear
    z_top = f + P.KILL_CRADLE_H
    for sgn in (-1, 1):
        solid += _box(x0, ks_x1 + w, sgn * ks_y, sgn * (ks_y + w), f - _EPS, z_top)
    solid += _box(ks_x1, ks_x1 + w, -ks_y - w, ks_y + w, f - _EPS, z_top)
    for f_slot in strap_slots():                                  # the strap's slots through the foot
        solid -= body.prism(f_slot.moved(Location((-P.LIDAR_XY[0], -P.LIDAR_XY[1], 0))), -_OVER, f + _OVER)

    pockets = []
    for lx, ly in bolts:                                          # M3 up from under the deck, nuts on top
        solid -= clearance_hole(P.MAST_BOSS_T + 2 * _OVER).moved(Location((lx, ly, -_OVER)))
        loc = Location((lx, ly, P.MAST_BOSS_T), (180, 0, 0))     # pocket opening on the boss's top, +z down into it
        solid -= nut_pocket().moved(Location((lx, ly, P.MAST_BOSS_T + _EPS), (180, 0, 0)))
        pockets.append(loc)
    solid = Part(solid.wrapped)

    bb = solid.bounding_box()
    grip = P.DECK_T + P.MAST_BOSS_T - P.M3_NUT_DEPTH              # the deck under the head, then the boss under the nut
    return BuiltPart(
        name="lidar_mast", solid=solid, material=P.BODY_MATERIAL, print_class="frame",
        print_location=Location((-bb.min.X, -bb.min.Y, -bb.min.Z)),
        datums={"seat": Location((0, 0, h))},
        screws=[screw_length(grip)] * len(P.MAST_FOOT_BOLTS), nuts=len(pockets), nut_pockets=pockets,
    )
