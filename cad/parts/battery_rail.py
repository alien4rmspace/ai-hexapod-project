"""Battery rail: carries the pack on the bay floor, stops it at the front, and holds the latch at its rear.

Battery frame (cad.body.battery_location places it): origin at the centre of the pack's underside, x
forward, z up; the rail lies under the pack, z -BATT_RAIL_H .. 0, on the bay floor.
- Two ribs (BATT_RAIL_RIB wide) along x at y +-BATT_RAIL_Y carry the pack, joined at the front by a bar
  with a stop tab over each rib (BATT_STOP_H above the pack's underside, BATT_END_GAP ahead of its front
  face; the pack's leads leave the front face above it) and at the rear by a bar under the pack's rear end.
- Fixing (rebalancing, R29): a boss on each rib at x +-BATT_RAIL_BOLT_X takes an M3 up from below the floor
  into a side-loaded NutSlot (channel out of the boss's outer face). The floor has a slot under each bolt
  over the whole travel, its head counterbore flush from below (cad.parts.body_bottom), so the rail and the
  pack on it slide BATT_X_MIN .. BATT_X_MAX with the four heads loosened from under the robot.
- Latch: a block on the centre line under the pack's rear end holds the latch's pivot nut (a NutSlot, its
  channel out of the block's +y side, its flats up and down so it fits BATT_RAIL_H): the pivot screw runs
  along x from the latch's rear face. The rear bar joining the ribs stands just ahead of the nut's channel.
Print pose: on its flat underside; the stop tabs stand up, the nut slots' faces are short bridges.
"""
from __future__ import annotations

import functools

from build123d import Location, Part

from cad import params as P
from cad.fasteners import NutSlot, clearance_hole, nut_slot, screw_length
from cad.part import BuiltPart
from cad.parts.femur import _EPS, _OVER, _box, _frame


def bolt_points() -> list[tuple[float, float]]:
    """The fixing bolts' axes (x, y), battery frame."""
    return [(sx * P.BATT_RAIL_BOLT_X, sy * P.BATT_RAIL_Y) for sx in (-1, 1) for sy in (-1, 1)]


def rear_face_x() -> float:
    """The rear bar's rear face: the latch's front face bears on it, BATT_END_GAP behind the pack."""
    return -P.BATT_L / 2 - P.BATT_END_GAP


def pivot_z() -> float:
    """The latch's pivot axis: the open latch (LATCH_W across it) lies LATCH_CLEAR under the pack."""
    return -P.LATCH_W / 2 - P.LATCH_CLEAR


def pivot_slot() -> NutSlot:
    """The latch's pivot nut: M3_NUT_WALL in front of the rear face, +z toward the screw's head (-x), its
    channel out along +y."""
    x_face = rear_face_x() + P.M3_NUT_WALL + P.M3_NUT_DEPTH
    return NutSlot(_frame((x_face, 0.0, pivot_z()), (-1, 0, 0), (0, 1, 0)))


@functools.cache
def build() -> BuiltPart:
    h, rib = P.BATT_RAIL_H, P.BATT_RAIL_RIB
    if pivot_z() - (P.M3_NUT_AF / 2 + P.M3_NUT_WALL) < -h or pivot_z() + P.M3_NUT_AF / 2 + P.M3_NUT_WALL > 0:
        raise ValueError("BATT_RAIL_H leaves under M3_NUT_WALL round the latch's pivot nut")
    half_l = P.BATT_L / 2
    y_out = P.BATT_RAIL_Y + rib / 2
    x_rear = rear_face_x()
    x_front = half_l + P.BATT_END_GAP
    bar = x_rear + P.BATT_RAIL_BAR
    solid = _box(bar - rib, bar, -y_out, y_out, -h, 0)                              # rear bar, ahead of the nut
    for sy in (-1, 1):                                                              # ribs
        solid += _box(x_rear, x_front + P.BATT_STOP_T, sy * (P.BATT_RAIL_Y - rib / 2), sy * y_out, -h, 0)
    solid += _box(x_front, x_front + P.BATT_STOP_T, -y_out, y_out, -h, 0)           # front bar
    b = P.BATT_RAIL_BOSS / 2
    for sy in (-1, 1):                                                              # stop tabs over the ribs
        solid += _box(x_front, x_front + P.BATT_STOP_T, sy * (P.BATT_RAIL_Y - b), sy * (P.BATT_RAIL_Y + b),
                      -_EPS, P.BATT_STOP_H)
    for x, y in bolt_points():
        solid += _box(x - b, x + b, y - b, y + b, -h, 0)
    nut_w = P.BATT_RAIL_BOSS / 2                                                    # the pivot nut's block, as a boss
    solid += _box(x_rear, bar, -nut_w, nut_w, -h, 0)

    slots = []
    for x, y in bolt_points():                    # fixing bolts: up from below, nut faces M3_NUT_WALL off the floor
        solid -= clearance_hole(h + 2 * _OVER).moved(Location((x, y, -h - _OVER)))
        slot = NutSlot(_frame((x, y, -h + P.M3_NUT_WALL + P.M3_NUT_DEPTH), (0, 0, -1), (0, 1 if y > 0 else -1, 0)))
        solid -= nut_slot(b + _OVER).moved(slot)
        slots.append(slot)
    pivot = pivot_slot()                          # the latch's pivot screw, along x from the rear face
    solid -= clearance_hole(P.BATT_RAIL_BAR + 2 * _OVER).moved(Location((x_rear - _OVER, 0, pivot_z()), (0, 90, 0)))
    solid -= nut_slot(nut_w + _OVER).moved(pivot)
    slots.append(pivot)
    solid = Part(solid.wrapped)

    bb = solid.bounding_box()
    grip = P.PITCH_ARM_T - P.M3_HEAD_H + P.M3_NUT_WALL   # the floor (the yaw stack's holder arm) over the head's
                                                         # counterbore, then the slot's face
    return BuiltPart(
        name="battery_rail", solid=solid, material=P.BODY_MATERIAL, print_class="frame",
        print_location=Location((-bb.min.X, -bb.min.Y, -bb.min.Z)),
        datums={"pivot": pivot},
        screws=[screw_length(grip)] * len(bolt_points()), nuts=len(slots), nut_pockets=slots,
    )
