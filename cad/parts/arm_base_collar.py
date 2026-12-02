"""Arm base collar: wraps the pan STS3215's output end inside the shoulder bracket's sweep (spec D2), the way the
stock Base_motor_holder_SO101 does, and stays inside that part's envelope (ARM_COLLAR_ENVELOPE).

Torso (body) frame, over cad.parts.arm_base. A ring ARM_COLLAR_Z (arm z) round the servo's housing, SERVO_CLEAR
off it (ARM_PAN_HOUSING, its near end shaft_from_end ahead of the axis), MIN_WALL thick, rounded to ARM_COLLAR_R
round the pan axis ahead of it; behind, it runs to the base's rear face and widens over the tower's side walls,
where two M3 through-bolts (ARM_COLLAR_BOLT_Y either side, heads on its top) hold it down onto the tower into the
nut slots in arm_base. It holds the output end against the servo rocking on its far-end case screws.
Print pose: on its underside; its walls stand straight up.
"""
from __future__ import annotations

import functools

from build123d import Location, Part

from cad import arm
from cad import params as P
from cad.part import BuiltPart, Probe, ring
from cad.parts import arm_base
from cad.parts.coxa_bracket import _zcyl
from cad.parts.femur import _OVER, _box


@functools.lru_cache(maxsize=16)
def make(pan_z: float) -> BuiltPart:
    """The collar for the pan output pan_z over the pad (build(): ARM_BASE_PAN_Z)."""
    o = arm.pan_output(pan_z).position
    far, half = P.ARM_PAN_HOUSING
    pocket = half + P.SERVO_CLEAR
    near = P.STS3215_GEOM.shaft_from_end + P.SERVO_CLEAR           # the pocket's front, ahead of the axis
    z0, z1 = o.Z + P.ARM_COLLAR_Z[0], o.Z + P.ARM_COLLAR_Z[1]
    side, w = pocket + P.MIN_WALL, P.M3_CLEAR / 2 + P.MIN_WALL
    slots = arm_base.collar_bolts(pan_z)
    bolt_x = slots[0].position.X
    solid = _box(P.ARM_BASE_REAR_X, o.X, -side, side, z0, z1)                     # behind the axis
    solid += _box(o.X - _OVER, o.X + near + P.MIN_WALL, -side, side, z0, z1) & _zcyl(P.ARM_COLLAR_R, z0, z1, o.X, o.Y)
    solid += _box(P.ARM_BASE_REAR_X, bolt_x + w, -(P.ARM_COLLAR_BOLT_Y + w), P.ARM_COLLAR_BOLT_Y + w, z0, z1)
    solid -= _box(o.X - far - P.SERVO_CLEAR, o.X + near, -pocket, pocket, z0 - _OVER, z1 + _OVER)
    for slot in slots:
        p = slot.position
        solid -= _zcyl(P.M3_CLEAR / 2, z0 - _OVER, z1 + _OVER, p.X, p.Y)
    solid = Part(solid.wrapped)

    bb = solid.bounding_box()
    return BuiltPart(
        name="arm_base_collar", solid=solid, material="PETG", print_class="frame",
        print_location=Location((-bb.min.X, -bb.min.Y, -bb.min.Z)),
        datums={"pan_servo": arm.pan_servo_location(pan_z), "pan_output": arm.pan_output(pan_z)},
        screws=[], nuts=0, nut_pockets=[],
    )


def build() -> BuiltPart:
    return make(P.ARM_BASE_PAN_Z)


def wall_probes() -> list[Probe]:
    """MIN_WALL round the two bolt holes (material probes MIN_WALL less arm_base._PROBE_IN out), each hole open, and
    round the servo's pocket at the sides, the front and the rear (MIN_WALL less _PROBE_IN out from it)."""
    part = build()
    o = part.datums["pan_output"].position
    z = o.Z + sum(P.ARM_COLLAR_Z) / 2
    r = P.M3_CLEAR / 2 + P.MIN_WALL - arm_base._PROBE_IN
    out = []
    for slot in arm_base.collar_bolts():
        p = slot.position
        out += ring(f"bolt y {p.Y:+.1f}", Location((p.X, p.Y, z)), r)
        out.append(Probe(f"bolt y {p.Y:+.1f} open", Location((p.X, p.Y, z)).position, False))
    far, half = P.ARM_PAN_HOUSING
    pocket, near = half + P.SERVO_CLEAR, P.STS3215_GEOM.shaft_from_end + P.SERVO_CLEAR
    w = P.MIN_WALL - arm_base._PROBE_IN
    for label, x, y in (("left", 0.0, pocket + w), ("right", 0.0, -pocket - w), ("front", near + w, 0.0),
                        ("rear", -far - P.SERVO_CLEAR - w, 0.0), ("front corner", near + w * 0.7, pocket + w * 0.7)):
        out.append(Probe(f"wall {label}", Location((o.X + x, o.Y + y, z)).position, True))
    return out
