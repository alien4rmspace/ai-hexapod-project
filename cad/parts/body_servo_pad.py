"""Coxa servo pad: fills the back gap under a coxa STS3215's far end, round its bottom case screws.

Each servo holder in the leg fills the 3 mm back gap round the servo's back case screws with pads, so
the supplied screws clamp the housing onto print (femur, coxa bracket). At the hips the holder arm is
the body's bottom plate, which prints on its flat top face, so the pads are this separate block, one
per coxa servo: it sits on the bottom plate under the servo's far end and the two far-end bottom case
screws (supplied, out of the M3 BOM) clamp it, coming up from below through the plate. Their heads
seat SERVO_SCREW_GRIP under the hole mouths, in a counterbore up from the block's underside that runs
on through the plate; the block keeps MIN_WALL round it and its top follows the servo's underside.
It bridges the body lead's groove in the plate, closing it into a duct.

Leg frame (cad.body.hip_location places it).
Print pose: on its flat underside.
"""
from __future__ import annotations

import functools

from build123d import Location, Part

from cad import body
from cad import params as P
from cad import vendor_parts
from cad.part import BuiltPart
from cad.parts import coxa_bracket
from cad.parts.coxa_bracket import _zcyl
from cad.parts.femur import _EPS, _OVER, _at, _box, case_screw_holes


def screw_holes() -> list[tuple[float, float, float]]:
    """The coxa servo's bottom case holes in use (the far-end pair), servo frame."""
    g = P.STS3215_GEOM
    return [h for h in case_screw_holes(g) if h[2] < -g.body[2] / 2]


@functools.cache
def build() -> BuiltPart:
    z_floor = body.bottom_z()[1]
    servo = coxa_bracket.build().datums["coxa_servo"]
    r_pad = P.SERVO_SCREW_CBORE_D / 2 + P.MIN_WALL
    mouths = [_at(servo, *h) for h in screw_holes()]
    xs, ys = [p.X for p in mouths], [p.Y for p in mouths]
    top = max(p.Z for p in mouths)
    solid = _box(min(xs) - r_pad, max(xs) + r_pad, min(ys) - r_pad, max(ys) + r_pad, z_floor, top)
    solid -= vendor_parts.load("sts3215").solid.moved(servo)
    for p in mouths:
        solid -= _zcyl(P.SERVO_SCREW_CLEAR / 2, z_floor - _OVER, p.Z + _EPS, p.X, p.Y)
        solid -= _zcyl(P.SERVO_SCREW_CBORE_D / 2, z_floor - _OVER, p.Z - P.SERVO_SCREW_GRIP, p.X, p.Y)
    solid = Part(solid.wrapped)
    bb = solid.bounding_box()
    return BuiltPart(
        name="body_servo_pad", solid=solid, material=P.BODY_MATERIAL, print_class="frame",
        print_location=Location((-bb.min.X, -bb.min.Y, -bb.min.Z)), datums={"coxa_servo": servo},
        screws=[], nuts=0, nut_pockets=[],
    )
