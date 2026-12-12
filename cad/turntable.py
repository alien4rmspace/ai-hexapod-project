"""The pan turntable as a drop-in unit through the arm pad (spec 5.1, 5.2): two 6808 bearings in a PETG housing, the
pan STS3215 hanging under the body's top plate.

Frames. The torso frame is the body's (z up, x forward). The arm frame has its origin on the pan output (the
official shoulder frame, torso (ARM_PAD_X, 0, BODY_TOP_Z + ARM_BASE_PAN_Z)), x forward at pan 0, y left, z up; parts
built in it are placed in the torso by `arm.pan_output()`.

The stack, in torso z from the top: the hub's top face (TT_HUB_TOP_Z, a flange under arm z TT_BRACKET_CUT_Z), its lip
over the upper bearing, the two bearings TT_BEARING_GAP apart, the clamp ring under the lower one (TT_HUB_BOTTOM_Z).
Under that the coupling (`coupling_room`) joins the hub to the servo's horn (TT_HORN_Z), the servo hanging with its
housing top at TT_SERVO_TOP_Z, so its plugs clear the floor by TT_NOSE_CLEAR.

This section holds the layout; the housing, hub, clamp ring, coupling and their checks follow in later sections.
"""
from __future__ import annotations

from typing import NamedTuple

from build123d import Align, Cylinder, Location, Shape

from cad import params as P
from cad import vendor_parts

ARM_FRAME = "arm frame: origin on the pan output, x forward at pan 0, y left, z up (arm.pan_output() places it)"


def servo_location() -> Location:
    """The pan STS3215's VENDOR "sts3215" frame in the torso: origin on the output axis at the housing top, +z up out of
    the shaft, +x to the far end, which points back (-x) turned TT_SERVO_YAW_DEG about the pan axis toward +y."""
    return Location((P.ARM_PAD_X, 0.0, P.TT_SERVO_TOP_Z), (0.0, 0.0, 180.0 - P.TT_SERVO_YAW_DEG))


def servo_footprint() -> list[tuple[float, float]]:
    """The bare housing's outline in torso xy: the bounding box of the servo solid in its frame, turned by
    servo_location()."""
    bb = vendor_parts.load("sts3215").solid.bounding_box()
    loc = servo_location()
    corners = [(bb.min.X, bb.min.Y), (bb.max.X, bb.min.Y), (bb.max.X, bb.max.Y), (bb.min.X, bb.max.Y)]
    out = []
    for x, y in corners:
        p = (loc * Location((x, y, 0.0))).position
        out.append((p.X, p.Y))
    return out


def bearing_rings() -> tuple[Shape, Shape]:
    """(inner ring, outer ring): Ø40 to Ø BEARING_6808_RING_D and that to Ø52, each BEARING_6808[2] tall on the z axis
    with its bottom at z 0."""
    d, D, w = P.BEARING_6808
    ring_d = P.BEARING_6808_RING_D

    def ring(od: float, bore: float) -> Shape:
        return (Cylinder(od / 2, w, align=(Align.CENTER, Align.CENTER, Align.MIN))
                - Cylinder(bore / 2, w, align=(Align.CENTER, Align.CENTER, Align.MIN)))

    return ring(ring_d, d), ring(D, ring_d)


def bearing_locations() -> tuple[Location, Location]:
    """(lower, upper) bearing placements in the torso."""
    lower, upper = (Location((P.ARM_PAD_X, 0.0, z)) for z in P.TT_BEARING_Z)
    return lower, upper


class Room(NamedTuple):
    z0: float   # torso z, bottom
    z1: float   # torso z, top
    r: float    # radius from the pan axis


def coupling_room() -> Room:
    """The coupling's room: from the horn face to under the hub's lip, inside the bearings' bore less a wall and the
    running clearance."""
    return Room(P.TT_HORN_Z, P.TT_HUB_TOP_Z - P.TT_HUB_LIP_T, P.BEARING_6808[0] / 2 - P.MIN_WALL - P.TT_RUN_CLEAR)
