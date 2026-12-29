"""The pan coupling's flexure disc (spec 5.5; cad.pan_coupling), printed twice: the lower one joins the horn adapter
to the spacer, the upper one the spacer to the hub's web.

Its own frame: z 0 on the mid-plane. Four bosses (TT_DISC_BOSS_D) on radius TT_DISCS[0] at 0, 90, 180 and 270 deg,
each with an M3 clearance hole, joined by four straight links TT_DISCS[1] wide and TT_DISCS[2] thick. The links are a
square frame round the axis: each runs between two bosses' centres, so its free length is cad.pan_coupling's
link_length, and the frame is trimmed round the bosses at their outer edge, R + TT_DISC_BOSS_D / 2 (the coupling's
room). The links are stiff along their length (the twist) and bend out of plane (the float and the offset).

Two opposite bosses, at 0 and 180, stand TT_DISC_BOSS_H proud of the links' lower face; the other two are flush. The
raised pair is the one that sits on the part below, so the links clear it by TT_DISC_BOSS_H:
- the lower disc's raised pair (A) sits on the horn adapter's pads; its flush pair (B) bears up on the B nuts under
  the spacer's pads;
- the upper disc's raised pair (B') sits on the spacer's top; its flush pair (A') bears up on the web's pads, which
  keep its links off the web's bosses.
cad.turntable.disc_locations turns each disc so its raised pair is where that disc's pair goes. Under the flush pair
sit the A' screws' heads (upper disc) and the B nuts (lower disc), inside the boss. The lower disc's links frame an
open centre, which the A-nut keeper's peg fills (cad.parts.arm_pan_nut_keeper, R18); the keeper lies on its flat top.

Print pose: the flat face (z = +t/2) on the bed, the raised bosses up: no overhang. PETG, not ARM_MATERIAL: ASA is
stiffer along its layers, and discs of it would push the servo over TT_COUPLING_SIDE_N and TT_COUPLING_FLOAT_N.
"""
from __future__ import annotations

import functools
import math

from build123d import Location, Part

from cad import params as P
from cad.part import BuiltPart
from cad.parts.femur import _OVER, _box, _zcyl

RAISED_DEG = (0.0, 180.0)   # the raised pair's angles in the disc's frame; the flush pair is 90 on
FLUSH_DEG = (90.0, 270.0)


def boss_centres() -> list[tuple[float, float, float]]:
    """(x, y, angle) of the four bosses in the disc's frame: the raised pair, then the flush pair."""
    R = P.TT_DISCS[0]
    return [(R * math.cos(math.radians(a)), R * math.sin(math.radians(a)), a) for a in RAISED_DEG + FLUSH_DEG]


@functools.cache
def build() -> BuiltPart:
    R, b, t, _ = P.TT_DISCS
    rb = P.TT_DISC_BOSS_D / 2
    h = R / math.sqrt(2)                                   # a link's centre line from the axis (the frame turned 45)
    frame = _box(-h - b / 2, h + b / 2, -h - b / 2, h + b / 2, -t / 2, t / 2)
    frame -= _box(-h + b / 2, h - b / 2, -h + b / 2, h - b / 2, -t / 2 - _OVER, t / 2 + _OVER)
    frame = frame.moved(Location((0, 0, 0), (0, 0, 45.0)))  # the frame's corners onto the bosses at 0, 90, 180, 270
    solid = frame & _zcyl(R + rb, -t / 2, t / 2)
    for x, y, a in boss_centres():
        z0 = -t / 2 - (P.TT_DISC_BOSS_H if a in RAISED_DEG else 0.0)
        solid += _zcyl(rb, z0, t / 2, x, y)
    for x, y, _ in boss_centres():
        solid -= _zcyl(P.M3_CLEAR / 2, -t / 2 - P.TT_DISC_BOSS_H - _OVER, t / 2 + _OVER, x, y)
    solid = Part(solid.wrapped)
    flip = Location((0, 0, 0), (180.0, 0, 0))              # the flat face down
    bb = solid.moved(flip).bounding_box()
    return BuiltPart(
        name="arm_pan_disc", solid=solid, material="PETG", print_class="link",
        print_location=Location((-bb.min.X, -bb.min.Y, -bb.min.Z)) * flip,
        datums={"mid": Location(), "flat": Location((0, 0, t / 2))},
        screws=[], nuts=0, nut_pockets=[])
