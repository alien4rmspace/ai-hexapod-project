"""M3 screw, nut and bearing cutters. Every cutter is built at the origin along +z."""
from __future__ import annotations

import math

from build123d import Align, Box, Cylinder, Location, Part, Polygon, extrude

from cad import params as P

_BOT = (Align.CENTER, Align.CENTER, Align.MIN)


def screw_length(grip: float) -> int:
    """Smallest stocked M3 length that spans grip + nut + protrusion."""
    need = grip + P.M3_NUT_H + P.M3_PROTRUDE
    for n in P.M3_LENGTHS:
        if n >= need:
            return n
    raise ValueError(f"no stocked M3 screw reaches {need:.1f} mm")


def _cyl(d: float, depth: float) -> Part:
    return Part(Cylinder(d / 2, depth, align=_BOT).wrapped)


def clearance_hole(depth: float) -> Part:
    return _cyl(P.M3_CLEAR, depth)


def counterbore(depth: float) -> Part:
    return _cyl(P.M3_HEAD_D + P.FIT_SLIP, depth)


def bearing_seat(depth: float = P.BRG_W) -> Part:
    return _cyl(P.BRG_OD + P.FIT_PRESS, depth)


def _hex(af: float, depth: float, corners_on_y: bool = True, z0: float = 0.0) -> Part:
    """Hex prism, z0..z0+depth. corners_on_y: flats perpendicular to x."""
    r = af / math.sqrt(3)  # circumradius
    off = 90.0 if corners_on_y else 0.0
    pts = [(r * math.cos(math.radians(off + 60 * k)), r * math.sin(math.radians(off + 60 * k))) for k in range(6)]
    prism = extrude(Polygon(*pts, align=None), amount=depth)
    return Part(prism.moved(Location((0, 0, z0))).wrapped)


def nut_pocket() -> Part:
    """Hex pocket, flats perpendicular to x, open at z = 0, M3_NUT_DEPTH deep."""
    return _hex(P.M3_NUT_AF, P.M3_NUT_DEPTH)


def nut_slot(length: float) -> Part:
    """Nut pocket plus a channel open toward +x (channel width = across flats)."""
    pocket = _hex(P.M3_NUT_AF, P.M3_NUT_DEPTH, corners_on_y=False)
    chan = Box(length, P.M3_NUT_AF, P.M3_NUT_DEPTH, align=(Align.MIN, Align.CENTER, Align.MIN))
    return Part((pocket + chan).wrapped)


def nut_wall_violations(solid: Part, pockets: list[Location]) -> list[int]:
    """Indices of pockets with < M3_NUT_WALL of material around them (open face ignored)."""
    bad = []
    for i, loc in enumerate(pockets):
        grown = _hex(P.M3_NUT_AF + 2 * P.M3_NUT_WALL, P.M3_NUT_DEPTH + P.M3_NUT_WALL).moved(loc)
        bolt = _cyl(P.M3_CLEAR, P.M3_NUT_DEPTH + P.M3_NUT_WALL).moved(loc)  # coaxial bolt hole
        missing = grown - nut_pocket().moved(loc) - bolt - solid
        if missing.volume >= 0.01:
            bad.append(i)
    return bad
