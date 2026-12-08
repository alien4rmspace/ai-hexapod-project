"""M3 screw, nut and bearing cutters. Every cutter is built at the origin along +z."""
from __future__ import annotations

import math

from build123d import Align, Box, Cone, Cylinder, Location, Part, Polygon, extrude

from cad import params as P

_BOT = (Align.CENTER, Align.CENTER, Align.MIN)


def screw_length(grip: float) -> int:
    """Smallest stocked M3 length that spans grip + nut + protrusion."""
    need = grip + P.M3_NUT_H + P.M3_PROTRUDE
    for n in P.M3_LENGTHS:
        if n >= need - 1e-6:    # float noise in stack sums (not a dimension)
            return n
    raise ValueError(f"no stocked M3 screw reaches {need:.1f} mm")


def _cyl(d: float, depth: float) -> Part:
    return Part(Cylinder(d / 2, depth, align=_BOT).wrapped)


def clearance_hole(depth: float) -> Part:
    return _cyl(P.M3_CLEAR, depth)


def counterbore(depth: float) -> Part:
    return _cyl(P.M3_HEAD_D + P.FIT_SLIP, depth)


def countersink(depth: float) -> Part:
    """A flush seat for an ISO 10642 M3 (90 deg head): the M3_CLEAR hole from z 0 to `depth`, and a 90 deg cone from
    Ø(M3_CSK_D + FIT_SLIP) at z `depth` down to M3_CLEAR."""
    top = (P.M3_CSK_D + P.FIT_SLIP) / 2
    h = top - P.M3_CLEAR / 2                                        # 45 deg a side
    cone = Cone(P.M3_CLEAR / 2, top, h, align=_BOT).moved(Location((0, 0, depth - h)))
    return Part((_cyl(P.M3_CLEAR, depth) + cone).wrapped)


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


def nut_slot(length: float, depth: float = P.M3_NUT_DEPTH) -> Part:
    """Nut pocket plus a channel open toward +x (channel width = across flats), `depth` thick (a plain nut's
    M3_NUT_DEPTH unless given: a nyloc's slot is M3_NYLOC_H + FIT_SLIP)."""
    pocket = _hex(P.M3_NUT_AF, depth, corners_on_y=False)
    chan = Box(length, P.M3_NUT_AF, depth, align=(Align.MIN, Align.CENTER, Align.MIN))
    return Part((pocket + chan).wrapped)


class NutSlot(Location):
    """Marks a side-loaded nut slot (R21) where a part lists its nut pockets. Same z sense as a
    pocket: origin on the slot's face toward the bolt's free end, +z through the slot toward the
    head, the nut bearing on the far face (z = depth); +x along the channel to its opening.
    `depth` is the slot's thickness, M3_NUT_DEPTH unless given (a nyloc's is M3_NYLOC_H + FIT_SLIP).
    The cutter is `nut_slot(length, slot.depth).moved(slot)`; the nut is captured on both faces,
    and nut_wall_violations probes the slot at its own depth."""

    def __init__(self, *args, depth: float = P.M3_NUT_DEPTH, **kwargs):
        super().__init__(*args, **kwargs)
        self.depth = depth

    def __copy__(self) -> NutSlot:
        return NutSlot(self.wrapped.Transformation(), depth=self.depth)

    def __deepcopy__(self, _memo) -> NutSlot:
        return self.__copy__()


def nut_wall_violations(solid: Part, pockets: list[Location]) -> list[int]:
    """Indices of pockets with < M3_NUT_WALL of material around them. A plain pocket's open face
    (z = 0) is ignored; a NutSlot must have the wall on both faces and beside its channel, which
    alone is open; it is probed at its own depth (NutSlot.depth). The coaxial bolt hole is ignored."""
    w, d = P.M3_NUT_WALL, P.M3_NUT_DEPTH
    bad = []
    for i, loc in enumerate(pockets):
        if isinstance(loc, NutSlot):
            ds = loc.depth
            grown = _hex(P.M3_NUT_AF + 2 * w, ds + 2 * w, corners_on_y=False, z0=-w).moved(loc)
            bolt = _cyl(P.M3_CLEAR, ds + 2 * w).moved(loc * Location((0, 0, -w)))
            cut = nut_slot(P.M3_NUT_AF + 2 * w, ds).moved(loc)     # pocket and channel, out past the grown hex
        else:
            grown = _hex(P.M3_NUT_AF + 2 * w, d + w).moved(loc)
            bolt = _cyl(P.M3_CLEAR, d + w).moved(loc)
            cut = nut_pocket().moved(loc)
        missing = grown - cut - bolt - solid
        if missing.volume >= 0.01:
            bad.append(i)
    return bad
