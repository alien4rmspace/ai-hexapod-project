"""Crush ribs (G1 of the 2026-12-02 grip and STS3250 design): thin vertical ribs on a servo pocket's walls, standing
across its SERVO_CLEAR gap and FIT_CRUSH into the housing, that the servo (or a part slid over it) flattens on
assembly, so it is held with no play. cad.parts.arm_base and arm_base_collar list theirs (ribs(pan_z)) and fuse them
on. Not a part of its own. A rib is CRUSH_RIB_W across its root: a deliberate MIN_WALL exception (G1), crushed by
design.
"""
from __future__ import annotations

from typing import NamedTuple

from build123d import Align, Box, Edge, Face, Location, Part, Plane, Shell, Solid, Wire, extrude

from cad import params as P
from cad.parts.femur import _OVER
from cad.paths import hits


class Rib(NamedTuple):
    """One rib. Its plane's origin is on the wall face, on the rib's centre line, at the end the mating part enters
    (the lead-in's); its x_dir runs along the rib away from that end, its z_dir out of the wall toward the servo."""
    label: str
    plane: Plane
    length: float


def _local(length: float) -> Part:
    """The rib in its plane's frame: root on z = 0, CRUSH_RIB_W across y, apex on y = 0, x from 0 to length."""
    w, h, lead = P.CRUSH_RIB_W / 2, P.CRUSH_RIB_H, P.CRUSH_RIB_LEAD
    if length <= lead:
        raise ValueError(f"a {length:g} mm rib is no longer than its lead-in ({lead:g})")
    # the lead-in: each flank ruled from the root's half at x = 0 (the apex on the wall) to the full section's side at
    # x = lead, so the apex rises linearly while the root keeps its width
    flanks = [Face.make_surface_from_curves(Edge.make_line((0, s * w, 0), (0, 0, 0)),
                                            Edge.make_line((lead, s * w, 0), (lead, 0, h))) for s in (-1, 1)]
    section = Face(Wire.make_polygon([(lead, -w, 0), (lead, w, 0), (lead, 0, h)]))
    root = Face(Wire.make_polygon([(0, -w, 0), (lead, -w, 0), (lead, w, 0), (0, w, 0)]))
    return extrude(section, length - lead, dir=(1, 0, 0)) + Solid(Shell(flanks + [section, root]))


def solid(r: Rib) -> Part:
    """The rib where its plane puts it: a triangular prism, CRUSH_RIB_W across its root on the wall and its apex
    CRUSH_RIB_H off it, r.length long. Over CRUSH_RIB_LEAD at the entry end its apex rises from the wall (the section
    shrinks in height only), so the mating part starts square."""
    return _local(r.length).moved(r.plane.location)


def designed_crush(r: Rib) -> float:
    """mm^3 of the rib past the housing's nominal face (local z SERVO_CLEAR): what the servo flattens."""
    past = Box(r.length + 2 * _OVER, P.CRUSH_RIB_W + 2 * _OVER, P.FIT_CRUSH + _OVER,
               align=(Align.MIN, Align.CENTER, Align.MIN))
    return hits(solid(r), past.moved(r.plane.location * Location((-_OVER, 0, P.SERVO_CLEAR))))
