"""Crush ribs (G1 of the 2026-12-02 grip and STS3250 design): thin vertical ribs on a servo pocket's walls, standing
across its SERVO_CLEAR gap and FIT_CRUSH into the housing, that the servo (or a part slid over it) flattens on assembly,
so it is held with no play. The parts that hold a servo list theirs and fuse them on (the leg parts, the top plate's
cradles, the pan turntable's carrier). Not a part of its own. A rib is CRUSH_RIB_W across its root: a deliberate
MIN_WALL exception (G1), crushed by design. A rib that prints lying down (the coxa bracket's, along the STS3250's
slide-in) skews its apex CRUSH_RIB_SKEW toward print-up (Rib.skew), so its lower flank is within PRINT_OVERHANG_DEG;
unskewed is the default. A rib standing across another fit's gap than SERVO_CLEAR (the belly plate's ear, FIT_SLIP / 2
off the femur's rebate) says so (Rib.gap): it stands that gap and FIT_CRUSH off its wall, or a lighter crush where it
says so too (Rib.crush: the ear's, BELLY_EAR_CRUSH, on a thin wall). Crushed flat, a rib stands at CRUSH_RIB_FLOW_MPA on
its crushed area (`contact`): its standing preload (`preload`), an estimate.
"""
from __future__ import annotations

from typing import NamedTuple

from build123d import Align, Box, Edge, Face, Location, Part, Plane, Shape, Shell, Solid, Vector, Wire, extrude

from cad import params as P
from cad.parts.femur import _OVER
from cad.paths import hits


class Rib(NamedTuple):
    """One rib. Its plane's origin is on the wall face, on the rib's centre line, at the end the mating part enters
    (the lead-in's); its x_dir runs along the rib away from that end, its z_dir out of the wall toward the servo.
    skew: the apex's offset from the root's centre along the plane's y_dir (0, centred; CRUSH_RIB_SKEW toward print-up
    for a rib that prints lying down). gap: the mating face's nominal distance off the wall (SERVO_CLEAR for a servo);
    the apex stands `crush` past it (FIT_CRUSH; less where a thin wall takes the rib's standing preload, the belly
    plate ear's BELLY_EAR_CRUSH)."""
    label: str
    plane: Plane
    length: float
    skew: float = 0.0
    gap: float = P.SERVO_CLEAR
    crush: float = P.FIT_CRUSH


def _local(length: float, skew: float = 0.0, h: float = P.CRUSH_RIB_H) -> Part:
    """The rib in its plane's frame: root on z = 0, CRUSH_RIB_W across y, apex h off it on y = skew, x from 0 to
    length."""
    w, lead = P.CRUSH_RIB_W / 2, P.CRUSH_RIB_LEAD
    if length <= lead:
        raise ValueError(f"a {length:g} mm rib is no longer than its lead-in ({lead:g})")
    if abs(skew) >= w:
        raise ValueError(f"a rib's apex must stand over its root: skew {skew:g}, root half-width {w:g}")
    # the lead-in: each flank ruled from the root's part at x = 0 (the apex on the wall) to the full section's side at
    # x = lead, so the apex rises linearly while the root keeps its width
    flanks = [Face.make_surface_from_curves(Edge.make_line((0, s * w, 0), (0, skew, 0)),
                                            Edge.make_line((lead, s * w, 0), (lead, skew, h))) for s in (-1, 1)]
    section = Face(Wire.make_polygon([(lead, -w, 0), (lead, w, 0), (lead, skew, h)]))
    root = Face(Wire.make_polygon([(0, -w, 0), (lead, -w, 0), (lead, w, 0), (0, w, 0)]))
    return extrude(section, length - lead, dir=(1, 0, 0)) + Solid(Shell(flanks + [section, root]))


def solid(r: Rib) -> Part:
    """The rib where its plane puts it: a triangular prism, CRUSH_RIB_W across its root on the wall and its apex
    r.gap + r.crush off it (CRUSH_RIB_H for a servo's; r.skew along y from the root's centre), r.length long. Over
    CRUSH_RIB_LEAD at the entry end its apex rises from the wall (the section shrinks in height only), so the mating
    part starts square. A skewed section is as wide at every height as the centred one, so it holds the same volume and
    crush."""
    return _local(r.length, r.skew, r.gap + r.crush).moved(r.plane.location)


def designed_crush(r: Rib) -> float:
    """mm^3 of the rib past the housing's nominal face (local z r.gap, SERVO_CLEAR for a servo's): what the servo
    flattens."""
    past = Box(r.length + 2 * _OVER, P.CRUSH_RIB_W + 2 * _OVER, r.crush + _OVER,
               align=(Align.MIN, Align.CENTER, Align.MIN))
    return hits(solid(r), past.moved(r.plane.location * Location((-_OVER, 0, r.gap))))


def contact(r: Rib) -> tuple[float, Vector]:
    """(mm^2, its centre) of the rib's section in its mating face's nominal plane (local z r.gap): the patch it bears
    on once crushed flat to that face (its width CRUSH_RIB_W (1 - gap / apex) wherever its apex stands past the gap)."""
    face = Face.make_rect(r.length + 2 * _OVER, P.CRUSH_RIB_W + 2 * _OVER,
                          Plane(r.plane.location * Location((r.length / 2, 0, r.gap))))
    patch = solid(r) & face
    return patch.area, patch.center()


def preload(r: Rib) -> float:
    """N, the rib's standing preload once crushed as designed: its crushed area (`contact`) at CRUSH_RIB_FLOW_MPA (an
    estimate, before creep relaxes it)."""
    return contact(r)[0] * P.CRUSH_RIB_FLOW_MPA


CRUSH_TOL = 0.1    # crush_problems: each rib's overlap with its servo within this fraction of its designed crush
                   # (G1): a rib on a round or a chamfer of the housing, off its end, or nearer or farther
                   # than its gap from its face, crushes more or less


def crush_problems(ribs: list[Rib], servo: Shape, holder: Part) -> list[str]:
    """What fails, if anything, of the ribs fused on a holder round its seated servo (the leg redesign's Task 7): each
    rib whose overlap with the servo is off its designed crush (`designed_crush`) by more than CRUSH_TOL of it, and the
    holder less its ribs overlapping the servo by CLEAR_VOL or more."""
    out = []
    for r in ribs:
        v, want = hits(solid(r), servo), designed_crush(r)
        if abs(v - want) > CRUSH_TOL * want:
            out.append(f"{r.label}: {v:.3f} mm^3 in the servo, designed {want:.3f}")
    bare = holder
    for r in ribs:
        bare = bare - solid(r)
    if (v := hits(bare, servo)) >= P.CLEAR_VOL:
        out.append(f"the holder less its ribs: {v:.3f} mm^3 in the servo (CLEAR_VOL {P.CLEAR_VOL:g})")
    return out
