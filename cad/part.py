"""Shared part record returned by every cad part module's build(), and the print and wall checks the parts share."""
from __future__ import annotations

import math
from dataclasses import dataclass
from typing import NamedTuple, Sequence

from build123d import Align, Axis, BoundBox, Box, GeomType, Location, Part, Shape, Vector
from OCP.BRepAdaptor import BRepAdaptor_Surface

from cad import params

_TESS = (0.02, 0.05)        # overhang scan tessellation: linear and angular tolerance (not a part dimension)
_OFF_BED = 0.05             # mm: a face this close to the bed rests on it (not a part dimension)
_BBOX_TOL = 0.01            # mm: OCCT's bounding boxes run this far past a face (not a part dimension)


@dataclass
class BuiltPart:
    name: str
    solid: Part                     # mm, in its link or body frame
    material: str                   # "PETG" | "ASA" | "TPU"
    print_class: str                # key of params.PRINT_SETTINGS
    print_location: Location        # build frame -> print pose (flat face on z = 0)
    datums: dict[str, Axis | Vector | Location]
    screws: list[int]               # M3 lengths, one per screw this part's joints use
    nuts: int
    nut_pockets: list[Location]     # origin at the opening, +z into the pocket
    washers: int = 0                # M3 washers (ISO 7089) under its screws' heads
    inserts: int = 0                # M3 heat-set inserts melted into it (HEAT_SET_INSERT_*)
    loose_nuts: int = 0             # M3 hex nuts on its screws outside any pocket (the URT-2s' bolts, on the boards)


def printed_density(solid: Shape, material: str, print_class: str) -> float:
    """Printed-part bulk density in kg/m^3 (shell walls solid, interior at infill): the solid in `material` with
    params.PRINT_SETTINGS[print_class]'s walls of PRINT_LINE_W on every face, and its infill inside. The rule
    effective_density followed until 2026-12-05 (R68); the Fin-Ray meshes, which have no print pose to lay a slicer's
    skin by, keep it at the designer's profile (spec F5)."""
    walls, infill = params.PRINT_SETTINGS[print_class]
    rho = params.MATERIAL_DENSITY[material] * 1000.0
    f = min(1.0, solid.area * walls * params.PRINT_LINE_W / solid.volume)
    return rho * (f + (1.0 - f) * infill)


def effective_density(part: BuiltPart) -> float:
    """Printed-part bulk density in kg/m^3 (its skin solid, interior at infill), its skin laid as a slicer lays it in
    the print pose: a face within PRINT_SKIN_FLAT_DEG of flat facing up is PRINT_TOP_LAYERS of PRINT_LAYER_H thick,
    facing down PRINT_BOTTOM_LAYERS, and every other face the print class's walls of PRINT_LINE_W (each face's normal
    taken at its centre). A face's skin is its area times that thickness, the whole skin at most the part's volume.
    Until 2026-12-05 every face took the walls, which read thin flat parts far too heavy (the bottom plate 218 g
    against the slicer's 162)."""
    walls, infill = params.PRINT_SETTINGS[part.print_class]
    rho = params.MATERIAL_DENSITY[part.material] * 1000.0
    flat = math.cos(math.radians(params.PRINT_SKIN_FLAT_DEG))
    top, bottom = params.PRINT_TOP_LAYERS * params.PRINT_LAYER_H, params.PRINT_BOTTOM_LAYERS * params.PRINT_LAYER_H
    skin = 0.0
    for face in part.solid.moved(part.print_location).faces():
        nz = face.normal_at(face.center()).Z
        skin += face.area * (top if nz >= flat else bottom if nz <= -flat else walls * params.PRINT_LINE_W)
    f = min(1.0, skin / part.solid.volume)
    return rho * (f + (1.0 - f) * infill)


# --- print checks (the part tests and cad.checks.run_all call them) ---

def print_bbox(part: BuiltPart) -> BoundBox:
    """The part's bounding box in its print pose."""
    return part.solid.moved(part.print_location).bounding_box()


def fits_bed(part: BuiltPart) -> bool:
    """In its print pose the part rests on the bed (its lowest point on z = 0) inside the usable build volume (BED
    less BED_MARGIN at every side)."""
    bb = print_bbox(part)
    size = (bb.size.X, bb.size.Y, bb.size.Z)
    return abs(bb.min.Z) <= 1e-6 and all(s <= b - 2 * params.BED_MARGIN for s, b in zip(size, params.BED))


def first_layer_area(part: BuiltPart) -> float:
    """mm^2 of the print-posed part within PRINT_LAYER_H of the bed: the flat face it stands on."""
    bb = print_bbox(part)
    layer = Box(bb.size.X + 2.0, bb.size.Y + 2.0, params.PRINT_LAYER_H, align=(Align.MIN, Align.MIN, Align.MIN))
    common = part.solid.moved(part.print_location) & layer.moved(Location((bb.min.X - 1.0, bb.min.Y - 1.0, 0.0)))
    return 0.0 if common is None else common.volume / params.PRINT_LAYER_H


def overhangs(part: BuiltPart, slack_deg: float = params.PRINT_OVERHANG_SLACK_DEG,
              bridge: float = params.PRINT_TEARDROP_MIN_D) -> list[tuple]:
    """Faces of the print-posed part, off the bed, facing down more than PRINT_OVERHANG_DEG from vertical (slack
    for tessellation), other than the precedents (femur R14): round roofs of horizontal holes under
    PRINT_TEARDROP_MIN_D, the horn hub resting on the bed along a line, and flat bridges: downward faces whose
    smaller plan size is no more than `bridge` (by default PRINT_TEARDROP_MIN_D, the teardrop roofs' tops; the
    bounding box's 0.01 mm tolerance allowed). That size is the span only for a face carried along its long
    edges, so each part's own tests pin its real spans. (geom type, a point on it) for each."""
    posed = part.solid.moved(part.print_location)
    lim = math.cos(math.radians(90.0 - params.PRINT_OVERHANG_DEG - slack_deg))
    bad = []
    for f in posed.faces():
        if f.geom_type == GeomType.CYLINDER and abs(f.axis_of_rotation.direction.Z) < 0.1:
            r = BRepAdaptor_Surface(f.wrapped).Cylinder().Radius()      # (Face.radius is None when trimmed)
            if r < params.PRINT_TEARDROP_MIN_D / 2 or abs(r - params.PITCH_HUB_D / 2) < 1e-6:
                continue
        if f.geom_type == GeomType.PLANE and f.normal_at().Z < -0.999:
            bb = f.bounding_box()
            if bb.min.Z < _OFF_BED or min(bb.size.X, bb.size.Y) <= bridge + _BBOX_TOL:
                continue
        verts, tris = f.tessellate(*_TESS)
        for t in tris:
            c = (verts[t[0]] + verts[t[1]] + verts[t[2]]) / 3
            if c.Z > _OFF_BED and -f.normal_at(c).Z > lim:
                bad.append((f.geom_type, tuple(round(v, 1) for v in c)))
                break
    return bad


class Probe(NamedTuple):
    """A point a part's solid must hold (inside: material, a wall) or must not (a hole, a pocket): the parts' wall
    checks probe round their holes."""
    label: str
    point: Vector
    inside: bool


def probe_misses(part: BuiltPart, probes: Sequence[Probe]) -> list[str]:
    """The labels of the probes the part's solid fails."""
    return [p.label for p in probes if part.solid.is_inside(p.point) != p.inside]


def ring(label: str, centre: Location, r: float, n: int = 8) -> list[Probe]:
    """n material probes round a circle of radius r about centre's z axis, in its xy plane."""
    return [Probe(f"{label} {k}", (centre * Location((r * math.cos(2 * math.pi * k / n),
                                                      r * math.sin(2 * math.pi * k / n), 0.0))).position, True)
            for k in range(n)]
