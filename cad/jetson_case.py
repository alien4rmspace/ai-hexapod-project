"""The Jetson Orin Nano case's cover, read from the user's 3MF and edited to take magnets (the 2026-12-06 jetson-case
design, `docs/superpowers/specs/2026-12-06-jetson-case-magnet-mount-design.md`).

"Orin_nano_case" (a PrusaSlicer 2.6 3MF of 2023-08-17 naming no designer or licence): its cover ("main") is the user's
own download, `Orin_nano_case_main (1).3MF`, kept out of git as cad/vendor/orin_case/Orin_nano_case_main.3MF. Its
licence is unknown and the repo is public, so neither it nor anything made from it (the magnet cover's 3MF, written
to cad/out/step with the print STEPs) is ever committed. cad.params holds the numbers measured from it (the CASE_*
constants), so a clone without it still builds; tests/cad/test_jetson_case.py re-measures them when the file is there.

- `present()`: the file is in cad/vendor/orin_case/ at its size (SIZE); `verified()`: and its sha256 is SHA256, read
  on every call. FETCH says how to get it.
- The magnet cover, OUT_3MF, is cad/out/step/jetson_case_cover_x1.3mf, beside the print STEPs: cad.build writes it
  with them (`write_3mf`), and so does `python -m cad.jetson_case` (`main`), which also prints its path and what
  `measure()` finds. It returns 1, printing FETCH, when the file is absent, and 2 when it isn't the verified file
  (nothing is written).
- The 3MF is read with zipfile and xml.etree only: nothing in it runs.
- On the deck (cad.body's solid "jetson_cover"): `cover_or_box` gives the cover, or without the file a stand-in box
  of its plan size, and `cover_location` places the case frame on the deck's top at (CASE_X, CASE_Y).

The case frame (mm, every function here): the origin at the outer box's plan centre on the rim's plane, +z from the
rim to the cover's top, +y toward the port face: the long face whose openings, 2 mm above the rim, span more. The
file's points map to it by the build item's transform (row vectors: p' = [x y z 1] . M, M its 12 numbers row by row
in 4 x 3), a 180 deg turn about y (the file prints rim up), the move to the origin, then a 180 deg turn about z if the
port face came out at -y.

The edit (`cover`): the four heat-set insert holes filled; at each pocket centre (`pocket_centres`) an ear, a boss
keeping CASE_POCKET_WALL round the pocket, from the rim to CASE_EAR_PAST past the pocket's floor with a 45 deg cone
over it (it prints rim up); and the magnet's pocket, CASE_COVER_POCKET. Nothing else changes (`edit_zones`).
"""
from __future__ import annotations

import functools
import hashlib
import math
import sys
import xml.etree.ElementTree as ET
import zipfile
from collections import defaultdict
from pathlib import Path
from typing import NamedTuple

import numpy as np
from build123d import Align, Box, Cone, Cylinder, Location, Part, Shape, Shell, Solid
from OCP.BRepBuilderAPI import BRepBuilderAPI_MakeFace, BRepBuilderAPI_MakePolygon, BRepBuilderAPI_Sewing
from OCP.gp import gp_Pnt
from OCP.TopAbs import TopAbs_SHELL
from OCP.TopoDS import TopoDS

from cad import params as P
from cad import so101
from cad.part import BuiltPart, effective_density

CASE_DIR = so101.VENDOR_DIR / "orin_case"
THREE_MF = CASE_DIR / "Orin_nano_case_main.3MF"
OUT_NAME = "jetson_case_cover_x1.3mf"                    # named like the print STEPs, <part>_x<count>
OUT_3MF = Path(__file__).parent / "out" / "step" / OUT_NAME   # beside them (cad.build's step folder, gitignored)
SIZE = 59194
SHA256 = "f9e736aa18e4a946c1a7b48b75f7ba6a72ff7e091f908fa5a0d4d40499866ce5"
FETCH = ("copy the user's case download, Orin_nano_case_main (1).3MF, to cad/vendor/orin_case/Orin_nano_case_main.3MF, "
         "then run python -m cad.build (or python -m cad.jetson_case for the cover alone)")

_NS = "{http://schemas.microsoft.com/3dmanufacturing/core/2015/02}"
_MIN_Z = (Align.CENTER, Align.CENTER, Align.MIN)
_SEW_TOL = 1e-3          # mm: the mesh's triangles sewn into one shell within this (not a dimension)
_RIM_Z = 0.5             # the section 0.5 above the rim: the insert holes and the inside at the rim
_PORT_Z = 2.0            # the section 2 mm above the rim: the long faces' openings
_POCKET_Z = (0.05, 1.0, 2.0, 3.0, 3.25, 4.0)  # the sections the pocket's wall is kept in, above the rim
_HOLE_WALL_R = 2.6       # a section segment within this of an insert's centre is the hole's own wall
_POCKET_STEP, _POCKET_MOVE = 0.05, 2.0  # a pocket centre steps out from its hole this far at a time, at most this far
_INWARD_COS = 0.2        # a segment is toward the inside when its direction from the pocket centre has a cosine over
                         # this with the inward line (the line from the hole to the case's centre)
_AXIS_COS = 0.999        # a section segment or a triangle faces along an axis when its normal's cosine with it
                         # is over this
_CORNER_REACH = 10.0     # the inside's corner radius is fitted to its points this close to each corner
_FILL_GROW, _FILL_PAST = 0.05, 0.3  # an insert hole's fill: this much over its radius, this far past its floor
_ZONE_GROW = 0.5         # edit_zones: the ear's radius grown by this
_TESS, _MERGE = 0.01, 1e-4  # mm: the written 3MF's tessellation, and the grid its vertices are merged on


class CaseMeasure(NamedTuple):
    """What measure() finds (mm, the case frame); cad.params' constant for each in parentheses."""
    outer: tuple[float, float, float]   # the mesh's box: x, y, z (CASE_OUTER)
    inner: tuple[float, float]          # the inside at the rim: x, y (CASE_INNER)
    inner_r: float                      # its corners' radius: the least of the four, rounded down to 0.1 (CASE_INNER_R)
    ceiling: float                      # the inside's ceiling above the rim (CASE_CEILING)
    insert_xy: tuple[float, float]      # the insert holes' centres, |x| and |y| (CASE_INSERT_XY)
    insert_hole: tuple[float, float]    # their diameter, and their depth from the rim (CASE_INSERT_HOLE)
    port_span: tuple[float, float]      # the port face's openings along x, 2 mm above the rim (CASE_PORT_SPAN)
    plan: tuple[float, float]           # cover()'s plan size, the ears included (CASE_PLAN)


def present() -> bool:
    """The case's 3MF is in cad/vendor/orin_case/ at its size."""
    return THREE_MF.is_file() and THREE_MF.stat().st_size == SIZE


def verified() -> bool:
    """present(), and its sha256 is SHA256: the user's file, unchanged. Read on every call, never cached."""
    return present() and hashlib.sha256(THREE_MF.read_bytes()).hexdigest() == SHA256


def read_3mf(path) -> tuple[np.ndarray, np.ndarray]:
    """The one mesh object in a 3MF's 3D/3dmodel.model, its one build item's transform applied: vertices (n, 3), mm,
    and triangles (m, 3) of vertex indices. zipfile and xml.etree only."""
    with zipfile.ZipFile(path) as z:
        root = ET.fromstring(z.read("3D/3dmodel.model"))
    objects = [o for o in root.iter(f"{_NS}object") if o.find(f"{_NS}mesh") is not None]
    items = list(root.iter(f"{_NS}item"))
    if len(objects) != 1 or len(items) != 1 or items[0].get("objectid") != objects[0].get("id"):
        raise ValueError(f"{path}: not one mesh object placed by one build item")
    mesh_el = objects[0].find(f"{_NS}mesh")
    verts = np.array([[float(v.get(a)) for a in "xyz"] for v in mesh_el.find(f"{_NS}vertices")])
    tris = np.array([[int(t.get(k)) for k in ("v1", "v2", "v3")] for t in mesh_el.find(f"{_NS}triangles")])
    m = items[0].get("transform")
    if m is not None:
        verts = np.hstack([verts, np.ones((len(verts), 1))]) @ np.array([float(s) for s in m.split()]).reshape(4, 3)
    return verts, tris


def mesh() -> tuple[np.ndarray, np.ndarray]:
    """The cover's mesh in the case frame: vertices (n, 3) and triangles (m, 3). ValueError unless verified()."""
    if not verified():
        raise ValueError(f"{THREE_MF} is not the expected file (size {SIZE}, sha256 {SHA256})")
    verts, tris = read_3mf(THREE_MF)
    verts = verts * (-1.0, 1.0, -1.0)                         # 180 deg about y: the file prints rim up
    lo, hi = verts.min(axis=0), verts.max(axis=0)
    verts = verts - ((lo[0] + hi[0]) / 2, (lo[1] + hi[1]) / 2, lo[2])
    (a, b), (c, d) = _openings(verts, tris, 1), _openings(verts, tris, -1)
    if d - c > b - a:
        verts = verts * (-1.0, -1.0, 1.0)                     # 180 deg about z: the port face to +y
    return verts, tris


@functools.cache
def mesh_solid() -> Solid:
    """mesh() as an OCC solid: one planar face per triangle, sewn (BRepBuilderAPI_Sewing, _SEW_TOL) into one closed
    shell. ValueError unless it is one valid solid."""
    verts, tris = mesh()
    sew = BRepBuilderAPI_Sewing(_SEW_TOL)
    for tri in verts[tris]:
        wire = BRepBuilderAPI_MakePolygon(*(gp_Pnt(*map(float, p)) for p in tri), True).Wire()
        sew.Add(BRepBuilderAPI_MakeFace(wire, True).Face())
    sew.Perform()
    shell = sew.SewedShape()
    if shell.ShapeType() != TopAbs_SHELL:
        raise ValueError(f"{THREE_MF.name}: the triangles don't sew into one shell")
    solid = Solid(Shell(TopoDS.Shell(shell)))
    if not solid.is_valid or solid.volume <= 0:
        raise ValueError(f"{THREE_MF.name}: the sewn shell is not a valid solid")
    return solid


# --- the mesh's sections and probes ---

def _section(verts, tris, z) -> tuple[np.ndarray, np.ndarray]:
    """Where the plane at height z cuts the mesh: segments (k, 2, 2) in plan, and each one's unit normal in plan (k, 2),
    out of the material (the mesh's triangles wind outward). A shared edge's crossing is computed from its vertices in
    index order, so the two triangles on it give the same point."""
    seg = np.full((len(tris), 3, 2), np.nan)
    for e, (i, j) in enumerate(((0, 1), (1, 2), (2, 0))):
        a, b = verts[np.minimum(tris[:, i], tris[:, j])], verts[np.maximum(tris[:, i], tris[:, j])]
        cut = (a[:, 2] < z) != (b[:, 2] < z)
        s = (z - a[cut, 2]) / (b[cut, 2] - a[cut, 2])
        seg[cut, e] = a[cut, :2] + s[:, None] * (b[cut, :2] - a[cut, :2])
    has = ~np.isnan(seg[:, :, 0])
    two = has.sum(axis=1) == 2
    segs = seg[two][has[two]].reshape(-1, 2, 2)
    t = verts[tris[two]]
    n = np.cross(t[:, 1] - t[:, 0], t[:, 2] - t[:, 0])[:, :2]
    return segs, n / np.linalg.norm(n, axis=1)[:, None]


def _loops(segs) -> list[np.ndarray]:
    """The section's segments grouped into its loops (segments joined end to end): an index array for each."""
    parent = list(range(len(segs)))

    def root(i):
        while parent[i] != i:
            parent[i] = parent[parent[i]]
            i = parent[i]
        return i

    seen: dict[tuple[float, float], int] = {}
    for i, seg in enumerate(segs):
        for x, y in seg:
            j = seen.setdefault((float(x), float(y)), i)
            parent[root(i)] = root(j)
    groups = defaultdict(list)
    for i in range(len(segs)):
        groups[root(i)].append(i)
    return [np.array(g) for g in groups.values()]


def vertical_hits(verts, tris, x, y) -> list[float]:
    """The heights where the vertical line through (x, y) meets the mesh's triangles, sorted (a hit on an edge or a
    vertex shows once for each triangle there)."""
    t = verts[tris]
    a, b, c = t[:, 0], t[:, 1], t[:, 2]

    def side(u, v):
        return (v[:, 0] - u[:, 0]) * (y - u[:, 1]) - (v[:, 1] - u[:, 1]) * (x - u[:, 0])

    s1, s2, s3 = side(a, b), side(b, c), side(c, a)
    n = np.cross(b - a, c - a)
    hit = (((s1 >= 0) & (s2 >= 0) & (s3 >= 0)) | ((s1 <= 0) & (s2 <= 0) & (s3 <= 0))) & (np.abs(n[:, 2]) > 1e-12)
    z = a[hit, 2] - (n[hit, 0] * (x - a[hit, 0]) + n[hit, 1] * (y - a[hit, 1])) / n[hit, 2]
    return sorted(float(v) for v in z)


def _holes(verts, tris) -> tuple[np.ndarray, float, float]:
    """The heat-set insert holes, bored from the rim: their centres (4, 2) sorted, their diameter and their depth (the
    mean of the four). A hole is a loop of the rim's section with its material outside: every segment's normal points
    at the loop's centre. Its depth is where the vertical line through its centre first meets the mesh."""
    segs, normals = _section(verts, tris, _RIM_Z)
    centres, sizes, depths = [], [], []
    for g in _loops(segs):
        pts = segs[g].reshape(-1, 2)
        lo, hi = pts.min(axis=0), pts.max(axis=0)
        c = (lo + hi) / 2
        if np.all(np.einsum("ij,ij->i", normals[g], c - segs[g].mean(axis=1)) > 0):
            centres.append(c)
            sizes.append(float(np.mean(hi - lo)))
            depths.append(min(z for z in vertical_hits(verts, tris, *c) if z > 1e-6))
    if len(centres) != 4:
        raise ValueError(f"{THREE_MF.name}: {len(centres)} insert holes at the rim, not 4")
    centres = np.array(sorted(map(tuple, centres)))
    return centres, float(np.mean(sizes)), float(np.mean(depths))


def _drop_hole_walls(segs, normals, holes) -> tuple[np.ndarray, np.ndarray]:
    """The section less the insert holes' own walls: the segments with both ends within _HOLE_WALL_R of a hole's
    centre."""
    near = np.zeros(len(segs), dtype=bool)
    for h in holes:
        near |= (np.linalg.norm(segs - h, axis=2) <= _HOLE_WALL_R).all(axis=1)
    return segs[~near], normals[~near]


def _inward_clearance(segs, centre, inward) -> float:
    """The distance from the centre to the nearest segment toward the inside (its nearest point's direction from the
    centre has a cosine over _INWARD_COS with the inward line); inf when none is."""
    a, ab = segs[:, 0], segs[:, 1] - segs[:, 0]
    t = np.clip(np.einsum("ij,ij->i", centre - a, ab) / np.maximum(np.einsum("ij,ij->i", ab, ab), 1e-30), 0.0, 1.0)
    v = a + t[:, None] * ab - centre
    d = np.linalg.norm(v, axis=1)
    toward = (v @ inward) > _INWARD_COS * d
    return float(d[toward].min()) if toward.any() else math.inf


def _openings(verts, tris, side) -> tuple[float, float]:
    """The openings' span along x in the long face on the side (+1 or -1) of y, 2 mm above the rim: from the first
    opening's near edge to the last's far edge, where the face's outer skin (the section's segments on its plane)
    breaks. (x, x) when the skin is whole."""
    segs, _ = _section(verts, tris, _PORT_Z)
    face = verts[:, 1].max() if side > 0 else verts[:, 1].min()
    skin = np.sort(segs[(np.abs(segs[:, :, 1] - face) < 1e-6).all(axis=1), :, 0], axis=1)
    runs: list[list[float]] = []
    for a, b in skin[np.argsort(skin[:, 0])]:
        if runs and a <= runs[-1][1] + 1e-6:
            runs[-1][1] = max(runs[-1][1], b)
        else:
            runs.append([a, b])
    return (float(runs[0][1]), float(runs[-1][0])) if len(runs) > 1 else (float(runs[0][1]),) * 2


def _inner(verts, tris, holes) -> tuple[tuple[float, float, float, float], float]:
    """The inside at the rim, in the section 0.5 above it (less the insert holes): its box (x0, x1, y0, y1) and its
    corners' radius. The section is not one loop (the port face and the -y face's side opening are open at the rim),
    so the box is the walls' inner faces: on each side of each axis, the outermost segment facing back along it. The
    inside loop is the section's points in that box; the radius is the least of the least-squares circles through its
    points within _CORNER_REACH of each corner, rounded down to 0.1."""
    segs, normals = _drop_hole_walls(*_section(verts, tris, _RIM_Z), holes)
    mid = segs.mean(axis=1)

    def wall(axis, sign):
        on = (normals[:, axis] * -sign > _AXIS_COS) & (mid[:, axis] * sign > 0)
        return float(sign * np.max(sign * mid[on, axis]))

    x0, x1, y0, y1 = wall(0, -1), wall(0, 1), wall(1, -1), wall(1, 1)
    pts = np.unique(segs.reshape(-1, 2), axis=0)
    pts = pts[(pts[:, 0] >= x0 - 1e-6) & (pts[:, 0] <= x1 + 1e-6) & (pts[:, 1] >= y0 - 1e-6) & (pts[:, 1] <= y1 + 1e-6)]
    radii = []
    for cx, cy in ((x0, y0), (x0, y1), (x1, y0), (x1, y1)):
        p = pts[np.hypot(pts[:, 0] - cx, pts[:, 1] - cy) <= _CORNER_REACH]
        (d, e, f), *_ = np.linalg.lstsq(np.column_stack([p, np.ones(len(p))]), -(p ** 2).sum(axis=1), rcond=None)
        radii.append(math.sqrt(d * d / 4 + e * e / 4 - f))
    return (x0, x1, y0, y1), math.floor(min(radii) * 10 + 1e-9) / 10


def _ceiling(verts, tris, box) -> float:
    """The inside's ceiling above the rim: of the flat downward faces over the inside's box (their triangles' centres
    in it), the plane with the most area: the top's underside. The walls' ledges, a rib along the -x wall and the port
    face's dividers hang lower, round the inside's edges, so the lowest downward face is not it."""
    x0, x1, y0, y1 = box
    t = verts[tris]
    n = np.cross(t[:, 1] - t[:, 0], t[:, 2] - t[:, 0])
    area = np.linalg.norm(n, axis=1) / 2
    c = t.mean(axis=1)
    over = ((n[:, 2] < -_AXIS_COS * 2 * area) & (c[:, 0] > x0) & (c[:, 0] < x1) & (c[:, 1] > y0) & (c[:, 1] < y1))
    planes = defaultdict(float)
    for z, a in zip(np.round(c[over, 2], 3), area[over]):
        planes[float(z)] += float(a)
    return max(planes, key=planes.get)


# --- the edit ---

def pocket_centres() -> list[tuple[float, float]]:
    """The cover's four magnet pockets' centres, one at each insert hole, sorted. In the sections _POCKET_Z above the
    rim (less the holes' own walls), a candidate steps out from the hole along the line from (0, 0) through it,
    _POCKET_STEP at a time, up to _POCKET_MOVE; the centre is the first where, in every section, the nearest segment
    toward the inside is at least the pocket's radius plus CASE_POCKET_WALL away. ValueError if none is."""
    verts, tris = mesh()
    holes, _, _ = _holes(verts, tris)
    reach = P.CASE_COVER_POCKET[0] / 2 + P.CASE_POCKET_WALL
    sections = [_drop_hole_walls(*_section(verts, tris, z), holes)[0] for z in _POCKET_Z]
    out = []
    for h in holes:
        u = h / np.linalg.norm(h)
        for k in range(round(_POCKET_MOVE / _POCKET_STEP) + 1):
            c = h + k * _POCKET_STEP * u
            if all(_inward_clearance(s, c, -u) >= reach - 1e-9 for s in sections):
                out.append((float(c[0]), float(c[1])))
                break
        else:
            raise ValueError(f"no pocket centre within {_POCKET_MOVE} mm of the insert at {tuple(h)}")
    return out


@functools.cache
def cover() -> Solid:
    """The magnet cover, in the case frame: mesh_solid() with each insert hole filled (CASE_INSERT_HOLE's radius plus
    _FILL_GROW, from the rim to _FILL_PAST past the hole's floor), and at each pocket centre an ear (the pocket's radius
    plus CASE_POCKET_WALL, from the rim to CASE_EAR_PAST past the pocket's floor) with a 45 deg cone over it to a point,
    and the pocket (CASE_COVER_POCKET) cut from the rim. ValueError unless it is one valid solid."""
    verts, tris = mesh()
    holes, _, depth = _holes(verts, tris)
    r, deep = P.CASE_COVER_POCKET[0] / 2, P.CASE_COVER_POCKET[1]
    ear_r, ear_h = r + P.CASE_POCKET_WALL, deep + P.CASE_EAR_PAST
    adds = [Cylinder(P.CASE_INSERT_HOLE[0] / 2 + _FILL_GROW, depth + _FILL_PAST, align=_MIN_Z).moved(Location((x, y, 0)))
            for x, y in holes]
    cuts = []
    for x, y in pocket_centres():
        adds.append(Cylinder(ear_r, ear_h, align=_MIN_Z).moved(Location((x, y, 0))))
        adds.append(Cone(ear_r, 0.0, ear_r, align=_MIN_Z).moved(Location((x, y, ear_h))))
        cuts.append(Cylinder(r, deep + 1.0, align=_MIN_Z).moved(Location((x, y, -1.0))))
    solids = mesh_solid().fuse(*adds).cut(*cuts).solids()
    if len(solids) != 1 or not solids[0].is_valid:
        raise ValueError(f"the magnet cover is {len(solids)} solids, or not valid")
    return solids[0]


@functools.cache
def _stand_in() -> Solid:
    """What takes the cover's place without its file (the case frame): the outer box (CASE_OUTER) on the rim's plane,
    with a post at each pocket centre (CASE_POCKET_XY) as tall as an ear and its cone, out to the plan's edge: its box
    is CASE_PLAN x CASE_OUTER[2]. Like the cover it reaches past the outer box only at the ears: a whole CASE_PLAN box
    would also fill the room between them, beside the URT-2s 1.6 mm off the case's -y face (with the case on y 0 it
    stood 0.015 mm into them)."""
    (px, py), (w, h) = P.CASE_POCKET_XY, P.CASE_PLAN
    r = max(w / 2 - px, h / 2 - py)                       # the posts reach the plan's edge both ways, clipped to it
    tall = P.CASE_COVER_POCKET[1] + P.CASE_EAR_PAST + P.CASE_COVER_POCKET[0] / 2 + P.CASE_POCKET_WALL
    posts = [Cylinder(r, tall, align=_MIN_Z).moved(Location((sx * px, sy * py, 0))) for sx in (-1, 1) for sy in (-1, 1)]
    plan = Box(w, h, P.CASE_OUTER[2], align=_MIN_Z)
    return (Box(*P.CASE_OUTER, align=_MIN_Z).fuse(*posts) & plan).solids()[0]


def cover_or_box() -> tuple[Shape, bool]:
    """The cover in the case frame, and whether it is the user's mesh: (cover(), True) when verified(), else the
    stand-in box (`_stand_in`) and False, as cad.vendor_parts does for a missing STEP. verified() is read on every
    call."""
    if verified():
        return cover(), True
    return _stand_in(), False


def cover_location() -> Location:
    """Where the case frame goes in the body frame: its rim on the deck's top at (CASE_X, CASE_Y), the ports toward
    +y."""
    return Location((P.CASE_X, P.CASE_Y, P.DECK_Z + P.DECK_T))


def edit_zones() -> Part:
    """Where cover() may differ from mesh_solid(): a cylinder of the ear's radius plus _ZONE_GROW at each pocket
    centre, over the cover's whole height."""
    r = P.CASE_COVER_POCKET[0] / 2 + P.CASE_POCKET_WALL + _ZONE_GROW
    return Part() + [Cylinder(r, P.CASE_OUTER[2] + 2.0, align=_MIN_Z).moved(Location((x, y, -1.0)))
                     for x, y in pocket_centres()]


def cover_part() -> BuiltPart:
    """The cover as a printed part, for its mass and its 3MF only (it is not in cad.parts.PART_COUNTS): ASA, the
    frame's print class, printed rim up (turned 180 deg about y, its top on z 0), with no fasteners."""
    top = float(mesh()[0][:, 2].max())
    return BuiltPart(name="jetson_cover", solid=cover(), material=P.BODY_MATERIAL, print_class="frame",
                     print_location=Location((0.0, 0.0, top), (0.0, 180.0, 0.0)), datums={}, screws=[], nuts=0,
                     nut_pockets=[])


def cover_mass_g() -> float:
    """g of the printed cover, without its magnets: cover() at effective_density(cover_part())."""
    part = cover_part()
    return part.solid.volume * 1e-9 * effective_density(part) * 1e3      # mm^3 -> m^3, kg/m^3, kg -> g


def measure() -> CaseMeasure:
    """The case's numbers from its mesh (CaseMeasure: what each is and where cad.params keeps it)."""
    verts, tris = mesh()
    holes, hole_d, hole_depth = _holes(verts, tris)
    (x0, x1, y0, y1), inner_r = _inner(verts, tris, holes)
    lo, hi = verts.min(axis=0), verts.max(axis=0)
    plan = cover().bounding_box()
    return CaseMeasure(outer=tuple(float(v) for v in hi - lo), inner=(x1 - x0, y1 - y0), inner_r=inner_r,
                       ceiling=_ceiling(verts, tris, (x0, x1, y0, y1)),
                       insert_xy=tuple(float(v) for v in np.abs(holes).mean(axis=0)),
                       insert_hole=(hole_d, hole_depth), port_span=_openings(verts, tris, 1),
                       plan=(plan.size.X, plan.size.Y))


# --- the printable 3MF ---

_CONTENT_TYPES = """<?xml version="1.0" encoding="UTF-8"?>
<Types xmlns="http://schemas.openxmlformats.org/package/2006/content-types">
 <Default Extension="rels" ContentType="application/vnd.openxmlformats-package.relationships+xml"/>
 <Default Extension="model" ContentType="application/vnd.ms-package.3dmanufacturing-3dmodel+xml"/>
</Types>
"""
_RELS = """<?xml version="1.0" encoding="UTF-8"?>
<Relationships xmlns="http://schemas.openxmlformats.org/package/2006/relationships">
 <Relationship Target="/3D/3dmodel.model" Id="rel0" Type="http://schemas.microsoft.com/3dmanufacturing/2013/01/3dmodel"/>
</Relationships>
"""


def write_3mf(path: Path = OUT_3MF) -> Path:
    """The print-posed cover (cover_part()) as a 3MF: tessellated to _TESS, its vertices merged on a _MERGE grid so the
    mesh is closed, one object placed by one build item at the bed's centre (BED), core namespace 2015/02, mm."""
    part = cover_part()
    points, triangles = part.solid.moved(part.print_location).tessellate(_TESS)
    keys = np.round(np.array([(p.X, p.Y, p.Z) for p in points]) / _MERGE).astype(np.int64)
    grid, index = np.unique(keys, axis=0, return_inverse=True)
    tris = index.reshape(-1)[np.array(triangles)]
    tris = tris[(tris[:, 0] != tris[:, 1]) & (tris[:, 1] != tris[:, 2]) & (tris[:, 2] != tris[:, 0])]
    verts = grid * _MERGE
    model = "\n".join([
        '<?xml version="1.0" encoding="UTF-8"?>',
        '<model unit="millimeter" xml:lang="en-US" xmlns="http://schemas.microsoft.com/3dmanufacturing/core/2015/02">',
        ' <resources>',
        '  <object id="1" type="model" name="Orin_nano_case_main_magnets">',
        '   <mesh>',
        '    <vertices>',
        *(f'     <vertex x="{x:.4f}" y="{y:.4f}" z="{z:.4f}"/>' for x, y, z in verts),
        '    </vertices>',
        '    <triangles>',
        *(f'     <triangle v1="{a}" v2="{b}" v3="{c}"/>' for a, b, c in tris),
        '    </triangles>',
        '   </mesh>',
        '  </object>',
        ' </resources>',
        ' <build>',
        f'  <item objectid="1" transform="1 0 0 0 1 0 0 0 1 {P.BED[0] / 2:g} {P.BED[1] / 2:g} 0"/>',
        ' </build>',
        '</model>',
        ''])
    path = Path(path)
    path.parent.mkdir(parents=True, exist_ok=True)
    with zipfile.ZipFile(path, "w", zipfile.ZIP_DEFLATED) as z:
        z.writestr("[Content_Types].xml", _CONTENT_TYPES)
        z.writestr("_rels/.rels", _RELS)
        z.writestr("3D/3dmodel.model", model)
    return path


def main(argv=None) -> int:
    if not THREE_MF.is_file():
        print(FETCH)
        return 1
    if not verified():
        print(f"{THREE_MF} is not the expected file (size {SIZE}, sha256 {SHA256})")
        return 2
    print(write_3mf(OUT_3MF))
    print(measure())
    return 0


if __name__ == "__main__":
    sys.exit(main())
