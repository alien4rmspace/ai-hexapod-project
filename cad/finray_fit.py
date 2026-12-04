"""Where the Fin-Ray gripper's four blade plates sit on its two jaws (spec F2 of the 2026-12-02 Fin-Ray design),
measured from the 3MF's meshes (cad.finray.triangles): `plate_poses`, the source of P.FINRAY_PLATE_POSES, which
tests/cad/test_finray.py re-measures whenever the file is here.

Two M3 bolts hold each plate to its jaw through the two holes at its base. The holes line up with the jaw's: that fixes
where the plate sits across their axis. The plate stands in a slot, between one of the jaw's outer ears and its centre
rib, centred in it (its 10 mm in the slot's 11): that fixes where it sits along the axis. Which way round it goes is the
designer's photo's (F2: the choice is written down here, TIP and FACING): its tip (local +z) points out of the jaw and
its ridged edge (local -x) faces the other finger.

A hole is a bore: an edge-joined cluster of the mesh's wall triangles (their normals square to the axis, facing it) that
goes right round, its centre and radius a least-squares circle through its vertices. The plate's bolt holes are its two
bores through its thickness (local y). The jaw's are its bores of the plate's hole radius (the clearance holes in its
ears) about the axis the plate's holes turn onto, one hole per axis line. The slot's faces are where the bores along a
hole's line stop: the ears' clearance holes and the rib's tapped hole each run from face to face.

Units: mm, each part in its own frame (the jaws in their stock SO-101 mesh frames, the plate in its object frame);
quaternions are MuJoCo's (w, x, y, z).
"""
from __future__ import annotations

import functools
import math
from typing import NamedTuple

import numpy as np
from build123d import Location
from scipy.sparse import coo_matrix
from scipy.sparse.csgraph import connected_components

from cad import finray

PLATE = "finray_blade"
JAWS = ("finray_fixed_jaw", "finray_moving_jaw")
# Which way round each jaw's plates sit (spec F2: the designer's photo), in the jaw's stock mesh frame: the tip (the
# plate's local +z) points out of the jaw, and the ridged edge (local -x) faces the other finger.
TIP = {"finray_fixed_jaw": (0.0, 0.0, 1.0), "finray_moving_jaw": (0.0, -1.0, 0.0)}
FACING = {"finray_fixed_jaw": (1.0, 0.0, 0.0), "finray_moving_jaw": (-1.0, 0.0, 0.0)}
PLATE_HOLE_AXIS = (0.0, 1.0, 0.0)  # the plate's bolt holes run through its thickness, its local y
WALL_SINE = 0.01           # a bore's wall triangles: their normals within this (the sine) of square to its axis (the
                           # 3MF's facets lean by up to 0.0011: their two rims are a little twisted)
BORE_FIT = 0.01            # mm: a bore's vertices lie within this of its circle
BORE_ARC_GAP_DEG = 45.0    # a bore goes right round: no wider gap than this between its vertices' bearings round its
                           # centre (a fillet's arc, a quarter or so, doesn't)
SAME_RADIUS = 0.01         # mm: the jaw's clearance holes have the plate's hole radius to this
COAXIAL = 0.05             # mm: bores whose axes are this close are one hole's


class Bore(NamedTuple):
    """A cylindrical hole in a part's frame: `centre` on its axis, halfway along it; `axis` a unit vector, its largest
    component positive; `radius`; `span` its ends along the axis (centre @ axis is their middle)."""
    centre: np.ndarray
    axis: np.ndarray
    radius: float
    span: tuple[float, float]


@functools.cache
def _mesh(mesh: str) -> tuple[np.ndarray, np.ndarray, np.ndarray, np.ndarray]:
    """The mesh's triangles (n, 3, 3), their unit normals (zero for a zero-area sliver), their centroids and each
    corner's index among the mesh's distinct vertices (n, 3)."""
    t = np.array(finray.triangles(mesh))
    n = np.cross(t[:, 1] - t[:, 0], t[:, 2] - t[:, 0])
    size = np.linalg.norm(n, axis=1, keepdims=True)
    n = np.divide(n, size, out=np.zeros_like(n), where=size > 0)
    _, index = np.unique(t.reshape(-1, 3), axis=0, return_inverse=True)
    return t, n, t.mean(axis=1), index.reshape(-1, 3)


def _positive(axis) -> np.ndarray:
    a = np.asarray(axis, dtype=float)
    a = a / np.linalg.norm(a)
    return a if a[np.argmax(np.abs(a))] > 0 else -a


def _across(axis: np.ndarray) -> tuple[np.ndarray, np.ndarray]:
    """Two unit vectors square to the axis and to each other."""
    b1 = np.cross(axis, (1.0, 0.0, 0.0) if abs(axis[0]) < 0.9 else (0.0, 1.0, 0.0))
    b1 /= np.linalg.norm(b1)
    return b1, np.cross(axis, b1)


def _clusters(index: np.ndarray, picked: np.ndarray) -> list[np.ndarray]:
    """The picked triangles (indices into the mesh) in groups joined edge to edge."""
    rows = np.flatnonzero(picked)
    if not len(rows):
        return []
    f = index[rows]
    edges = np.sort(np.concatenate([f[:, [0, 1]], f[:, [1, 2]], f[:, [2, 0]]]), axis=1)
    key = edges[:, 0] * (int(index.max()) + 1) + edges[:, 1]
    owner = np.tile(np.arange(len(rows)), 3)
    order = np.argsort(key, kind="stable")
    key, owner = key[order], owner[order]
    same = key[1:] == key[:-1]
    graph = coo_matrix((np.ones(int(same.sum())), (owner[:-1][same], owner[1:][same])), shape=(len(rows),) * 2)
    _, label = connected_components(graph, directed=False)
    return [rows[label == k] for k in range(label.max() + 1)]


def _circle(p: np.ndarray) -> tuple[np.ndarray, float]:
    """The least-squares circle through 2-D points (the algebraic fit): its centre and radius."""
    sol = np.linalg.lstsq(np.c_[2 * p, np.ones(len(p))], (p * p).sum(axis=1), rcond=None)[0]
    return sol[:2], float(math.sqrt(sol[2] + sol[:2] @ sol[:2]))


def bores(mesh: str, axis) -> list[Bore]:
    """Every bore about the axis direction in the mesh (finray.MESHES name), in its frame: a cluster of wall triangles
    whose vertices lie within BORE_FIT of a circle, go right round it (BORE_ARC_GAP_DEG) and face its centre."""
    t, n, c, index = _mesh(mesh)
    a = _positive(axis)
    b1, b2 = _across(a)
    wall = (np.abs(n @ a) < WALL_SINE) & (np.abs(n).sum(axis=1) > 0)
    out = []
    for rows in _clusters(index, wall):
        pts = t[rows].reshape(-1, 3)
        p2 = np.c_[pts @ b1, pts @ b2]
        centre, r = _circle(p2)
        d = p2 - centre
        if np.abs(np.linalg.norm(d, axis=1) - r).max() > BORE_FIT:
            continue
        bearing = np.sort(np.arctan2(d[:, 1], d[:, 0]))
        if math.degrees(np.diff(np.r_[bearing, bearing[0] + 2 * math.pi]).max()) > BORE_ARC_GAP_DEG:
            continue
        out_of_axis = np.c_[c[rows] @ b1, c[rows] @ b2] - centre
        if ((n[rows] @ np.c_[b1, b2]) * out_of_axis).sum(axis=1).max() >= 0:    # a boss's walls face away
            continue
        along = pts @ a
        lo, hi = float(along.min()), float(along.max())
        out.append(Bore(centre[0] * b1 + centre[1] * b2 + (lo + hi) / 2 * a, a, r, (lo, hi)))
    return out


def _off_axis(p: np.ndarray, bore: Bore) -> float:
    """How far the point p lies off the bore's axis."""
    return float(np.linalg.norm(np.cross(p - bore.centre, bore.axis)))


@functools.cache
def plate_holes() -> tuple[Bore, ...]:
    """The plate's two bolt holes in its frame: its bores through its thickness (PLATE_HOLE_AXIS), in order of local
    x."""
    holes = sorted(bores(PLATE, PLATE_HOLE_AXIS), key=lambda b: b.centre[0])
    if len(holes) != 2 or abs(holes[0].radius - holes[1].radius) > SAME_RADIUS:
        found = [(b.centre, b.radius) for b in holes]
        raise ValueError(f"the plate's bolt holes: want two of one radius, found {found}")
    return tuple(holes)


def plate_rotation(jaw: str) -> np.ndarray:
    """The plate's frame in the jaw's (3x3, its axes as columns): local +z along TIP, local -x along FACING."""
    z, x = np.array(TIP[jaw], dtype=float), -np.array(FACING[jaw], dtype=float)
    return np.column_stack([x, np.cross(z, x), z])


def _line_bores(jaw: str) -> tuple[np.ndarray, list[Bore]]:
    """The jaw's axis that the plate's holes turn onto, and every bore of the jaw along it."""
    axis = _positive(plate_rotation(jaw) @ np.array(PLATE_HOLE_AXIS))
    return axis, bores(jaw, axis)


@functools.cache
def jaw_holes(jaw: str) -> tuple[Bore, ...]:
    """The jaw's two bolt holes in its frame: its bores of the plate's hole radius along the plate holes' axis (the
    clearance holes through its ears), each axis line's merged into one (centre the mean, span over them all)."""
    radius = plate_holes()[0].radius
    _, found = _line_bores(jaw)
    groups: list[list[Bore]] = []
    for b in (b for b in found if abs(b.radius - radius) <= SAME_RADIUS):
        group = next((g for g in groups if _off_axis(b.centre, g[0]) <= COAXIAL), None)
        if group is None:
            groups.append([b])
        else:
            group.append(b)
    if len(groups) != 2:
        raise ValueError(f"{jaw}: want two bolt holes of radius {radius:.3f}, found {len(groups)}")
    out = []
    for g in groups:
        a = g[0].axis
        lo, hi = min(b.span[0] for b in g), max(b.span[1] for b in g)
        centre = np.mean([b.centre - (b.centre @ a) * a for b in g], axis=0) + (lo + hi) / 2 * a
        out.append(Bore(centre, a, float(np.mean([b.radius for b in g])), (lo, hi)))
    return tuple(sorted(out, key=lambda b: tuple(b.centre)))


@functools.cache
def slots(jaw: str) -> tuple[tuple[float, float], ...]:
    """The jaw's plate slots, (lo, hi) along the bolt holes' axis (jaw_holes' `axis`), in order: the gaps between the
    bores along a bolt hole's line (any radius: the ears' clearance holes, the rib's tapped hole), the same for both
    holes. Each is wider than the plate."""
    _, found = _line_bores(jaw)
    per_hole = []
    for hole in jaw_holes(jaw):
        spans = sorted(b.span for b in found if _off_axis(b.centre, hole) <= COAXIAL)
        merged = [list(spans[0])]
        for lo, hi in spans[1:]:
            if lo <= merged[-1][1]:
                merged[-1][1] = max(merged[-1][1], hi)
            else:
                merged.append([lo, hi])
        per_hole.append(tuple((a[1], b[0]) for a, b in zip(merged, merged[1:])))
    first = per_hole[0]
    if any(len(s) != len(first) or not np.allclose(s, first, atol=COAXIAL) for s in per_hole[1:]):
        raise ValueError(f"{jaw}: its bolt holes' slots differ: {per_hole}")
    lo, hi = plate_holes()[0].span
    if any(b - a <= hi - lo for a, b in first):
        raise ValueError(f"{jaw}: a slot {first} is no wider than the plate ({hi - lo:.2f})")
    return first


@functools.cache
def slot_roof(jaw: str) -> float:
    """Where the jaw's plate slots end, into the jaw: the level of its faces that look along the plates' tip direction
    (TIP) between a slot's two walls (along the bolt holes' axis), where each plate's base seats. A coordinate in the
    jaw's frame along the axis TIP lies on (the moving jaw's: its mesh y). ValueError unless both slots have such faces,
    all within COAXIAL of one level."""
    _, n, c, _ = _mesh(jaw)
    tip = np.array(TIP[jaw], dtype=float)
    k = int(np.argmax(np.abs(tip)))
    axis = jaw_holes(jaw)[0].axis
    along = c @ axis
    facing = (np.linalg.norm(np.cross(n, tip), axis=1) < WALL_SINE) & (n @ tip > 0)
    levels = [c[facing & (along > lo) & (along < hi), k] for lo, hi in slots(jaw)]
    found = np.concatenate(levels)
    if not all(len(level) for level in levels) or np.ptp(found) > COAXIAL:
        seen = [np.unique(level).round(3).tolist() for level in levels]
        raise ValueError(f"{jaw}: its slots' roofs: want one level in each slot, found {seen}")
    return float(found.mean())


def blade_mount(jaw: str) -> dict:
    """The jaw's blade mount in its frame, mm, in P.FINRAY_BLADE_MOUNT's form: "slots" (slots), "roof" (slot_roof) and
    "bores", every bore on the plate holes' two lines (jaw_holes) as ((its two coordinates across the bolt axis, in the
    frame's order), radius, its span along the axis), by radius, then span, then place: the centre rib's tapped holes,
    then the ears' clearance holes, each from face to face."""
    axis, found = _line_bores(jaw)
    across = [i for i in range(3) if i != int(np.argmax(np.abs(axis)))]
    lines = jaw_holes(jaw)
    on = [b for b in found if any(_off_axis(b.centre, h) <= COAXIAL for h in lines)]
    bores = sorted(((tuple(float(b.centre[i]) for i in across), float(b.radius), tuple(float(s) for s in b.span))
                    for b in on), key=lambda b: (round(b[1], 2), b[2], b[0]))
    return {"slots": slots(jaw), "roof": slot_roof(jaw), "bores": tuple(bores)}


def _quat(r: np.ndarray) -> tuple[float, float, float, float]:
    """A rotation matrix as a unit quaternion (w, x, y, z): w >= 0, and where w is 0 the first non-zero part > 0."""
    k = int(np.argmax([np.trace(r), r[0, 0], r[1, 1], r[2, 2]]))
    if k == 0:
        s = 2 * math.sqrt(1 + np.trace(r))
        q = (s / 4, (r[2, 1] - r[1, 2]) / s, (r[0, 2] - r[2, 0]) / s, (r[1, 0] - r[0, 1]) / s)
    else:
        i, j, m = k - 1, k % 3, (k + 1) % 3
        s = 2 * math.sqrt(1 + r[i, i] - r[j, j] - r[m, m])
        v = [0.0, 0.0, 0.0]
        v[i], v[j], v[m] = s / 4, (r[j, i] + r[i, j]) / s, (r[m, i] + r[i, m]) / s
        q = ((r[m, j] - r[j, m]) / s, *v)
    q = np.array(q, dtype=float) / np.linalg.norm(q)
    lead = next(c for c in q if abs(c) > 1e-12)
    return tuple(float(c) + 0.0 for c in (q if lead > 0 else -q))      # + 0.0: no -0.0


def _plate_hole_points(jaw: str) -> list[np.ndarray]:
    """The plate's two hole points (mm) turned into the jaw's frame (plate_rotation), from the plate's origin, at the
    plate's mid-thickness along its local y."""
    holes = plate_holes()
    mid = sum(holes[0].span) / 2
    r = plate_rotation(jaw)
    return [r @ (h.centre + (mid - h.centre @ h.axis) * h.axis) for h in holes]


def plate_poses() -> dict[str, tuple[tuple[tuple[float, float, float], tuple[float, float, float, float]], ...]]:
    """Each jaw's two plates (JAWS), in its stock mesh frame: (position mm, quaternion), one per slot in order along
    the bolt holes' axis. The rotation is plate_rotation's; the position puts the plate's two holes on the jaw's two
    (the pairing that fits, a least-squares mean of the two) with the plate's mid-thickness in the slot's middle."""
    out = {}
    for jaw in JAWS:
        r = plate_rotation(jaw)
        theirs = jaw_holes(jaw)
        a = theirs[0].axis
        ours = _plate_hole_points(jaw)                        # the plate's, mid-thickness
        poses = []
        for lo, hi in slots(jaw):
            at = [b.centre + ((lo + hi) / 2 - b.centre @ a) * a for b in theirs]    # the jaw's, mid-slot
            fits = []
            for pair in ((0, 1), (1, 0)):
                p = np.mean([at[j] - ours[i] for i, j in enumerate(pair)], axis=0)
                fits.append((max(float(np.linalg.norm(ours[i] + p - at[j])) for i, j in enumerate(pair)), tuple(p)))
            miss, p = min(fits)
            if miss > COAXIAL:
                raise ValueError(f"{jaw}: the plate's holes miss the jaw's by {miss:.3f} mm")
            poses.append((tuple(float(v) + 0.0 for v in p), _quat(r)))
        out[jaw] = tuple(poses)
    return out


# --- the gripper joint's measured range (spec F3) ---

RANGE_STEP_DEG = 0.1      # the closed end is found, and rounded up into the clear side, to this
OPEN_DEG = 100.0          # the open end, unless the moving jaw meets the gripper link's solids before it
HORN_SEAT_MM = 11.0       # the moving jaw's facets nearer than this to the hinge axis sit on the STS3215's horn
SLAB_HALF_MM = 1.0        # jaw_gaps_mm measures within this of the depth, either side, along the approach axis
SEARCH_DEG = (-30.0, 30.0)    # the closed end is looked for between: touching at the first, clear at the second
MOVING, FIXED = "moving_jaw_so101_v1", "gripper"


def _parts():
    """The solids that matter: the moving jaw's parts (its jaw and plates) and the gripper link's (the STS3215, fixed
    jaw and plates), each (label, solid in its link's frame, mm), and the plates of each."""
    from cad import arm
    solids = arm.link_solids()
    if solids is None:
        raise RuntimeError(f"the SO-101 STEPs or the Fin-Ray STLs aren't here: {arm.FETCH}")
    plates = {link: [s for label, s in solids[link] if arm.label_mesh(link, label) == PLATE] for link in (MOVING, FIXED)}
    return solids, plates


def _placed(deg: float):
    from cad import arm
    return arm.link_locations(np.radians([0, 0, 0, 0, 0, deg]))


_MESHES: dict[int, tuple[object, np.ndarray]] = {}


def _mesh_of(solid, at=None) -> np.ndarray:
    """A solid's triangles (n, 3, 3), mm, in its frame (tessellated once per solid), moved by the Location `at`."""
    if id(solid) not in _MESHES:
        v, t = solid.tessellate(0.05)
        v = np.array([(p.X, p.Y, p.Z) for p in v], dtype=float)
        _MESHES[id(solid)] = (solid, v[np.array(t)])        # the solid kept, so its id isn't reused
    return _apply(_MESHES[id(solid)][1], at)


def _apply(tris: np.ndarray, at) -> np.ndarray:
    """Triangles (n, 3, 3) moved by the Location `at` (None: not moved)."""
    if at is None:
        return tris
    o = at.position
    cols = [(at * Location(d)).position - o for d in ((1, 0, 0), (0, 1, 0), (0, 0, 1))]
    r = np.array([(c.X, c.Y, c.Z) for c in cols]).T
    return tris @ r.T + np.array((o.X, o.Y, o.Z))


def _point_tri(p: np.ndarray, t: np.ndarray) -> np.ndarray:
    """Closest points on triangles t (n, 3, 3) to points p (n, 3): Ericson's, vectorised."""
    a, b, c = t[:, 0], t[:, 1], t[:, 2]
    ab, ac, ap = b - a, c - a, p - a
    dot = lambda x, y: (x * y).sum(axis=1)
    d1, d2 = dot(ab, ap), dot(ac, ap)
    bp = p - b
    d3, d4 = dot(ab, bp), dot(ac, bp)
    cp = p - c
    d5, d6 = dot(ab, cp), dot(ac, cp)
    va, vb, vc = d3 * d6 - d5 * d4, d5 * d2 - d1 * d6, d1 * d4 - d3 * d2
    with np.errstate(all="ignore"):
        # the interior, then each edge, then each vertex, the later overriding
        denom = va + vb + vc
        v, w = vb / denom, vc / denom
        q = a + ab * v[:, None] + ac * w[:, None]
        e = np.clip(d1 / (d1 - d3), 0, 1)[:, None]
        q = np.where(((vc <= 0) & (d1 >= 0) & (d3 <= 0))[:, None], a + ab * e, q)
        e = np.clip(d2 / (d2 - d6), 0, 1)[:, None]
        q = np.where(((vb <= 0) & (d2 >= 0) & (d6 <= 0))[:, None], a + ac * e, q)
        e = np.clip((d4 - d3) / ((d4 - d3) + (d5 - d6)), 0, 1)[:, None]
        q = np.where(((va <= 0) & (d4 - d3 >= 0) & (d5 - d6 >= 0))[:, None], b + (c - b) * e, q)
    q = np.where(((d1 <= 0) & (d2 <= 0))[:, None], a, q)
    q = np.where(((d3 >= 0) & (d4 <= d3))[:, None], b, q)
    q = np.where(((d6 >= 0) & (d5 <= d6))[:, None], c, q)
    return q


def _seg_seg(p1, q1, p2, q2) -> np.ndarray:
    """Shortest distance between segments p1q1 and p2q2 (n, 3 each): Ericson's, vectorised."""
    d1, d2, r = q1 - p1, q2 - p2, p1 - p2
    dot = lambda x, y: (x * y).sum(axis=1)
    a, e, f = dot(d1, d1), dot(d2, d2), dot(d2, r)
    c, b = dot(d1, r), dot(d1, d2)
    eps = 1e-12
    with np.errstate(all="ignore"):
        den = a * e - b * b
        s = np.where(den > eps, np.clip((b * f - c * e) / den, 0, 1), 0.0)
        t = (b * s + f) / e
        s = np.where(t < 0, np.clip(-c / a, 0, 1), np.where(t > 1, np.clip((b - c) / a, 0, 1), s))
        t = np.clip(t, 0, 1)
        # a zero-length segment (a repeated vertex): Ericson's degenerate branches
        s = np.where(a <= eps, 0.0, np.where(e <= eps, np.clip(-c / a, 0, 1), s))
        t = np.where(e <= eps, 0.0, np.where(a <= eps, np.clip(f / e, 0, 1), t))
    return np.linalg.norm((p1 + d1 * s[:, None]) - (p2 + d2 * t[:, None]), axis=1)


def _edges_cross(seg_a, seg_b, tri) -> np.ndarray:
    """Whether segments seg_a->seg_b (n, 3) pass through triangles tri (n, 3, 3) (Moller-Trumbore)."""
    d = seg_b - seg_a
    e1, e2 = tri[:, 1] - tri[:, 0], tri[:, 2] - tri[:, 0]
    h = np.cross(d, e2)
    det = (e1 * h).sum(axis=1)
    with np.errstate(all="ignore"):
        f = 1.0 / det
        s = seg_a - tri[:, 0]
        u = f * (s * h).sum(axis=1)
        qv = np.cross(s, e1)
        v = f * (d * qv).sum(axis=1)
        t = f * (e2 * qv).sum(axis=1)
    with np.errstate(invalid="ignore"):
        return (np.abs(det) > 1e-12) & (u >= 0) & (v >= 0) & (u + v <= 1) & (t >= 0) & (t <= 1)


def _tri_distance(ta: np.ndarray, tb: np.ndarray) -> np.ndarray:
    """The exact distance between paired triangles (n, 3, 3 each), 0 where they cross."""
    best = np.full(len(ta), np.inf)
    for i in range(3):
        for x, y in ((ta, tb), (tb, ta)):
            d = np.linalg.norm(x[:, i] - _point_tri(x[:, i], y), axis=1)
            best = np.minimum(best, np.where(np.isnan(d), np.inf, d))       # a zero-area facet has no interior: its edges decide
    for i in range(3):
        for j in range(3):
            best = np.minimum(best, _seg_seg(ta[:, i], ta[:, (i + 1) % 3], tb[:, j], tb[:, (j + 1) % 3]))
    crossing = np.zeros(len(ta), bool)
    for i in range(3):
        crossing |= _edges_cross(ta[:, i], ta[:, (i + 1) % 3], tb) | _edges_cross(tb[:, i], tb[:, (i + 1) % 3], ta)
    return np.where(crossing, 0.0, best)


def mesh_distance(a: np.ndarray, b: np.ndarray) -> float:
    """The shortest distance between two triangle meshes (n, 3, 3), exact between their facets (0 where they cross),
    among the facet pairs whose bounding boxes lie within `cap` of each other: the closest pair of corners and
    centroids, which is no nearer than the meshes are. It is a surface-to-surface distance: a mesh wholly inside
    another, its surfaces not crossing, gives the positive distance between the surfaces, not 0 (the range
    measurement only asks whether the plates' surfaces cross or touch, and the plates never nest)."""
    from scipy.spatial import cKDTree
    pa, pb = np.vstack([a.reshape(-1, 3), a.mean(1)]), np.vstack([b.reshape(-1, 3), b.mean(1)])
    cap = float(cKDTree(pb).query(pa)[0].min())
    lo_a, hi_a, lo_b, hi_b = a.min(1), a.max(1), b.min(1), b.max(1)
    ia = np.flatnonzero(((lo_a <= hi_b.max(0) + cap) & (hi_a >= lo_b.min(0) - cap)).all(1))
    ib = np.flatnonzero(((lo_b <= hi_a.max(0) + cap) & (hi_b >= lo_a.min(0) - cap)).all(1))
    best = cap
    for k in range(0, len(ia), 200):
        chunk = ia[k:k + 200]
        near = ((lo_a[chunk, None] <= hi_b[None, ib] + best) & (hi_a[chunk, None] >= lo_b[None, ib] - best)).all(2)
        r, c = np.nonzero(near)
        if len(r):
            d = _tri_distance(a[chunk[r]], b[ib[c]])
            if np.isnan(d).any():
                raise ValueError("mesh_distance: a facet pair's distance came out NaN")
            best = min(best, float(d.min()))
    return best


def _min_distance(a, b) -> float:
    """The shortest distance between any of the solids a and any of b, each (solid in its link's frame, the link's
    Location): 0 once they touch (mesh_distance on their tessellations: build123d's distance_to takes minutes on these)."""
    ma, mb = [_mesh_of(s, at) for s, at in a], [_mesh_of(s, at) for s, at in b]
    return min(mesh_distance(x, y) for x in ma for y in mb)


def plate_gap_mm(deg: float) -> float:
    """The distance between the moving jaw's two plates and the fixed jaw's two, placed at the gripper angle deg."""
    _, plates = _parts()
    locs = _placed(deg)
    return _min_distance([(s, locs[MOVING]) for s in plates[MOVING]], [(s, locs[FIXED]) for s in plates[FIXED]])


def moving_jaw_clash(deg: float) -> bool:
    """The moving jaw or its plates touch a solid of the gripper link (the STS3215, fixed jaw, plates) at deg. The jaw
    is bolted on the STS3215's horn: its facets within HORN_SEAT_MM of the hinge axis (the z axis of its link frame)
    stay against the horn at every angle and are left out of the jaw-to-STS3215 pair; the rest of the jaw is not."""
    solids, _ = _parts()
    locs = _placed(deg)
    for ml, ms in solids[MOVING]:
        tris = _mesh_of(ms)
        seat = ml == "finray_moving_jaw"
        if seat:
            radius = np.linalg.norm(tris[:, :, :2], axis=2).min(axis=1)
        for gl, gs in solids[FIXED]:
            mine = tris[radius >= HORN_SEAT_MM] if seat and gl.startswith("sts3215") else tris
            if len(mine) and mesh_distance(_apply(mine, locs[MOVING]), _mesh_of(gs, locs[FIXED])) == 0.0:
                return True
    return False


def gripper_range_deg() -> tuple[float, float]:
    """The gripper joint's (closed, open) range in degrees, measured on cad.arm.link_solids().

    Closed: the angle where the moving jaw's plates first touch the fixed jaw's, bisected on the RANGE_STEP_DEG grid, the
    first angle on the clear side. Open: OPEN_DEG, unless the moving jaw or its plates touch the gripper link's solids
    at a whole degree from 0 to OPEN_DEG: then the last clear whole degree before the first clash."""
    lo, hi = SEARCH_DEG
    k_touch, k_clear = round(lo / RANGE_STEP_DEG), round(hi / RANGE_STEP_DEG)
    if plate_gap_mm(k_touch * RANGE_STEP_DEG) > 0 or plate_gap_mm(k_clear * RANGE_STEP_DEG) == 0:
        raise ValueError(f"the plates don't first touch between {lo} and {hi} deg")
    while k_clear - k_touch > 1:
        mid = (k_touch + k_clear) // 2
        if plate_gap_mm(mid * RANGE_STEP_DEG) == 0:
            k_touch = mid
        else:
            k_clear = mid
    closed = round(k_clear * RANGE_STEP_DEG, 1)
    open_ = OPEN_DEG
    for whole in range(0, int(OPEN_DEG) + 1):        # whole degrees up from 0 (not assumed monotonic): the first clash
        if moving_jaw_clash(float(whole)):
            open_ = float(whole - 1)
            break
    return closed, open_


def _clip_z(tris: np.ndarray, lo: float, hi: float) -> np.ndarray:
    """The triangles (n, 3, 3) cut to the slab lo <= z <= hi (each clipped polygon fanned into triangles)."""
    out = []
    for t in tris[(tris[:, :, 2].max(1) >= lo) & (tris[:, :, 2].min(1) <= hi)]:
        poly = list(t)
        for keep, plane in ((lambda p: p[2] >= lo, lo), (lambda p: p[2] <= hi, hi)):
            nxt = []
            for i, p in enumerate(poly):
                q = poly[(i + 1) % len(poly)]
                if keep(p):
                    nxt.append(p)
                if keep(p) != keep(q):
                    nxt.append(p + (q - p) * ((plane - p[2]) / (q[2] - p[2])))
            poly = nxt
            if len(poly) < 3:
                break
        out += [(poly[0], poly[i], poly[i + 1]) for i in range(1, len(poly) - 1)] if len(poly) >= 3 else []
    return np.array(out).reshape(-1, 3, 3)


def _tip_point(link: str, at: Location) -> np.ndarray:
    """The finger's tip point in the frame `at` puts the link in: the midpoint of its two plates' furthest points along
    the plates' own tip direction (the plate's local +z, placed in the link)."""
    from cad import arm
    meshes = [m for label, m in arm._placements(so101_link(link)) if m.name == PLATE]
    solids = [s for label, s in arm.link_solids()[link] if arm.label_mesh(link, label) == PLATE]
    ends = []
    for m, solid in zip(meshes, solids):
        w, x, y, z = m.quat
        up = np.array([2 * (x * z + w * y), 2 * (y * z - w * x), 1 - 2 * (x * x + y * y)])   # R @ (0, 0, 1)
        tris = _mesh_of(solid).reshape(-1, 3)
        ends.append(tris[np.argmax(tris @ up)])
    pts = np.array(ends)
    return (_mesh_of_points(pts.mean(axis=0), at))


def _mesh_of_points(p: np.ndarray, at: Location) -> np.ndarray:
    v = (at * Location(tuple(float(c) for c in p))).position
    return np.array((v.X, v.Y, v.Z))


def so101_link(name: str):
    from cad import so101
    return next(l for l in so101.links() if l.name == name)


def jaw_gaps_mm(deg: float, depth: float) -> tuple[float, float]:
    """(the tip gap, the gap `depth` mm back from the fixed finger's tip), the gripper at deg.

    The tip gap is the distance between the two fingers' tip points: a finger's is the midpoint of its two plates'
    furthest points along the plates' own tip direction (their local +z, placed): _tip_point.

    The slab gap: the approach axis is the gripperframe site's x, the gripper body's -z; the fixed finger's tip is its
    plates' lowest point along it and "back" is toward +z. The gap is the shortest distance between the moving plates
    and the fixed plates (both of each finger), measured in the gripper body's frame on the parts of their surfaces
    within SLAB_HALF_MM (+-1 mm) either side of that depth, a slab square to the approach axis: the plates' facets are
    clipped to the slab, then mesh_distance. Where one finger has nothing in the slab (the opened moving finger has
    swung out of it), math.inf."""
    _, plates = _parts()
    locs = _placed(deg)
    to_gripper = locs[FIXED].inverse()
    fixed = [_mesh_of(s) for s in plates[FIXED]]                           # the gripper body's frame
    moving = [_mesh_of(s, to_gripper * locs[MOVING]) for s in plates[MOVING]]
    tip = min(float(m[:, :, 2].min()) for m in fixed)
    tip_gap = float(np.linalg.norm(_tip_point(FIXED, Location()) - _tip_point(MOVING, to_gripper * locs[MOVING])))

    def gap_at(back: float) -> float:
        z = tip + back
        cut = [[c for c in (_clip_z(m, z - SLAB_HALF_MM, z + SLAB_HALF_MM) for m in group) if len(c)]
               for group in (moving, fixed)]
        return math.inf if not all(cut) else min(mesh_distance(x, y) for x in cut[0] for y in cut[1])
    return tip_gap, gap_at(depth)


PICK_DEPTH_STEP_MM = 1.0   # pick_open_deg samples the fingers' gap this often along the approach axis (not a part dim)


def pick_open_deg() -> float:
    """The scripted pick's opening (hexapod.arm.PICK_OPEN; spec F8, ruling R24), deg: the smallest whole degree, up
    from the closed end of P.FINRAY_GRIPPER_RANGE_DEG, at which the open fingers clear the item's footprint all the
    way up the span where they pass it at "down". jaw_gaps_mm's slab gap, sampled every PICK_DEPTH_STEP_MM from the
    tool point's level (P.FINRAY_GRIP_DEPTH back from the fixed finger's tip) and at the item's top level, must be at
    least E + 2 PICK_JAW_MARGIN at every sample. E is the item's largest extent along the closing axis over
    hexapod.arm.pick_targets() (item_extent_along_closing at each grasp_ik pose, the item unturned). The item's top is
    ARM_ITEM_SIZE[2] / 2 over the tool point (at the item's centre height), along the approach axis, which leans off
    straight down (hexapod.arm.IK_LEAN_DEG), so that over the cosine of its lean: the deepest over the zone. A slab the
    opened moving finger has swung out of has an inf gap, nothing of it there. ValueError if a target has no IK, if
    the first such degree qualifies only because the moving finger has left the whole span (every gap inf), or if
    none does up to the open end."""
    from cad import params as P
    from hexapod import arm as shared
    extents, tops = [], []
    for target in shared.pick_targets():
        ik = shared.grasp_ik(target)
        if not ik.ok:
            raise ValueError(f"no IK for the pick at {np.round(target * 1000, 1)} mm")
        extents.append(shared.item_extent_along_closing(ik.q))
        rise = -float(shared.tool_transform(ik.q)[2, 0])        # mm up per mm back along the approach axis
        tops.append(P.ARM_ITEM_SIZE[2] / 2 / rise)
    need = (max(extents) + 2 * shared.PICK_JAW_MARGIN) * 1000
    top = P.FINRAY_GRIP_DEPTH + max(tops)
    depths = np.append(np.arange(P.FINRAY_GRIP_DEPTH, top, PICK_DEPTH_STEP_MM), top)
    closed, open_ = P.FINRAY_GRIPPER_RANGE_DEG
    for deg in range(math.ceil(closed), math.floor(open_) + 1):
        gaps = []
        for depth in depths[::-1]:            # the deepest first: the gap narrows toward the fingers' roots
            gaps.append(jaw_gaps_mm(float(deg), float(depth))[1])
            if gaps[-1] < need:
                break
        else:
            if math.isinf(min(gaps)):
                raise ValueError(f"at {deg} deg the moving finger has left the span from the tool point's level up to "
                                 f"the item's top ({P.FINRAY_GRIP_DEPTH:g} to {top:.2f} mm back from the fixed "
                                 f"finger's tip) before its gap reached {need:.2f} mm")
            return float(deg)
    raise ValueError(f"the fingers never open {need:.2f} mm apart from the tool point's level up to the item's top "
                     f"by the open end, {open_:g} deg")


# --- the collision boxes (spec F6) ---

BOX_STEP_MM = 0.1         # a box's centre is rounded to this, its half sizes up to the multiple that still covers
CREST_SINE = 1e-3         # crest_line: consecutive hull edges whose normals differ by less than this (the sine) are one
                          # straight run


def _box(points: np.ndarray, axes: np.ndarray) -> tuple:
    """The points' (n, 3) bounding box in the frame whose axes are the columns of `axes`: ("box", half sizes, centre,
    quaternion) in the points' own frame, the centre rounded to BOX_STEP_MM and the half sizes up to the multiple of it
    that still covers."""
    local = points @ axes
    lo, hi = local.min(0), local.max(0)
    centre = np.round((lo + hi) / 2 / BOX_STEP_MM) * BOX_STEP_MM
    half = np.ceil(np.maximum(hi - centre, centre - lo) / BOX_STEP_MM - 1e-9) * BOX_STEP_MM
    quat = _quat(axes)
    return ("box", tuple(round(float(h), 1) for h in half),
            tuple(round(float(c), 1) + 0.0 for c in axes @ centre), tuple(round(c, 7) for c in quat))


def _link_points(link: str, mesh: str) -> list[tuple[np.ndarray, np.ndarray]]:
    """Each collision mesh `mesh` of the so101 link as (its vertices (n, 3) in the link's frame, mm; its rotation
    (3x3))."""
    out = []
    for m in so101_link(link).meshes:
        if m.name == mesh and m.collision:
            w, x, y, z = m.quat
            r = np.array([[1 - 2 * (y * y + z * z), 2 * (x * y - z * w), 2 * (x * z + y * w)],
                          [2 * (x * y + z * w), 1 - 2 * (x * x + z * z), 2 * (y * z - x * w)],
                          [2 * (x * z - y * w), 2 * (y * z + x * w), 1 - 2 * (x * x + y * y)]])
            v = np.array(sorted({p for t in finray.triangles(mesh) for p in t}), dtype=float)
            out.append((v @ r.T + np.array(m.pos) * 1000, r))
    return out


@functools.cache
def crest_line() -> tuple[np.ndarray, np.ndarray]:
    """The plate's ridge-crest line in its own frame (mm), its two ends (x, 0, z), base end first: the supporting line
    of its profile (its vertices seen along its thickness, local y) on its ridged side, which faces the other finger
    (local -x, FACING): the longest straight run of the profile's convex hull whose outward normal points to -x (its
    consecutive edges' normals within CREST_SINE). The crests touch it; every other point of the plate lies behind it."""
    from scipy.spatial import ConvexHull
    t, _, _, _ = _mesh(PLATE)
    profile = np.unique(t.reshape(-1, 3)[:, [0, 2]], axis=0)
    ring = profile[ConvexHull(profile).vertices]                 # counter-clockwise
    edge = np.roll(ring, -1, axis=0) - ring
    length = np.linalg.norm(edge, axis=1)
    normal = np.c_[edge[:, 1], -edge[:, 0]] / length[:, None]     # outward
    before = np.roll(normal, 1, axis=0)
    turn = np.abs(normal[:, 0] * before[:, 1] - normal[:, 1] * before[:, 0]) >= CREST_SINE   # edge k starts a run
    if not turn.any():
        raise ValueError("the plate's profile hull has no corners")
    first = int(np.argmax(turn))
    runs, start = [], first
    for k in range(first + 1, first + len(ring) + 1):
        if turn[k % len(ring)]:
            runs.append((start, k))
            start = k
    side = [(sum(length[j % len(ring)] for j in range(a, b)), a, b) for a, b in runs if normal[a % len(ring), 0] < 0]
    _, a, b = max(side)
    ends = sorted((ring[a % len(ring)], ring[b % len(ring)]), key=lambda e: e[1])
    return tuple(np.array([e[0], 0.0, e[1]]) for e in ends)


def _finger(link: str) -> tuple[np.ndarray, np.ndarray]:
    """The link's finger: its two plates' vertices (n, 3; the link's frame, mm) and its box's axes (fit_collision's;
    3x3, as columns): the ridge-crest line's direction, base to tip (crest_line, placed), the plate's local y (the
    thickness) and their cross product."""
    plates = _link_points(link, PLATE)
    if len(plates) != 2 or not np.allclose(plates[0][1], plates[1][1]):
        raise ValueError(f"{link}: want two plates of one orientation, found {len(plates)}")
    r = plates[0][1]
    base, tip = crest_line()
    along = r @ ((tip - base) / np.linalg.norm(tip - base))
    return np.vstack([v for v, _ in plates]), np.column_stack([along, r[:, 1], np.cross(along, r[:, 1])])


def fit_collision() -> dict[str, tuple[tuple, ...]]:
    """The two gripper links' P.ARM_COLLISION entries, fitted to the Fin-Ray parts (mm, in each link's frame):
    - gripper: the STS3215's box as it is (the stock fit), then the fixed jaw's root, its mesh's bounding box square to
      the link, then the fixed finger;
    - moving_jaw_so101_v1: the moving jaw's root (square), then its finger.
    A finger is one box over both its plates, turned to lie along their ridged faces (spec F6; _finger): its axes are
    the ridge-crest line's direction (crest_line: 7.5 deg off the plate's local z, leaning away from the other finger
    toward the tip), the thickness axis (local y) and their cross product, and its extent is the plates' bounding box
    in that frame, so its inner face is the crests' supporting plane."""
    from cad import params as P
    out = {}
    for link, jaw, head in (("gripper", "finray_fixed_jaw", P.ARM_COLLISION["gripper"][:1]),
                            (MOVING, "finray_moving_jaw", ())):
        (root, _), = _link_points(link, jaw)
        out[link] = (*head, _box(root, np.eye(3)), _box(*_finger(link)))
    return out


# --- the tool point (spec F4) ---

def _site_axes() -> np.ndarray:
    """The official `gripperframe` site's axes in the gripper body's frame (3x3, as columns): x the approach axis (the
    body's -z, out of the fingers), z the closing axis (the body's +x, from the fixed finger toward the moving one)."""
    from cad import so101
    from hexapod.arm import _quat_matrix
    return _quat_matrix(so101.official_site("gripperframe")[2])


def tool_pos_mm(grip_depth: float) -> tuple[float, float, float]:
    """The tool point (spec F4) in the gripper body's frame, mm, from the fixed finger's two plates (their mesh
    vertices where so101.links() puts them) and its box's axes (_finger: fit_collision's, unrounded), at the point
    - on the box's inner face: the plates' furthest extent along the box axis nearest the closing axis (the official
      site's z), toward the moving finger: where fit_collision puts that face before rounding it out to BOX_STEP_MM;
    - midway across the two plates along the box axis nearest the site's y, their thickness;
    - grip_depth back from the plates' furthest point along the approach axis (the site's x, the body's -z).
    ValueError if the two box axes are one."""
    pts, axes = _finger(FIXED)
    site = _site_axes()
    near = np.abs(axes.T @ site)                     # [box axis, site axis]
    i, j = int(np.argmax(near[:, 1])), int(np.argmax(near[:, 2]))
    if i == j:
        raise ValueError(f"the fixed finger box's axes {axes.round(6).tolist()} don't sort onto the tool site's")
    face = axes[:, j] * np.sign(axes[:, j] @ site[:, 2])       # the inner face's normal, toward the moving finger
    rows = np.array([site[:, 0], axes[:, i], face])
    along = pts @ rows.T
    want = (along[:, 0].max() - grip_depth, (along[:, 1].min() + along[:, 1].max()) / 2, along[:, 2].max())
    return tuple(float(c) + 0.0 for c in np.linalg.solve(rows, want))


def _box_corners(prim: tuple) -> np.ndarray:
    """A P.ARM_COLLISION box's 8 corners (8, 3; mm, its link's frame)."""
    from hexapod.arm import _quat_matrix
    _, half, centre, quat = prim
    signs = np.array([[sx, sy, sz] for sx in (-1, 1) for sy in (-1, 1) for sz in (-1, 1)])
    return np.array(centre) + (signs * np.array(half)) @ _quat_matrix(quat).T


def tip_clearance_mm() -> float:
    """How far the lower fingertip clears the ground at the pick, mm (spec F4: P.ARM_TIP_CLEAR): the lowest point of
    both fingers, their plates' vertices and their finger boxes' corners in P.ARM_COLLISION (each link's last entry,
    fit_collision's; the sim's contact shapes, whose lowest corner sits about 0.3 mm below the plates'), over every
    cad.arm.pick_poses() pose, at the pose's own gripper angle (0, grasp_ik's), above the ground at the walk stance
    (z = -WALK_HEIGHT, torso frame). With the current params: the pick poses' cache and hexapod.arm's (its tool
    site's among them) are cleared first, so a changed P.FINRAY_TOOL_POS moves the poses. ValueError if a pose's IK
    isn't ok."""
    from cad import arm
    from cad import params as P
    from hexapod import arm as shared
    for cached in (arm._pick_poses, shared._site, shared._chain, shared._subtrees):
        cached.cache_clear()
    fingers = {link: np.vstack([_finger(link)[0], _box_corners(P.ARM_COLLISION[link][-1])]) / 1000
               for link in (FIXED, MOVING)}                                    # m, each link's frame
    low = math.inf
    for target, ik in arm.pick_poses():
        if not ik.ok:
            raise ValueError(f"no IK for the pick at {np.round(target * 1000, 1)} mm: error {ik.error * 1000:.2f} mm, "
                             f"tilt {ik.tilt_deg:.1f} deg")
        frames = shared.link_transforms(ik.q)
        for link, pts in fingers.items():
            low = min(low, float((pts @ frames[link][2, :3]).min() + frames[link][2, 3]))
    return low * 1000 + P.WALK_HEIGHT


# --- masses (spec F5) ---

_MATERIAL = {"finray_fixed_jaw": "PETG", "finray_moving_jaw": "PETG", PLATE: "TPU"}
_LINK_JAW = {FIXED: "finray_fixed_jaw", MOVING: "finray_moving_jaw"}


def _density_kg_m3(mesh: str, solid) -> float:
    """The Fin-Ray part's printed density: cad.part's rule at P.PRINT_SETTINGS["finray"] in its material."""
    from cad.part import printed_density
    return printed_density(solid, _MATERIAL[mesh], "finray")


def part_masses_g() -> dict[str, float]:
    """Each Fin-Ray mesh's printed mass, g: its material (the jaws PETG, the plate TPU) at the designer's profile."""
    from cad import arm, so101
    return {m: _density_kg_m3(m, s := arm.mesh_solid(m)) * s.volume * 1e-6 for m in so101.FINRAY_MESHES}


def link_inertials() -> dict:
    """The gripper's two links' inertials from their parts (combine; link frame, SI): `gripper` the STS3215 (its mass
    spread through its STEP's solid), the Fixed Jaw and its plates (printed, at the designer's profile) and four bolts
    (P.M3X20_MASS_G, point masses at the plates' holes); `moving_jaw_so101_v1` the Moving Jaw, its plates and four
    bolts."""
    from cad import arm, so101
    from cad import params as P
    from cad.mass_report import combine, solid_inertial
    from hexapod.cad_props import Inertial
    solids, out = arm.link_solids(), {}
    if solids is None:
        raise RuntimeError(f"the SO-101 STEPs or the Fin-Ray STLs aren't here: {arm.FETCH}")
    links = {l.name: l for l in so101.links()}
    bolts = 0
    for link in (FIXED, MOVING):
        items = []
        for label, solid in solids[link]:
            mesh = arm.label_mesh(link, label)
            if mesh in _MATERIAL:
                items.append(solid_inertial(solid, _density_kg_m3(mesh, solid)))
            elif mesh == "sts3215_03a_v1":
                items.append(solid_inertial(solid, P.STS3215_MASS_G * 1e-3 / (solid.volume * 1e-9)))
            else:
                raise ValueError(f"{link}: no mass for the mesh {mesh!r} ({label})")
        jaw = _LINK_JAW[link]
        at = next(m for m in links[link].meshes if m.name == jaw)        # the jaw's pose in the link (m, quat)
        for pos, _ in plate_poses()[jaw]:                                 # a bolt at each of each plate's holes
            for h in _plate_hole_points(jaw):
                q = so101._qrot(at.quat, tuple((h + np.array(pos)) / 1000))
                items.append(Inertial(P.M3X20_MASS_G * 1e-3, tuple(float(a + b) for a, b in zip(at.pos, q)),
                                      (0.0,) * 6))
                bolts += 1
        out[link] = combine(items)
    if bolts != P.FINRAY_BOLTS:
        raise ValueError(f"the gripper links place {bolts} bolts; P.FINRAY_BOLTS is {P.FINRAY_BOLTS}")
    return out
