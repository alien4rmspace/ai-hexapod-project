"""Where the Fin-Ray gripper's four blade plates sit on its two jaws (spec F2 of the 2026-12-02 Fin-Ray design),
measured from the 3MF's meshes (cad.finray.triangles): `plate_poses`, the source of P.FINRAY_PLATE_POSES, which
tests/cad/test_finray.py re-measures whenever the file is here. The parts' printed masses (`part_masses_g`), and the
`crest_line` cad.twin_jaw measures the twin-jaw gripper with, are here too (the mesh geometry and the range's and
gaps' constants are cad.mesh_geom's); the arm carries the twin jaws, with these blades.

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
from scipy.sparse import coo_matrix
from scipy.sparse.csgraph import connected_components

from cad import finray
from cad.mesh_geom import _quat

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


# --- the crest line (spec F6) ---

CREST_SINE = 1e-3         # crest_line: consecutive hull edges whose normals differ by less than this (the sine) are one
                          # straight run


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


# --- masses (spec F5) ---

_MATERIAL = {"finray_fixed_jaw": "PETG", "finray_moving_jaw": "PETG", PLATE: "TPU"}


def _density_kg_m3(mesh: str, solid) -> float:
    """The Fin-Ray part's printed density: cad.part's rule at P.PRINT_SETTINGS["finray"] in its material."""
    from cad.part import printed_density
    return printed_density(solid, _MATERIAL[mesh], "finray")


def part_masses_g() -> dict[str, float]:
    """Each Fin-Ray mesh's printed mass, g: its material (the jaws PETG, the plate TPU) at the designer's profile."""
    from cad import arm, so101
    return {m: _density_kg_m3(m, s := arm.mesh_solid(m)) * s.volume * 1e-6 for m in so101.FINRAY_MESHES}
