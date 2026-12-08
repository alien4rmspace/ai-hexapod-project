"""General triangle-mesh geometry and the gripper range's and gaps' rules, moved unchanged from cad.finray_fit (K8):
the closed and open ends' constants (`RANGE_STEP_DEG`, `OPEN_DEG`, `SEARCH_DEG`), the horn seat and the slab and
pick-depth steps, a solid's tessellation (`_mesh_of`), the exact distance between triangle meshes (`mesh_distance`),
a slab clip (`_clip_z`) and a rotated bounding box (`_box`, with `_quat`). Units: mm; quaternions are MuJoCo's
(w, x, y, z).
"""
from __future__ import annotations

import math

import numpy as np
from build123d import Location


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


# --- the range's and the gaps' rules (spec F3, F8; cad.twin_jaw measures the twin jaws by them) and mesh geometry ---

RANGE_STEP_DEG = 0.1      # the closed end is found, and rounded up into the clear side, to this
OPEN_DEG = 100.0          # the open end, unless the moving jaw meets the gripper link's solids before it
HORN_SEAT_MM = 11.0       # the moving jaw's facets nearer than this to the hinge axis sit on the STS3215's horn
SLAB_HALF_MM = 1.0        # jaw_gaps_mm measures within this of the depth, either side, along the approach axis
SEARCH_DEG = (-30.0, 30.0)    # the closed end is looked for between: touching at the first, clear at the second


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


PICK_DEPTH_STEP_MM = 1.0   # cad.twin_jaw.pick_open_deg samples the fingers' gap this often along the approach axis (not
                           # a part dimension)


# --- the collision boxes (spec F6) ---

BOX_STEP_MM = 0.1         # a box's centre is rounded to this, its half sizes up to the multiple that still covers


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
