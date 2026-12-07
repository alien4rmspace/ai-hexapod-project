"""2-D outlines shared by the parts' windows (the femur's truss web and frames, the tibia shank's lattice): convex
polygons as lists of (h, v) points in a wall's own plane, clipped, inset and rounded into window faces."""
from __future__ import annotations

import math

from build123d import Edge, Face, Polygon, Sketch, Vector, Wire, fillet

from cad import params as P

TINY = 1e-3   # mm: outline points closer than this are one, turns smaller than this straight (not a part dimension)


def clip(poly: list[tuple[float, float]], n: tuple[float, float], k: float,
         straighten: bool = True) -> list[tuple[float, float]]:
    """The convex polygon's part where n . p <= k (a Sutherland-Hodgman pass), without repeated points and (straighten)
    without collinear ones: a polyline standing for a curve keeps its points with straighten False."""
    out = []
    for a, b in zip(poly, poly[1:] + poly[:1]):
        da, db = n[0] * a[0] + n[1] * a[1] - k, n[0] * b[0] + n[1] * b[1] - k
        if da <= 0:
            out.append(a)
        if da * db < 0:
            t = da / (da - db)
            out.append((a[0] + t * (b[0] - a[0]), a[1] + t * (b[1] - a[1])))
    out = [q for i, q in enumerate(out) if math.dist(q, out[i - 1]) > TINY]
    if not straighten:
        return out
    return [q for a, q, b in zip(out[-1:] + out[:-1], out, out[1:] + out[:1])
            if abs((q[0] - a[0]) * (b[1] - q[1]) - (q[1] - a[1]) * (b[0] - q[0])) > TINY]


def area(poly: list[tuple[float, float]]) -> float:
    return sum(a[0] * b[1] - b[0] * a[1] for a, b in zip(poly, poly[1:] + poly[:1])) / 2


def centroid(poly: list[tuple[float, float]]) -> tuple[float, float]:
    k = 6 * area(poly)
    return tuple(sum((a[i] + b[i]) * (a[0] * b[1] - b[0] * a[1]) for a, b in zip(poly, poly[1:] + poly[:1])) / k
                 for i in (0, 1))


def sharpen(pts: list[tuple[float, float]], short: float) -> list[tuple[float, float]]:
    """The convex outline with each edge shorter than `short` taken back to the corner its neighbours meet at (where
    two members' edges clip a window's corner by a sliver; the fillet takes that corner off anyway)."""
    pts = list(pts)
    while len(pts) > 3:
        n = len(pts)
        i = next((i for i in range(n) if math.dist(pts[i], pts[(i + 1) % n]) < short), None)
        if i is None:
            break
        (a, b), (c, d) = (pts[i - 1], pts[i]), (pts[(i + 1) % n], pts[(i + 2) % n])
        den = (b[0] - a[0]) * (d[1] - c[1]) - (b[1] - a[1]) * (d[0] - c[0])
        t = ((c[0] - a[0]) * (d[1] - c[1]) - (c[1] - a[1]) * (d[0] - c[0])) / den
        corner = (a[0] + t * (b[0] - a[0]), a[1] + t * (b[1] - a[1]))
        pts = [corner if k == i else q for k, q in enumerate(pts) if k != (i + 1) % n]
    return pts


def window(pts: list[tuple[float, float]], r: float, up: float | None = None,
           arcs: dict[int, tuple[float, float]] | None = None) -> Sketch:
    """A window's face in its wall's own (h, v): the convex outline with inside fillets of radius r, or at a corner the
    largest its edges take.
    - up (+1 or -1): print-up's sign along v. A fillet whose arc would face print-up past PRINT_OVERHANG_DEG stops
      where it reaches it and runs on along its tangents to a point (a teardrop's), or to the outline's own edge (a
      flat bridge). None: the wall lies flat in the print, so every fillet stays whole.
    - arcs: {i: mid} makes edge i (pts[i] to pts[i + 1]) the circular arc through mid, for a wall's curved edge. Such
      an outline comes counter-clockwise and already sharpened; at an arc's ends its fillets are fitted to the arc's
      tangent (and to its chord's length)."""
    lim = math.radians(P.PRINT_OVERHANG_DEG)
    if not arcs:
        pts = sharpen(pts, r / 10)
        pts = pts if area(pts) > 0 else pts[::-1]
    elif area(pts) <= 0:
        raise ValueError("an outline with arcs must come counter-clockwise")
    n, halves = len(pts), []
    for i, (a, v, b) in enumerate(zip(pts[-1:] + pts[:-1], pts, pts[1:] + pts[:1])):
        e1, e2 = (unit(a[0] - v[0], a[1] - v[1]), unit(b[0] - v[0], b[1] - v[1]))
        if arcs:
            e1 = tangent(v, arcs[(i - 1) % n], a) if (i - 1) % n in arcs else e1
            e2 = tangent(v, arcs[i], b) if i in arcs else e2
        halves.append(math.acos(max(-1.0, min(1.0, e1[0] * e2[0] + e1[1] * e2[1]))) / 2)
    cot = [1 / math.tan(h) for h in halves]                  # a fillet's tangent length per mm of its radius
    fits = [math.dist(pts[i], pts[(i + 1) % n]) / (cot[i] + cot[(i + 1) % n]) * (1 - TINY) for i in range(n)]
    radii = [min(r, fits[i - 1], fits[i]) for i in range(n)]
    if arcs:
        ends = [(Vector(*pts[i]), Vector(*pts[(i + 1) % n])) for i in range(n)]
        sharp = Sketch(Face(Wire([Edge.make_three_point_arc(a, Vector(*arcs[i]), b) if i in arcs
                                  else Edge.make_line(a, b) for i, (a, b) in enumerate(ends)])).wrapped)
    else:
        sharp = Polygon(*pts, align=None)
    out = sharp
    for v, rad in zip(pts, radii):
        at = Vector(v[0], v[1], 0)
        out = fillet(min(out.vertices(), key=lambda q: (Vector(q.X, q.Y, q.Z) - at).length), radius=rad)
    if up is None:
        return out.clean()
    for a, v, b, half, rad in zip(pts[-1:] + pts[:-1], pts, pts[1:] + pts[:1], halves, radii):
        e1, e2 = (unit(a[0] - v[0], a[1] - v[1]), unit(b[0] - v[0], b[1] - v[1]))
        bis = unit(e1[0] + e2[0], e1[1] + e2[1])
        c = (v[0] + bis[0] * rad / math.sin(half), v[1] + bis[1] * rad / math.sin(half))
        # the arc runs from square to one edge to square to the other through -bis; its most print-up direction
        ends = [(v[0] + e[0] * rad / math.tan(half) - c[0], v[1] + e[1] * rad / math.tan(half) - c[1])
                for e in (e1, e2)]
        most = 1.0 if -bis[1] * up >= math.sin(half) else max(d[1] * up / rad for d in ends)
        if most <= math.sin(lim) + TINY:
            continue
        side = math.pi / 2 - lim                                   # arc points where the overhang reaches lim
        q = [(c[0] + rad * s * math.sin(side), c[1] + rad * up * math.cos(side)) for s in (-1.0, 1.0)]
        tip = (c[0], c[1] + up * rad / math.sin(lim))
        out = out + (Polygon(c, q[0], tip, q[1], align=None) & sharp)
    return out.clean()


def tangent(v: tuple[float, float], mid: tuple[float, float], b: tuple[float, float]) -> tuple[float, float]:
    """The unit direction leaving v along the circular arc through mid to b: square to the radius at v."""
    (px, py), (qx, qy) = (mid[0] - v[0], mid[1] - v[1]), (b[0] - v[0], b[1] - v[1])
    d = 2 * (px * qy - py * qx)
    if abs(d) < TINY * TINY:
        return unit(qx, qy)                                   # a straight run
    p2, q2 = px * px + py * py, qx * qx + qy * qy
    cx, cy = (p2 * qy - q2 * py) / d, (q2 * px - p2 * qx) / d   # the centre, from v
    t = unit(-cy, cx)
    return t if t[0] * px + t[1] * py > 0 else (-t[0], -t[1])


def unit(x: float, z: float) -> tuple[float, float]:
    n = math.hypot(x, z)
    return x / n, z / n


def inset(poly: list[tuple[float, float]], d: float) -> list[tuple[float, float]]:
    """The counter-clockwise polygon with every edge moved in by d, its corners mitred (where neighbouring edges'
    moved lines meet)."""
    out = []
    for a, v, b in zip(poly[-1:] + poly[:-1], poly, poly[1:] + poly[:1]):
        (n1x, n1z), (n2x, n2z) = ((-u[1], u[0]) for u in (unit(v[0] - a[0], v[1] - a[1]),
                                                          unit(b[0] - v[0], b[1] - v[1])))    # inward normals
        k1, k2 = n1x * v[0] + n1z * v[1] + d, n2x * v[0] + n2z * v[1] + d
        den = n1x * n2z - n1z * n2x
        out.append(((k1 * n2z - k2 * n1z) / den, (n1x * k2 - n2x * k1) / den))
    return out
