"""The claw gripper's TPU claw (the 2026-12-06 claw design, spec K1, K3, K4): one claw per twin jaw in place of its two
Fin-Ray blades, in the style of Seeed's SO-ARM101 Pro flexible gripper. This module draws its profile from the params
and measures the part (cad.parts.gripper_claw) as built.

Frames: jaw A's mesh frame (cad.twin_jaw.mesh_frames), the stock moving jaw's: its z axis is the hinge, -y runs toward
the tip, and at gripper angle deg the mirror plane is the line cos(deg) x - sin(deg) y = -P.TWIN_PITCH_R (the plane
lies TWIN_PITCH_R from the hinge, toward mesh -x at gripper 0; a negative angle closes the jaws). mm, deg.

The outline (spec K1; `outline`, `crest_points`):
- The stock finger's side outline (`stock_finger_outline`, read once from Moving_Jaw_SO101.step into
  P.CLAW_STOCK_OUTLINE): its front and back at STOCK_STATIONS_Y, square to its length, and its tip between them.
- The tip corner T (`_tip_corner`), the claw's inner lower corner: P.CLAW_LEVER_TARGET from the hinge (K3) and on the
  mirror plane at the middle of P.CLAW_MEET_DEG (K4), so the claws meet there corner to corner and nothing of them nearer
  the hinge reaches the plane first.
- The back: the stock back stretched along its length about the roof (P.CLAW_MOUNT["roof"]) so the stock tip lands at
  T's depth (`_stretch`); it runs from the stretched stock tip up to the root's back shoulder.
- The gripping face: the crest line from R, the face's top, P.CLAW_GROW proud of the stock face (its front at the first
  station) where it meets the root's front shoulder, down to T. Grooves cut it into ridges across it (along z): crests
  2 lines wide (RIDGE_CREST) every P.CLAW_RIDGE_PITCH, P.CLAW_RIDGE_H deep, 45 deg flanks, from T up; the top crest
  runs on to R. Every crest lies on the crest line.
- The root: the block that seats in the jaw's slot (P.CLAW_MOUNT), as wide in x as the carrier (`_root_extent`: the
  screw lines, P.CLAW_CLEAR_R and MIN_WALL round them), from the roof down to the carrier's -y face, then a 45 deg
  shoulder each side out (front, to R) or in (back, to the stretched back).

The inside (`_cells`): the outline less P.CLAW_WALL all round, the face side P.CLAW_RIDGE_H + P.CLAW_WALL behind the
crest line (behind the grooves' floors), and below the root block (P.CLAW_WALL past the carrier's -y face), split by
P.CLAW_RIBS ribs of P.CLAW_RIB_T at P.CLAW_RIB_DEG from mesh x, evenly spaced down the cavity. The cells run through the
claw along z, so the gripping wall and the back wall join at the tip and the ribs join them, as a Fin-Ray's. The two
screw bores run along z through the root on P.CLAW_MOUNT["lines"].

The measures (spec K3, K4; plan P3): the claw's points come from its tessellation (`points`, mesh_geom._mesh_of, 0.05
mm), not its B-rep vertices. `margin_mm` is how far jaw A's claw stands on its side of the mirror plane, `meet_deg`
the angle the claws meet at (bisected as cad.twin_jaw.closing_bound_deg bisects the blades'), `tip_z_mm` its lowest z
in the gripper frame at gripper 0, `lever_mm` its reach from the hinge and `tip_point` the point that reaches farthest.

cad.parts.gripper_claw and cad.twin_jaw are imported inside the functions that use them: the part imports this module,
and the twin jaws read its measures. The claw's drawing reads params only (never the STEP); `stock_finger_outline`
alone reads the STEP, to re-measure P.CLAW_STOCK_OUTLINE.
"""
from __future__ import annotations

import functools
import math

import numpy as np

from cad import params as P

STOCK_STATIONS_Y = (-30.0, -40.0, -50.0, -60.0, -70.0, -80.0)  # mm, mesh y: stock_finger_outline's sections square to
                           # the finger's length, every 10 mm from below the stock bridge (y -15 to -22) to above its tip
TIP_EDGE_TOL = 1e-3        # mm: the stock finger's edges within this of its least y make its tip edge
FAR = 100.0                # mm: past anything of the claw or the stock finger, for the cutting boxes and half-planes
SHOULDER_DEG = 45.0        # the root's two shoulders, from the carrier's -y face out to R and in to the back, from mesh y
RIDGE_CREST = 2 * P.PRINT_LINE_W  # mm: each ridge's crest along the face, two extrusion lines, so it prints solid
RIDGE_FLANK_DEG = 45.0     # the grooves' flanks, from the face's normal


# --- the stock finger, measured once (spec K1) ---

def stock_finger_outline() -> tuple[tuple[float, float], ...]:
    """The stock SO-101 moving jaw's finger (Moving_Jaw_SO101.step below P.TWIN_HUB_CUT_Y) seen along the hinge, as
    (x, y) mm in its mesh frame: its front (least x) at each of STOCK_STATIONS_Y top to bottom, its tip, then its back
    (most x) at each station bottom to top, a closed polygon (the last point joins the first). Each station's x is the
    extent of the finger's section by the plane y = station (all z, so the stock jaw's 1.5 mm slots across its
    mid-plane don't break it); the tip is the middle of the finger's lowest edge (within TIP_EDGE_TOL of its least y,
    the line across the tip at z 0). The only reader of the STEP here: P.CLAW_STOCK_OUTLINE records it."""
    from build123d import Face, Plane

    from cad import arm, twin_jaw
    stock = arm.step_solid(twin_jaw.MOVING_MESH)
    finger = stock & twin_jaw.box(-FAR, FAR, -FAR, P.TWIN_HUB_CUT_Y, -FAR, FAR)
    front, back = [], []
    for y in STOCK_STATIONS_Y:
        bb = (finger & Face.make_rect(2 * FAR, 2 * FAR, Plane.XZ.offset(-y))).bounding_box()   # Plane.XZ's z is -y
        front.append((bb.min.X, y))
        back.append((bb.max.X, y))
    least = finger.bounding_box().min.Y
    edges = [e for e in finger.edges() if e.bounding_box().max.Y <= least + TIP_EDGE_TOL]
    if not edges:
        raise ValueError(f"the stock finger has no edge within {TIP_EDGE_TOL} mm of its least y ({least:.3f})")
    tip = np.mean([(e.center().X, e.center().Y) for e in edges], axis=0)
    return tuple((float(x), float(y)) for x, y in front + [tuple(tip)] + back[::-1])


def _stock() -> tuple[tuple[float, float], tuple[float, float], list[tuple[float, float]]]:
    """P.CLAW_STOCK_OUTLINE split: (the front at the first station, the tip, the back stations top to bottom)."""
    pts = P.CLAW_STOCK_OUTLINE
    n = len(STOCK_STATIONS_Y)
    if len(pts) != 2 * n + 1:
        raise ValueError(f"CLAW_STOCK_OUTLINE has {len(pts)} points, not {2 * n + 1} (front, tip, back)")
    return pts[0], pts[n], list(pts[n + 1:])[::-1]


# --- the outline (spec K1, K3, K4) ---

def _root_extent() -> tuple[float, float]:
    """(half-width in x, least y), mm: the root block, as the jaw's carrier round it, P.CLAW_CLEAR_R and MIN_WALL past
    the screw lines (P.CLAW_MOUNT["lines"]) across x and below them: (10.7, -30.2)."""
    lines = P.CLAW_MOUNT["lines"]
    return (max(abs(x) for x, _ in lines) + P.CLAW_CLEAR_R + P.MIN_WALL,
            min(y for _, y in lines) - P.CLAW_CLEAR_R - P.MIN_WALL)


def _tip_corner() -> np.ndarray:
    """T, (x, y): the point P.CLAW_LEVER_TARGET from the hinge on the mirror plane at the middle of P.CLAW_MEET_DEG,
    below the hinge: the foot of the plane's normal from the hinge, then along the plane."""
    d = math.radians(sum(P.CLAW_MEET_DEG) / 2)
    normal, along = np.array([math.cos(d), -math.sin(d)]), np.array([math.sin(d), math.cos(d)])
    return -P.TWIN_PITCH_R * normal - math.sqrt(P.CLAW_LEVER_TARGET ** 2 - P.TWIN_PITCH_R ** 2) * along


def _stretch() -> float:
    """The stock outline's stretch along its length (mesh y) about the roof, which lands the stock tip at T's y."""
    roof = P.CLAW_MOUNT["roof"]
    return (_tip_corner()[1] - roof) / (_stock()[1][1] - roof)


def _stretched(p) -> np.ndarray:
    roof = P.CLAW_MOUNT["roof"]
    return np.array([p[0], roof + _stretch() * (p[1] - roof)])


def _cross(p, d, q, e) -> tuple[float, float]:
    """(s, t) with p + s d = q + t e (2D lines)."""
    s, t = np.linalg.solve(np.column_stack([d, -e]), np.asarray(q) - np.asarray(p))
    return float(s), float(t)


def _face_line() -> tuple[np.ndarray, np.ndarray]:
    """(R, T): the gripping face's crest line, from its top, where the front shoulder meets it, P.CLAW_GROW proud of
    the stock face, down to the tip corner."""
    half, least = _root_extent()
    x = _stock()[0][0] - P.CLAW_GROW
    return np.array([x, least - (-half - x) / math.tan(math.radians(SHOULDER_DEG))]), _tip_corner()


def _back() -> list[np.ndarray]:
    """The back from the root's back shoulder down: the shoulder's foot on the stretched stock back, then the
    stretched stations below it, then the stretched stock tip (at T's y)."""
    half, least = _root_extent()
    back = [_stretched(p) for p in _stock()[2]] + [_stretched(_stock()[1])]
    a = math.radians(SHOULDER_DEG)
    corner, down = np.array([half, least]), np.array([-math.sin(a), -math.cos(a)])
    for i in range(len(back) - 1):
        s, t = _cross(corner, down, back[i], back[i + 1] - back[i])
        if s > 0 and (i == 0 or t >= 0) and t <= 1:      # the first segment may run on up to meet it
            return [corner + s * down] + back[i + 1:]
    raise ValueError("the root's back shoulder misses the stretched stock back")


def _plain_outline() -> np.ndarray:
    """The outline without the grooves (n, 2), counter-clockwise from the root's back top corner."""
    half, least = _root_extent()
    roof = P.CLAW_MOUNT["roof"]
    r, t = _face_line()
    back = _back()
    return np.array([(half, roof), (-half, roof), (-half, least), r, t, *back[::-1], (half, least)])


def _face_frame() -> tuple[np.ndarray, np.ndarray, np.ndarray, float]:
    """(T, d, n, length): the crest line's foot at T, its direction up to R, its normal into the claw, its length."""
    r, t = _face_line()
    d = (r - t) / np.linalg.norm(r - t)
    n = np.array([d[1], -d[0]])
    if n[0] <= 0:
        raise ValueError("the gripping face's normal into the claw points toward the mirror plane")
    return t, d, n, float(np.linalg.norm(r - t))


def _crests() -> list[tuple[float, float]]:
    """The crests' spans along the crest line from T, (u0, u1) mm: RIDGE_CREST every P.CLAW_RIDGE_PITCH from T, the
    top one on to R."""
    *_, length = _face_frame()
    p, c = P.CLAW_RIDGE_PITCH, RIDGE_CREST
    n = math.floor((length - c) / p)
    return [(k * p, k * p + c) for k in range(n)] + [(n * p, length)]


def _grooves() -> list[tuple[float, float]]:
    """The grooves' openings along the crest line from T, (u0, u1) mm: between the crests."""
    crests = _crests()
    return [(a[1], b[0]) for a, b in zip(crests, crests[1:])]


@functools.cache
def _outline() -> np.ndarray:
    """outline's polygon (read-only)."""
    t, d, n, _ = _face_frame()
    h = P.CLAW_RIDGE_H
    run = h * math.tan(math.radians(RIDGE_FLANK_DEG))
    if any(u1 - u0 <= 2 * run for u0, u1 in _grooves()):
        raise ValueError(f"a groove's floor closes: pitch {P.CLAW_RIDGE_PITCH} too fine for ridges {h} high")
    plain = _plain_outline()
    face = []                                            # down the face, R to T: each groove's top, floor, bottom
    for u0, u1 in reversed(_grooves()):
        face += [t + u1 * d, t + (u1 - run) * d + h * n, t + (u0 + run) * d + h * n, t + u0 * d]
    pts = np.vstack([plain[:4], face, plain[4:]])
    pts.setflags(write=False)
    return pts


def outline() -> np.ndarray:
    """The claw's outline, a closed polygon (n, 2) mm in jaw A's mesh x-y plane (the last point joins the first),
    counter-clockwise from the root's back top corner: across the roof, down the root's front, out along its front
    shoulder to R, down the ridged face to T, along the tip to the stretched stock tip, up the stretched stock back to
    the back shoulder and back to the roof."""
    return _outline().copy()


def crest_points() -> np.ndarray:
    """The ridges' crests (k, 3) mm in jaw A's mesh frame: each crest's two ends along the crest line, at both of the
    claw's faces (z = +-P.CLAW_WIDTH / 2). They lie on one plane: the crest line's along z (plan P4)."""
    t, d, _, _ = _face_frame()
    w = P.CLAW_WIDTH / 2
    return np.array([(*(t + u * d), z) for span in _crests() for u in span for z in (-w, w)])


# --- the solid's profile (spec K1) ---

def _polygon(pts):
    from build123d import Polyline, make_face
    return make_face(Polyline(*map(tuple, pts), close=True))


def _half_plane(p, d, n):
    """The half-plane on n's side of the line through p along d (a FAR square)."""
    p, d, n = (np.asarray(v, dtype=float) for v in (p, d, n))
    return _polygon([p - FAR * d, p + FAR * d, p + FAR * d + 2 * FAR * n, p - FAR * d + 2 * FAR * n])


def _cavity():
    """The claw's inside before the ribs: the plain outline less P.CLAW_WALL all round (mitred), the face side
    P.CLAW_RIDGE_H + P.CLAW_WALL behind the crest line, and P.CLAW_WALL below the carrier's -y face (the root block's
    solid above)."""
    from build123d import Kind, offset
    t, d, n, _ = _face_frame()
    _, least = _root_extent()
    inner = offset(_polygon(_plain_outline()), -P.CLAW_WALL, kind=Kind.INTERSECTION)
    inner = inner & _half_plane(t + (P.CLAW_RIDGE_H + P.CLAW_WALL) * n, d, n)
    return inner & _half_plane((0.0, least - P.CLAW_WALL), (1.0, 0.0), (0.0, -1.0))


def _ribs():
    """P.CLAW_RIBS ribs of P.CLAW_RIB_T, each at P.CLAW_RIB_DEG from mesh x through the cavity's middle in x, evenly
    spaced down the cavity's height (n ribs, n + 1 cells)."""
    from build123d import Location, Rectangle
    bb = _cavity().bounding_box()
    cx, step = (bb.min.X + bb.max.X) / 2, (bb.max.Y - bb.min.Y) / (P.CLAW_RIBS + 1)
    return [Rectangle(2 * FAR, P.CLAW_RIB_T).moved(Location((cx, bb.max.Y - k * step, 0.0), (0, 0, P.CLAW_RIB_DEG)))
            for k in range(1, P.CLAW_RIBS + 1)]


def _cells():
    """The cells (faces): the cavity less the ribs."""
    from functools import reduce
    return reduce(lambda a, b: a - b, _ribs(), _cavity())


def profile():
    """The claw's profile, a build123d face (or faces) in jaw A's mesh x-y plane: the outline less its cells and the
    two screw bores (P.CLAW_CLEAR_R on P.CLAW_MOUNT["lines"])."""
    from build123d import Circle, Location
    bores = [Circle(P.CLAW_CLEAR_R).moved(Location((x, y, 0.0))) for x, y in P.CLAW_MOUNT["lines"]]
    shape = _polygon(_outline()) - _cells()
    for b in bores:
        shape = shape - b
    return shape


# --- the measures (spec K3, K4; plan P3) ---

@functools.cache
def _points() -> np.ndarray:
    """points' array (read-only)."""
    from cad.mesh_geom import _mesh_of
    from cad.parts import gripper_claw
    pts = np.unique(_mesh_of(gripper_claw.build().solid).reshape(-1, 3), axis=0)
    pts.setflags(write=False)
    return pts


def points() -> np.ndarray:
    """The claw's points (n, 3) mm in jaw A's mesh frame: its tessellation's vertices (cad.mesh_geom._mesh_of, 0.05
    mm), each once."""
    return _points().copy()


def _placed(deg: float) -> np.ndarray:
    """Jaw A's claw's points in the gripper frame at gripper angle deg (cad.twin_jaw.mesh_frames)."""
    from cad import twin_jaw
    t = twin_jaw.mesh_frames(deg)[twin_jaw.JAWS[0]]
    return _points() @ t[:3, :3].T + t[:3, 3]


def margin_mm(deg: float) -> float:
    """mm: how far jaw A's claw stands on its side of the mirror plane at gripper angle deg: its least gripper x less
    cad.twin_jaw.mirror_x(). Jaw B's is its mirror image, so the two meet where this is 0."""
    from cad import twin_jaw
    return float(_placed(deg)[:, 0].min()) - twin_jaw.mirror_x()


def meet_deg() -> float:
    """deg: the gripper angle at which jaw A's claw first reaches the mirror plane as the gripper closes, where jaw B's,
    its mirror image, meets it. Found by bisection to cad.twin_jaw.CLOSE_TOL_DEG between
    cad.twin_jaw.CLOSE_SEARCH_DEG's two ends (past the plane at the first, short of it at the second), as
    cad.twin_jaw.closing_bound_deg finds the blades'; ValueError unless they straddle it."""
    from cad import twin_jaw
    lo, hi = twin_jaw.CLOSE_SEARCH_DEG
    if not margin_mm(lo) < 0 <= margin_mm(hi):
        raise ValueError(f"jaw A's claw does not cross the mirror plane between {lo:g} and {hi:g} deg: margins "
                         f"{margin_mm(lo):.3f} and {margin_mm(hi):.3f} mm")
    while hi - lo > twin_jaw.CLOSE_TOL_DEG:
        mid = (lo + hi) / 2
        lo, hi = (mid, hi) if margin_mm(mid) < 0 else (lo, mid)
    return (lo + hi) / 2


def tip_z_mm() -> float:
    """mm: jaw A's claw's lowest z in the gripper frame at gripper 0 (jaw B's, its mirror image, is the same)."""
    return float(_placed(0.0)[:, 2].min())


def lever_mm() -> float:
    """mm: the claw's farthest point from the hinge (its mesh frame's z axis)."""
    return float(np.hypot(_points()[:, 0], _points()[:, 1]).max())


def tip_point() -> np.ndarray:
    """The claw's point farthest from the hinge, (x, y, 0) mm in jaw A's mesh frame: its z set to the claw's mid-width
    (the farthest edge runs along z, across the claw's width)."""
    p = _points()[int(np.argmax(np.hypot(_points()[:, 0], _points()[:, 1])))].copy()
    p[2] = 0.0
    return p
