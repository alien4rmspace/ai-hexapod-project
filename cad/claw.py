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
  mirror plane at P.CLAW_MEET_AT_DEG, inside P.CLAW_MEET_DEG (K4) and off the range's 0.1 deg grid, so the claws meet
  there corner to corner and nothing of them nearer the hinge reaches the plane first.
- The back: the stock back stretched along its length about the roof (P.CLAW_MOUNT["roof"]) so the stock tip lands at
  T's depth (`_stretch`); it runs from the stretched stock tip up to the root's back shoulder.
- The gripping face (the 2026-12-06 ruling: as near parallel at the 40 mm hold as the jaw allows): the crest line from
  T up, tangent to the front bore's ring (`_ring`: P.CLAW_WALL round the P.CLAW_CLEAR_R bore on the front screw line),
  so it leans toward the hinge as far as that wall lets it, up to its top Q (`_face_top`). Grooves cut it into ridges
  across it (along z): crests 2 lines wide (RIDGE_CREST) every P.CLAW_RIDGE_PITCH, P.CLAW_RIDGE_H deep, 45 deg flanks,
  from T up to the carrier's -y face; the top crest runs on, plain, to Q. Every crest lies on the crest line.
  `grow_mm` measures how far it stands proud of the stock face where it meets the root (P.CLAW_GROW).
- The root: the block that seats in the jaw's slot (P.CLAW_MOUNT), as wide in x as the carrier on its back
  (`_root_extent`: the screw lines, P.CLAW_CLEAR_R and MIN_WALL round them), from the roof down to the carrier's -y
  face, then a 45 deg shoulder in to the stretched back. Its front, from Q up to the roof, runs along the mirror
  plane's direction at the 40 mm hold, tangent to the same ring: at the hold it lies on the line the face's top stands
  on, so nothing of the claw stands nearer the item than its face.

The inside (`_cells`): the outline less P.CLAW_WALL all round, the face side P.CLAW_RIDGE_H + P.CLAW_WALL behind the
crest line (behind the grooves' floors), and below the root block (P.CLAW_WALL past the carrier's -y face), split by
P.CLAW_RIBS ribs of P.CLAW_RIB_T at P.CLAW_RIB_DEG from mesh x, evenly spaced down the cavity. The cells run through the
claw along z, so the gripping wall and the back wall join at the tip and the ribs join them, as a Fin-Ray's. The two
screw bores run along z through the root on P.CLAW_MOUNT["lines"].

The measures (spec K3, K4; plan P3): the claw's points come from its tessellation (`points`, mesh_geom._mesh_of, 0.05
mm), not its B-rep vertices. `margin_mm` is how far jaw A's claw stands on its side of the mirror plane, `meet_deg`
the angle the claws meet at (bisected; cad.twin_jaw.closing_bound_deg returns it), `tip_z_mm` its lowest z
in the gripper frame at gripper 0, `lever_mm` its reach from the hinge and `tip_point` the point that reaches farthest.
`hold_deg` is the gripper angle that holds the 40 mm item (P.ARM_ITEM_SIZE[1]) on the crests and `hold_face_deg` the
faces' angle to the mirror plane there (P.CLAW_HOLD_FACE_DEG).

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
SHOULDER_DEG = 45.0        # the root's back shoulder, from the carrier's -y face in to the stretched back, from mesh y
RIDGE_CREST = 2 * P.PRINT_LINE_W  # mm: each ridge's crest along the face, two extrusion lines, so it prints solid
RIDGE_FLANK_DEG = 45.0     # the grooves' flanks, from the face's normal
HOLD_HALF = P.ARM_ITEM_SIZE[1] / 2  # mm: at the 40 mm hold the item, ARM_ITEM_SIZE[1] across the closing, centred on
                           # the mirror plane, keeps each face this far from it
HOLD_START_DEG = 20.0      # deg: _face_top's first guess at the hold angle (any between 0 and 90 settles)
HOLD_TOL_RAD = 1e-12       # _face_top and _hold_rad stop this close (not a part dimension)
HOLD_ITERATIONS = 100      # _face_top gives up after this many rounds (it settles in under ten)
HOLD_SEARCH_DEG = (0.0, 60.0)  # deg: hold_deg looks between (the face's crests nearer the plane than HOLD_HALF at the
                           # first, all farther at the second)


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
    """T, (x, y): the point P.CLAW_LEVER_TARGET from the hinge on the mirror plane at P.CLAW_MEET_AT_DEG (inside
    P.CLAW_MEET_DEG, off the 0.1 deg grid of cad.twin_jaw.gripper_range_deg), below the hinge: the foot of the plane's
    normal from the hinge, then along the plane."""
    d = math.radians(P.CLAW_MEET_AT_DEG)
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


def _ring() -> tuple[np.ndarray, float]:
    """(centre, radius): the front bore's ring, the screw line nearest the face (P.CLAW_MOUNT["lines"]' least x) with
    P.CLAW_WALL of TPU round its P.CLAW_CLEAR_R bore. The claw's front keeps outside it."""
    centre = np.array(min(P.CLAW_MOUNT["lines"]), dtype=float)
    return centre, P.CLAW_CLEAR_R + P.CLAW_WALL


def _face_dir() -> np.ndarray:
    """The crest line's direction from T up: the tangent from T to the front bore's ring, the ring on its +x side (it
    leans toward the hinge as far as the root's wall round that bore lets it)."""
    centre, radius = _ring()
    to = centre - _tip_corner()
    a = math.asin(radius / np.linalg.norm(to))                    # turned toward -x by the tangent's half-angle
    u = to / np.linalg.norm(to)
    return np.array([u[0] * math.cos(a) - u[1] * math.sin(a), u[0] * math.sin(a) + u[1] * math.cos(a)])


def _hold_rad(q) -> float:
    """rad: the gripper angle at which mesh point q stands HOLD_HALF from the mirror plane (the plane's line in the
    module docstring), opening from 0: bisection to HOLD_TOL_RAD over 0 to pi/2."""
    lo, hi = 0.0, math.pi / 2
    margin = lambda d: P.TWIN_PITCH_R + math.cos(d) * q[0] - math.sin(d) * q[1] - HOLD_HALF
    if not margin(lo) < 0 <= margin(hi):
        raise ValueError(f"the point {tuple(np.round(q, 3))} is not under {HOLD_HALF} mm from the mirror plane at 0 deg "
                         f"and over it at 90")
    while hi - lo > HOLD_TOL_RAD:
        mid = (lo + hi) / 2
        lo, hi = (mid, hi) if margin(mid) < 0 else (lo, mid)
    return (lo + hi) / 2


@functools.cache
def _face_top() -> tuple[np.ndarray, float]:
    """(Q, the hold angle in rad): the face's top and the gripper angle at which it stands HOLD_HALF from the mirror
    plane. Above Q the root's front runs along the mirror plane's direction at that angle (the 20 mm line), tangent to
    the front bore's ring, so nothing of the claw stands nearer the item than the face's top at the hold. Q is where
    the crest line meets that line, and the hold angle is Q's: found by iterating the pair to HOLD_TOL_RAD."""
    centre, radius = _ring()
    t, d = _tip_corner(), _face_dir()
    hold = math.radians(HOLD_START_DEG)
    for _ in range(HOLD_ITERATIONS):
        along = np.array([math.sin(hold), math.cos(hold)])
        q = t + _cross(t, d, centre + radius * np.array([-math.cos(hold), math.sin(hold)]), along)[0] * d
        new = _hold_rad(q)
        if abs(new - hold) <= HOLD_TOL_RAD:
            return q, new
        hold = new
    raise ValueError(f"the face's top and its hold angle did not settle in {HOLD_ITERATIONS} rounds")


def _face_line() -> tuple[np.ndarray, np.ndarray]:
    """(Q, T): the gripping face's crest line, from its top down to the tip corner."""
    return _face_top()[0], _tip_corner()


def grow_mm() -> float:
    """mm: how far the gripping face's crest line stands proud of the stock face (CLAW_STOCK_OUTLINE's front at its
    first station, x -8.3) toward -x, where the face meets the root: at the carrier's -y face (y -30.2)."""
    t, d = _tip_corner(), _face_dir()
    _, least = _root_extent()
    return float(_stock()[0][0] - (t[0] + (least - t[1]) * d[0] / d[1]))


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
    """The outline without the grooves (n, 2), counter-clockwise from the root's back top corner: across the roof to
    the root's front, down it (along the 20 mm line at the hold) to Q, down the face to T, along the tip, up the back."""
    half, least = _root_extent()
    roof = P.CLAW_MOUNT["roof"]
    q, hold = _face_top()
    t = _tip_corner()
    front = q + (roof - q[1]) * np.array([math.tan(hold), 1.0])
    return np.array([(half, roof), front, q, t, *_back()[::-1], (half, least)])


def _face_frame() -> tuple[np.ndarray, np.ndarray, np.ndarray, float]:
    """(T, d, n, length): the crest line's foot at T, its direction up to Q, its normal into the claw, its length."""
    q, t = _face_line()
    d = (q - t) / np.linalg.norm(q - t)
    n = np.array([d[1], -d[0]])
    if n[0] <= 0:
        raise ValueError("the gripping face's normal into the claw points toward the mirror plane")
    return t, d, n, float(np.linalg.norm(q - t))


def _crests() -> list[tuple[float, float]]:
    """The crests' spans along the crest line from T, (u0, u1) mm: RIDGE_CREST every P.CLAW_RIDGE_PITCH from T, up to
    where the face meets the root (the carrier's -y face); the top one runs on, plain, to Q."""
    t, d, _, length = _face_frame()
    _, least = _root_extent()
    p, c = P.CLAW_RIDGE_PITCH, RIDGE_CREST
    n = math.floor(((least - t[1]) / d[1] - c) / p)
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
    face = []                                            # down the face, Q to T: each groove's top, floor, bottom
    for u0, u1 in reversed(_grooves()):
        face += [t + u1 * d, t + (u1 - run) * d + h * n, t + (u0 + run) * d + h * n, t + u0 * d]
    at_t = int(np.flatnonzero((plain == t).all(axis=1))[0])
    pts = np.vstack([plain[:at_t], face, plain[at_t:]])
    pts.setflags(write=False)
    return pts


def outline() -> np.ndarray:
    """The claw's outline, a closed polygon (n, 2) mm in jaw A's mesh x-y plane (the last point joins the first),
    counter-clockwise from the root's back top corner: across the roof, down the root's front to Q, down the ridged
    face to T, along the tip to the stretched stock tip, up the stretched stock back to the back shoulder and back to
    the roof."""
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
    cad.twin_jaw.CLOSE_SEARCH_DEG's two ends (past the plane at the first, short of it at the second); ValueError
    unless they straddle it. cad.twin_jaw.closing_bound_deg returns it."""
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


def _crests_placed(deg: float) -> np.ndarray:
    """Jaw A's crest_points in the gripper frame at gripper angle deg (cad.twin_jaw.mesh_frames)."""
    from cad import twin_jaw
    t = twin_jaw.mesh_frames(deg)[twin_jaw.JAWS[0]]
    return crest_points() @ t[:3, :3].T + t[:3, 3]


def _crest_margin(deg: float) -> float:
    """mm: how far jaw A's crests stand from the mirror plane at gripper angle deg, at their nearest."""
    from cad import twin_jaw
    return float(_crests_placed(deg)[:, 0].min()) - twin_jaw.mirror_x()


def hold_deg() -> float:
    """deg: the gripper angle that holds the 40 mm item (spec K1; P.ARM_ITEM_SIZE[1] across the closing, centred on
    the mirror plane): where the faces' crests (crest_points, placed by cad.twin_jaw.mesh_frames) first stand
    HOLD_HALF from the plane at their nearest, opening from closed. Found by bisection to cad.twin_jaw.CLOSE_TOL_DEG
    between HOLD_SEARCH_DEG's two ends; ValueError unless they straddle it."""
    from cad import twin_jaw
    lo, hi = HOLD_SEARCH_DEG
    if not _crest_margin(lo) < HOLD_HALF <= _crest_margin(hi):
        raise ValueError(f"the crests do not reach {HOLD_HALF} mm from the mirror plane between {lo:g} and {hi:g} deg: "
                         f"{_crest_margin(lo):.3f} and {_crest_margin(hi):.3f} mm")
    while hi - lo > twin_jaw.CLOSE_TOL_DEG:
        mid = (lo + hi) / 2
        lo, hi = (mid, hi) if _crest_margin(mid) < HOLD_HALF else (lo, mid)
    return (lo + hi) / 2


def hold_face_deg() -> float:
    """deg: each gripping face's angle to the mirror plane at the 40 mm hold, the angle between the crests' plane
    (crest_points, its normal their least singular vector) and the mirror plane (gripper x normal) at hold_deg. The
    hold angle's source: hold_deg, the gripper angle at which the crests' nearest point stands ARM_ITEM_SIZE[1] / 2
    (HOLD_HALF, spec K1's 40 mm item) from the mirror plane. 0 would be faces parallel to each other on the item."""
    pts = _crests_placed(hold_deg())
    normal = np.linalg.svd(pts - pts.mean(axis=0))[2][-1]
    return math.degrees(math.acos(min(1.0, abs(float(normal[0])))))
