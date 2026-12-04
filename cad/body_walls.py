"""The closed box's walls (spec 2026-12-02 §1-§2): MIN_WALL walls between the plates, laid out as data and built as one
solid in the body frame. They stand from the bottom plate's top face to the top plate's underside and are the top
plate's (cad.parts.body_top fuses them to its sheet and cuts their holes and nut slots); it prints on its top face with
the walls up.

- `rows()`: each BODY_WALLS footprint, and its mirror at -y where the entry says so: the segments the stiffness check's
  wall search may cut (Task 9c). `walls()`: the walls they make, a wall's collinear segments that meet end to end
  joined into one (W1 and W4 are listed split at the side boxes' bounds), so the uncut box is one solid, lattice row and
  shell-model line per wall, as it was before the split.
- `door()`: W3's full-height door. The XT60 pair passes it with the pack, and the fingers that unplug the pair reach up
  through it.
- `arches()`: an opening at a wall's foot wherever the wall's footprint meets a lead laid before the top plate (a body
  or deck lead) or a servo pad. It clears them by BODY_ARCH_CLEAR. The roof is flat over at most PRINT_TEARDROP_MIN_D
  and rises at PRINT_OVERHANG_DEG past that. z_top is body z (Ruling 15).
- `bolt_points()`, `bosses()`:
  - "foot": M3s up through the bottom plate at each wall's ends and junctions, at most BODY_WALL_BOLT_PITCH apart
    (BODY_WALL_FOOT_BOLTS), each into a foot boss. The boss is BODY_WALL_BOSS in plan and BODY_WALL_BOSS_H tall, with a
    shoulder above that tapers back to its walls at PRINT_OVERHANG_DEG (the foot is the walls' free end in print).
  - Each point carries the way its nut slot's channel runs (plan): across its wall on the boss's free side (Rulings 21,
    22), or along it where the boss is BODY_WALL_BOSS_MIN, the long way along the channel. That is at W3's two ends
    (Ruling 17: flush with W3's rear face, the channel along W3 and out of its end; the battery rail's front stop is
    behind them, and the middle legs' leads are 0.1 beside them. They were the W1/W3 corners until the wall search cut
    W1 at x -12..25, so they stand on W3 alone), at each W4's rear end (flush with it and the bay's edge, the channel
    out of the end: not beside W4, it cuts 1.0 into W4's footprint and leaves a 2.0 bay-side skin) and at W4's middle
    bolt.
  - "deck", "spare": the deck posts' M3s (W5 and W6, each column also bolted from below) and W4's spare bolts (approach
    B, over its foot bolts) come down into bosses BODY_WALL_BOSS_H deep under the top plate, a spare's boss and channel
    as its foot bolt's.
  - A cut segment (Task 9c) takes its foot bolts, but a bolt whose boss still stands on a wall left there stays (a
    junction's bolt is the other wall's too), and one that holds another part (`_holds`: a deck post's column, the arm
    pad, the fuse panel) stays as a post: a free-standing boss from the bottom plate's top face to the top plate, with
    its foot bolt, like the old spacer columns. W3's end bolts stand on BODY_MAIN_BOX_REAR_X; W4's rear-end bolt only
    where no foot bolt already bolts its rear end. W4's spare points follow its feet (BODY_SPARE_BOLTS, `spare_room`).
- `lattice_openings()`: a wall's lattice web (BODY_LATTICE_*, spec §2), a row of diamond openings at its mid-height, each
  BODY_LATTICE_KEEP clear of its ends, its junctions, its bosses (their shoulders and nut channels' way out included),
  its arches and W3's door, BODY_LATTICE_STRUT struts between them. None in a wall whose lattice flag is off.
- `solid()`: the walls with their door, arches and lattice openings cut, and their bosses. No holes or slots
  (cad.parts.body_top cuts them).
- `layout_problems()`: where the walls and their bosses go off the plates, come within SERVO_CLEAR of a coxa servo,
  meet a keep-out or a body solid (the plates aside), or meet the XT60's reach over the rail's travel.
"""
from __future__ import annotations

import functools
import math
from typing import NamedTuple

from build123d import Face, Part, Shape, Solid, Vector, Wire, extrude

from cad import body
from cad import params as P
from cad.leg import _overlap
from cad.parts.femur import _OVER, _box

_SAMPLES = 9       # points along each side of a foot boss sampled for its shoulder's reach (not a part dimension)
_AREA_TOL = 1e-6   # mm^2: a footprint off the plates' outline by no more than this is on it (not a part dimension)
_STEP = 0.1        # mm: the step along a wall at which the lattice tries an opening's centre (not a part dimension)
_CHANNEL_RUN = 10.0  # mm: a nut channel's way out on past its boss's face, kept free for the nut going in, as
                     # tests/cad/test_body.py checks it (not a part dimension)


def _rise(run: float) -> float:
    """How far a face sloping at PRINT_OVERHANG_DEG from vertical rises while it runs `run` across."""
    return run / math.tan(math.radians(P.PRINT_OVERHANG_DEG))


def _z() -> tuple[float, float]:
    """The walls' foot (the bottom plate's top face) and top (the top plate's underside)."""
    return body.bottom_z()[1], body.top_z()[0]


class Wall(NamedTuple):
    """A wall's footprint, body frame: x0..x1 by y0..y1, BODY_WALL_T across. lattice: its web is a lattice (else solid)."""
    name: str
    x0: float
    x1: float
    y0: float
    y1: float
    lattice: bool

    @property
    def along_x(self) -> bool:
        """Whether the wall runs along x."""
        return self.x1 - self.x0 >= self.y1 - self.y0

    @property
    def span(self) -> tuple[float, float]:
        """Its extent along its length (x for a wall along x)."""
        return (self.x0, self.x1) if self.along_x else (self.y0, self.y1)

    @property
    def line(self) -> float:
        """Its centre line's place across it (y for a wall along x)."""
        return (self.y0 + self.y1) / 2 if self.along_x else (self.x0 + self.x1) / 2


def rows() -> list[Wall]:
    """BODY_WALLS's segments, a mirrored one listed again at -y right after it."""
    out = []
    for name, x0, x1, y0, y1, mirrored, lattice in P.BODY_WALLS:
        out.append(Wall(name, x0, x1, y0, y1, lattice))
        if mirrored:
            out.append(Wall(name, x0, x1, -y1, -y0, lattice))
    return out


def _joins(a: Wall, b: Wall) -> bool:
    """Whether two segments are one wall: the same name and lattice, on the same line and faces, meeting end to end."""
    if (a.name, a.lattice) != (b.name, b.lattice):
        return False
    meet = lambda a0, a1, b0, b1: abs(a1 - b0) < 1e-9 or abs(b1 - a0) < 1e-9
    return (((a.y0, a.y1) == (b.y0, b.y1) and meet(a.x0, a.x1, b.x0, b.x1))
            or ((a.x0, a.x1) == (b.x0, b.x1) and meet(a.y0, a.y1, b.y0, b.y1)))


def walls() -> list[Wall]:
    """The walls: rows() with a wall's collinear segments that meet end to end joined into one, each in the place of
    its first segment."""
    out: list[Wall] = []
    for r in rows():
        out.append(r)
        joined = True
        while joined:
            joined = False
            for i, j in ((i, j) for i in range(len(out)) for j in range(i + 1, len(out))):
                if _joins(out[i], out[j]):
                    a, b = out[i], out.pop(j)
                    out[i] = a._replace(x0=min(a.x0, b.x0), x1=max(a.x1, b.x1), y0=min(a.y0, b.y0),
                                        y1=max(a.y1, b.y1))
                    joined = True
                    break
    return out


def door() -> tuple[float, float]:
    """W3's door (y0, y1), full height: the XT60 pair's width and XT60_FINGER either side of it, on its line."""
    half = P.VENDOR["xt60"].size[1] / 2 + P.XT60_FINGER
    return P.XT60_Y - half, P.XT60_Y + half


# --- arches ---

class Arch(NamedTuple):
    """An opening at a wall's foot: s0..s1 along the wall (body x for a wall along x, else y), up to z_top (body z)."""
    wall: str
    s0: float
    s1: float
    z_top: float


@functools.cache
def _arch_obstacles() -> tuple[Shape, ...]:
    """What a wall may pass over only by an arch: the leads laid before the top plate goes on (each hip's body lead
    and its run on to the deck) and the servo pads (placed as cad.body.body_parts places them: the body's solids hold
    the top plate, which holds the walls)."""
    from cad.parts import body_servo_pad
    leads = [k.shape for k in body.keep_out_parts() + body.component_keep_outs()
             if k.name.endswith(("_body_lead", "_deck_lead"))]
    pad = body_servo_pad.build().solid
    return tuple(leads + [pad.moved(body.hip_location(n)) for n in body.LEG_NAMES])


@functools.cache
def _arches(w: Wall) -> tuple[Arch, ...]:
    """The wall's arches. Each lead or pad its footprint meets (foot to top) opens it BODY_ARCH_CLEAR round that
    one's extent. Openings that overlap merge into one arch, which keeps to the wall's span."""
    z0, z1 = _z()
    box = _box(w.x0, w.x1, w.y0, w.y1, z0, z1)
    c = P.BODY_ARCH_CLEAR
    found = []
    for s in _arch_obstacles():
        if _overlap(box, s) <= P.CLEAR_VOL:
            continue
        bb = (box & s).bounding_box()
        lo, hi = (bb.min.X, bb.max.X) if w.along_x else (bb.min.Y, bb.max.Y)
        found.append((lo - c, hi + c, bb.max.Z + c))
    merged: list[list[float]] = []
    for lo, hi, z in sorted(found):
        if merged and lo <= merged[-1][1]:
            merged[-1] = [merged[-1][0], max(merged[-1][1], hi), max(merged[-1][2], z)]
        else:
            merged.append([lo, hi, z])
    s0, s1 = w.span
    out = []
    for lo, hi, z in merged:
        lo, hi = max(lo, s0), min(hi, s1)
        out.append(Arch(w.name, lo, hi, z + _rise(max(0.0, hi - lo - P.PRINT_TEARDROP_MIN_D) / 2)))
    return tuple(out)


def arches() -> list[Arch]:
    """Every wall's arches, wall by wall in walls() order (a mirrored pair's read alike)."""
    return [a for w in walls() for a in _arches(w)]


def _through(w: Wall, profile: list[tuple[float, float]]) -> Part:
    """A cutter through the wall's thickness and _OVER past both faces: profile is (along, z) points round it."""
    a0 = (w.y0 if w.along_x else w.x0) - _OVER
    t = (w.y1 - w.y0 if w.along_x else w.x1 - w.x0) + 2 * _OVER
    pts = [Vector(s, a0, z) if w.along_x else Vector(a0, s, z) for s, z in profile]
    d = (0.0, 1.0, 0.0) if w.along_x else (1.0, 0.0, 0.0)
    return Part(extrude(Face(Wire.make_polygon(pts, close=True)), amount=t, dir=d).wrapped)


def _arch_cut(w: Wall, a: Arch) -> Part:
    """The arch's opening: from under the foot up to its shoulders, then its roof. A roof no wider than
    PRINT_TEARDROP_MIN_D is flat; a wider one rises at PRINT_OVERHANG_DEG to a flat that wide."""
    z0 = _z()[0]
    run = max(0.0, a.s1 - a.s0 - P.PRINT_TEARDROP_MIN_D) / 2
    z_sh = a.z_top - _rise(run)
    roof = [(a.s1 - run, a.z_top), (a.s0 + run, a.z_top)] if run > 0 else []
    return _through(w, [(a.s0, z0 - _OVER), (a.s1, z0 - _OVER), (a.s1, z_sh)] + roof + [(a.s0, z_sh)])


@functools.cache
def _wall_solid(w: Wall) -> Part:
    """The wall's box, foot to top, its arches cut and, for W3, its door."""
    z0, z1 = _z()
    out = _box(w.x0, w.x1, w.y0, w.y1, z0, z1)
    for a in _arches(w):
        out -= _arch_cut(w, a)
    if w.name == "W3":
        d0, d1 = door()
        out -= _box(w.x0 - _OVER, w.x1 + _OVER, d0, d1, z0 - _OVER, z1 + _OVER)
    return Part(out.wrapped)


# --- bolt points and their bosses ---

class BoltPoint(NamedTuple):
    """An M3's axis (body x, y) in a wall's boss. kind: "foot" (up through the bottom plate), "deck" (a deck post's,
    down through the top plate) or "spare" (approach B's, down through the top plate). channel: the way its nut slot's
    channel runs out of the boss (plan, a unit step along x or y). post: its wall's segment is cut and it holds another
    part, so its boss stands free from the foot to the top plate (Task 9c)."""
    wall: str
    x: float
    y: float
    kind: str
    channel: tuple[int, int]
    post: bool = False


class Boss(NamedTuple):
    """A bolt point's boss in plan, body frame: at its wall's foot for a "foot" bolt, under the top plate otherwise."""
    point: BoltPoint
    x0: float
    x1: float
    y0: float
    y1: float


def _owner(p: BoltPoint) -> Wall | None:
    """The wall a bolt point's boss runs along. Of the walls with its name whose span (+- BODY_WALL_T) reaches it,
    the one whose centre line is nearest. On a tie, the first listed. None if none reaches it (its segment is cut)."""
    def off(w: Wall) -> float:
        s, t = (p.x, p.y) if w.along_x else (p.y, p.x)
        s0, s1 = w.span
        return abs(t - w.line) if s0 - P.BODY_WALL_T <= s <= s1 + P.BODY_WALL_T else math.inf
    best = min((w for w in walls() if w.name == p.wall), key=off, default=None)
    return best if best is not None and off(best) < math.inf else None


def _boss(p: BoltPoint, size: tuple[float, float]) -> Boss:
    """The boss round a bolt point, size (along x across) its wall. Where no wall of its name reaches it (a cut
    segment's), the long way along its channel, as a BODY_WALL_BOSS_MIN boss's runs along its wall."""
    a, c = size
    w = _owner(p)
    along_x = w.along_x if w is not None else p.channel[0] != 0
    hx, hy = (a / 2, c / 2) if along_x else (c / 2, a / 2)
    return Boss(p, p.x - hx, p.x + hx, p.y - hy, p.y + hy)


def _holds(p: BoltPoint) -> bool:
    """Whether a foot bolt holds another part, so it stays as a post where its wall's segment is cut: a deck post's
    column, a bolt under the arm pad's footprint (the arm's loads come down through it) or under the fuse panel's lap
    (cad.parts.fuse_panel.lap)."""
    from cad.parts import fuse_panel                                   # it imports body_bottom, which imports this
    a = P.ARM_PAD_HALF
    if (p.x, p.y) in P.DECK_POSTS or (abs(p.x - P.ARM_PAD_X) <= a and abs(p.y) <= a):
        return True
    bb = fuse_panel.lap().bounding_box()
    return bb.min.X <= p.x <= bb.max.X and bb.min.Y <= p.y <= bb.max.Y


def _stands(b: Boss, standing: list[Wall]) -> bool:
    """Whether a boss stands on a wall: its plan meets a wall's footprint over some area."""
    return any(min(b.x1, w.x1) - max(b.x0, w.x0) > _AREA_TOL and min(b.y1, w.y1) - max(b.y0, w.y0) > _AREA_TOL
               for w in standing)


@functools.cache
def _feet() -> tuple[Boss, ...]:
    """Every foot bolt's boss.
    - W3's two ends (the W1/W3 corners until the wall search cut W1 at x -12..25; they stand on W3 alone):
      BODY_WALL_BOSS_MIN, flush with the main box's rear end (BODY_MAIN_BOX_REAR_X: W3's rear face), the channel along
      W3 and out of its end. The -y end's centre is BODY_WALL_BOSS[0] from the door's edge, so it bolts both ends of
      W3's -y stretch; the +y end mirrors it. W3's while W3 stands, else W1's.
    - Each W4's rear end: BODY_WALL_BOSS_MIN flush with the end and the bay's edge, the channel out of the end. The
      channel isn't beside W4: M3_NUT_AF wide on the boss's centre, BODY_WALL_BOSS_MIN[1] / 2 off the bay's edge, it
      cuts 1.0 into W4's footprint and leaves a 2.0 bay-side skin (which passes the nut-wall check). A BODY_WALL_BOSS
      there would reach the rear coxa servo or, set further back, lie under its idler arm (Ruling 22). None where a
      W4 foot bolt in BODY_WALL_FOOT_BOLTS is already within BODY_WALL_BOSS[0] of the end (W4 cut behind its side box).
    - BODY_WALL_FOOT_BOLTS, mirrored with their channels.
    - Each deck post's column on W5 or W6, bolted from below, its channel outboard.
    Of those, a boss that stands on no wall left (a cut segment's: `_stands`) goes, with its bolt, unless the bolt holds
    another part (`_holds`): then it stays as a post."""
    standing = walls()
    small = P.BODY_WALL_BOSS_MIN
    corner = "W3" if any(w.name == "W3" for w in standing) else "W1"
    x, y = P.BODY_MAIN_BOX_REAR_X + small[1] / 2, P.BODY_WALL_BOSS[0] - door()[0]
    out = [Boss(BoltPoint(corner, x, sy * y, "foot", (0, sy)), x - small[1] / 2, x + small[1] / 2,
                sy * y - small[0] / 2, sy * y + small[0] / 2) for sy in (1, -1)]
    table = [(name, bx, sy * by) for name, bx, by, mirrored, _, _ in P.BODY_WALL_FOOT_BOLTS
             for sy in ((1, -1) if mirrored else (1,))]
    for w in standing:
        if w.name != "W4":
            continue
        sy = 1 if w.line > 0 else -1
        if any(n == "W4" and by * sy > 0 and -P.BODY_WALL_T <= bx - w.x0 <= P.BODY_WALL_BOSS[0]
               for n, bx, by in table):
            continue
        bay = w.y0 if sy > 0 else w.y1          # its channel cuts 1.0 into W4 (a 2.0 bay-side skin), see above
        out.append(_boss(BoltPoint("W4", w.x0 + small[0] / 2, bay + sy * small[1] / 2, "foot", (-1, 0)), small))
    for name, bx, by, mirrored, (cx, cy), size in P.BODY_WALL_FOOT_BOLTS:
        out += [_boss(BoltPoint(name, bx, sy * by, "foot", (cx, sy * cy)), size)
                for sy in ((1, -1) if mirrored else (1,))]
    for bx, by in P.DECK_POSTS:
        w = next((w for w in standing if w.x0 <= bx <= w.x1 and w.y0 <= by <= w.y1), None)
        if w is None:
            raise ValueError(f"the deck post at ({bx:g}, {by:g}) stands on no wall")
        out.append(_boss(BoltPoint(w.name, bx, by, "foot", (0, 1 if by > 0 else -1)), P.BODY_WALL_BOSS))
    kept = []
    for b in out:
        if _stands(b, standing):
            kept.append(b)
        elif _holds(b.point):
            kept.append(b._replace(point=b.point._replace(post=True)))
    return tuple(kept)


def _w4_feet(sy: int) -> list[Boss]:
    """W4's foot bolts on the +y side (sy -1: the -y side), along x."""
    return sorted((b for b in _feet() if b.point.wall == "W4" and not b.point.post and b.point.y * sy > 0),
                  key=lambda b: b.point.x)


def spare_room() -> int:
    """The most spare points each W4 has room for: the fewer foot bolts of the two (BODY_SPARE_BOLTS may be no more)."""
    return min(len(_w4_feet(sy)) for sy in (1, -1))


@functools.cache
def _layout() -> tuple[Boss, ...]:
    """Every bolt point's boss: the foot bolts' (`_feet`), each deck post's column bolted from the deck too, its
    channel outboard, and on each W4 BODY_SPARE_BOLTS spare points over its foot bolts, spread along it, each boss and
    channel as the foot bolt's under it."""
    out = []
    for b in _feet():
        out.append(b)
        if (b.point.x, b.point.y) in P.DECK_POSTS:
            out.append(b._replace(point=b.point._replace(kind="deck", post=False)))
    n = P.BODY_SPARE_BOLTS
    for sy in (1, -1):
        feet = _w4_feet(sy)
        if len(feet) < n:
            raise ValueError(f"W4 at {'+' if sy > 0 else '-'}y has {len(feet)} foot bolts, under BODY_SPARE_BOLTS ({n})")
        picks = [feet[round(i * (len(feet) - 1) / (n - 1))] for i in range(n)] if n > 1 else feet[:n]
        out += [b._replace(point=b.point._replace(kind="spare")) for b in picks]
    return tuple(out)


def cache_clear() -> None:
    """Forget the layout built from BODY_WALLS, the bolts and the lattice params (the wall search changes them). The
    caches keyed by a wall's footprint (its arches and solid) stay good."""
    for f in (_feet, _layout, _boss_solid, _centres, _pieces, solid):
        f.cache_clear()


def bolt_points() -> list[BoltPoint]:
    """Every wall bolt's axis: the foot bolts, the deck posts' and W4's spare bolts (`_layout`)."""
    return [b.point for b in _layout()]


def bosses() -> list[Boss]:
    """Every bolt point's boss, in bolt_points() order."""
    return list(_layout())


def _frustum(w: Wall, g: float, z: float) -> Solid:
    """The wall's footprint grown by g at z, narrowing at PRINT_OVERHANG_DEG to the footprint itself."""
    def rect(d: float, zz: float) -> Wire:
        return Wire.make_polygon([Vector(w.x0 - d, w.y0 - d, zz), Vector(w.x1 + d, w.y0 - d, zz),
                                  Vector(w.x1 + d, w.y1 + d, zz), Vector(w.x0 - d, w.y1 + d, zz)], close=True)
    return Solid.make_loft([rect(g, z), rect(0.0, z + _rise(g))], ruled=True)


@functools.cache
def _boss_solid(b: Boss) -> Part:
    """A post: its plan from the foot to the top plate, standing on the plate in print.
    A top boss: BODY_WALL_BOSS_H deep under the top plate. It stands on the plate in print, so it needs no shoulder.
    A foot boss: BODY_WALL_BOSS_H tall from the foot, then a shoulder. The shoulder narrows at PRINT_OVERHANG_DEG back
    to the walls the boss stands against, its reach the farthest any of the boss lies from them."""
    z0, z1 = _z()
    h = P.BODY_WALL_BOSS_H
    if b.point.post:
        return _box(b.x0, b.x1, b.y0, b.y1, z0, z1)
    if b.point.kind != "foot":
        return _box(b.x0, b.x1, b.y0, b.y1, z1 - h, z1)
    base = _box(b.x0, b.x1, b.y0, b.y1, z0, z0 + h)
    near = [w for w in walls() if w.x0 < b.x1 and b.x0 < w.x1 and w.y0 < b.y1 and b.y0 < w.y1]
    pts = [(b.x0 + (b.x1 - b.x0) * i / (_SAMPLES - 1), b.y0 + (b.y1 - b.y0) * j / (_SAMPLES - 1))
           for i in range(_SAMPLES) for j in range(_SAMPLES)]
    reach = max(min(max(0.0, w.x0 - x, x - w.x1, w.y0 - y, y - w.y1) for w in near) for x, y in pts)
    if reach <= 0.0:
        return base
    tapers = [_frustum(w, reach, z0 + h) for w in near]
    taper = tapers[0].fuse(*tapers[1:]) if len(tapers) > 1 else tapers[0]
    shoulder = _box(b.x0, b.x1, b.y0, b.y1, z0 + h, z0 + h + _rise(reach)) & taper
    return Part((base + shoulder).wrapped)


# --- the lattice webs ---

Rect = tuple[float, float, float, float]   # s0, s1, z0, z1: a rectangle in a wall's plane (along it, body z)


def _diamond(c: float) -> list[tuple[float, float]]:
    """An opening centred at c along its wall, at the walls' mid-height: BODY_LATTICE_CELL across both diagonals,
    (along, z) round it."""
    z0, z1 = _z()
    h, zm = P.BODY_LATTICE_CELL / 2, (z0 + z1) / 2
    return [(c - h, zm), (c, zm - h), (c + h, zm), (c, zm + h)]


def _seg_gap(p: tuple[float, float], a: tuple[float, float], b: tuple[float, float]) -> float:
    """The distance from point p to segment ab."""
    dx, dy = b[0] - a[0], b[1] - a[1]
    n = dx * dx + dy * dy
    t = 0.0 if n == 0.0 else max(0.0, min(1.0, ((p[0] - a[0]) * dx + (p[1] - a[1]) * dy) / n))
    return math.hypot(p[0] - a[0] - t * dx, p[1] - a[1] - t * dy)


def _gap(p: list[tuple[float, float]], q: list[tuple[float, float]]) -> float:
    """The distance between two convex polygons (vertices in order round each), 0 where they meet."""
    for poly in (p, q):
        for (ax, ay), (bx, by) in zip(poly, poly[1:] + poly[:1]):
            nx, ny = by - ay, ax - bx
            if nx == 0.0 and ny == 0.0:
                continue
            pa, qa = [x * nx + y * ny for x, y in p], [x * nx + y * ny for x, y in q]
            if max(pa) < min(qa) or max(qa) < min(pa):
                return min(min(_seg_gap(v, a, b) for a, b in zip(poly2, poly2[1:] + poly2[:1]) for v in poly1)
                           for poly1, poly2 in ((p, q), (q, p)))
    return 0.0


def _corners(r: Rect) -> list[tuple[float, float]]:
    s0, s1, z0, z1 = r
    return [(s0, z0), (s1, z0), (s1, z1), (s0, z1)]


def _channel(b: Boss) -> tuple[float, float, float, float]:
    """The way out of a boss's nut channel (plan x0, x1, y0, y1): _CHANNEL_RUN on past its face, M3_NUT_AF wide."""
    p, (cx, cy), a = b.point, b.point.channel, P.M3_NUT_AF / 2
    if cx:
        face = b.x1 if cx > 0 else b.x0
        return min(face, face + cx * _CHANNEL_RUN), max(face, face + cx * _CHANNEL_RUN), p.y - a, p.y + a
    face = b.y1 if cy > 0 else b.y0
    return p.x - a, p.x + a, min(face, face + cy * _CHANNEL_RUN), max(face, face + cy * _CHANNEL_RUN)


def _keeps(w: Wall) -> list[Rect]:
    """What the wall's openings keep BODY_LATTICE_KEEP from, in its plane: its ends and the walls that meet it (foot to
    top), each boss and its nut channel's way out that come within BODY_LATTICE_KEEP of its footprint (as tall as the
    boss with its shoulder), its arches and W3's door."""
    z0, z1 = _z()
    k, s0, s1 = P.BODY_LATTICE_KEEP, *w.span
    along = (lambda x0, x1, y0, y1: (x0, x1)) if w.along_x else (lambda x0, x1, y0, y1: (y0, y1))
    across = (lambda x0, x1, y0, y1: (y0, y1)) if w.along_x else (lambda x0, x1, y0, y1: (x0, x1))
    a0, a1 = across(w.x0, w.x1, w.y0, w.y1)
    out = [(s0 - P.BODY_LATTICE_CELL, s0, z0, z1), (s1, s1 + P.BODY_LATTICE_CELL, z0, z1)]
    for v in walls():
        if v != w and v.x0 <= w.x1 and w.x0 <= v.x1 and v.y0 <= w.y1 and w.y0 <= v.y1:
            out.append((*along(v.x0, v.x1, v.y0, v.y1), z0, z1))
    for b in bosses():
        bb = _boss_solid(b).bounding_box()
        for plan in ((b.x0, b.x1, b.y0, b.y1), _channel(b)):
            lo, hi = across(*plan)
            if lo < a1 + k and a0 - k < hi:
                out.append((*along(*plan), bb.min.Z, bb.max.Z))
    out += [(a.s0, a.s1, z0, a.z_top) for a in _arches(w)]
    if w.name == "W3":
        out.append((*door(), z0, z1))
    return out


@functools.cache
def _centres(w: Wall) -> tuple[float, ...]:
    """Where along the wall its openings are centred: from its start, each at the first place (_STEP apart) clear of
    _keeps by BODY_LATTICE_KEEP and at least a strut on from the one before. A mirrored wall along y takes its +y
    twin's, mirrored, so the two match."""
    if not w.lattice:
        return ()
    twin = w._replace(y0=-w.y1, y1=-w.y0)
    if not w.along_x and w.y1 <= 0 and twin in walls():
        return tuple(sorted(-c for c in _centres(twin)))
    z0, z1 = _z()
    if P.BODY_LATTICE_CELL > z1 - z0 - 2 * P.BODY_LATTICE_RIM:
        raise ValueError(f"BODY_LATTICE_CELL {P.BODY_LATTICE_CELL:g} leaves under BODY_LATTICE_RIM at the walls' "
                         f"top and foot ({z1 - z0:g} tall)")
    h, k = P.BODY_LATTICE_CELL / 2, P.BODY_LATTICE_KEEP
    pitch = P.BODY_LATTICE_CELL + math.sqrt(2) * P.BODY_LATTICE_STRUT
    keeps = [_corners(r) for r in _keeps(w)]
    s0, s1 = w.span
    out: list[float] = []
    c = s0 + h + k
    while c <= s1 - h - k + 1e-9:
        if all(_gap(_diamond(c), r) >= k - 1e-9 for r in keeps):
            out.append(c)
            c += pitch
        else:
            c += _STEP
    return tuple(out)


def lattice_openings(w: Wall) -> list[Face]:
    """The wall's lattice openings (spec §2), in its plane: X along it (body x for a wall along x, else body y), Y
    body z. A row at mid-height of diamonds BODY_LATTICE_CELL across, BODY_LATTICE_STRUT struts between them,
    BODY_LATTICE_KEEP clear of its ends, junctions, bosses, arches and door (`_keeps`); none if its lattice is off."""
    return [Face(Wire.make_polygon([Vector(s, z, 0.0) for s, z in _diamond(c)], close=True)) for c in _centres(w)]


# --- the walls as one solid, and what they meet ---

def _label(item: Wall | Boss) -> str:
    if isinstance(item, Wall):
        return f"{item.name} x {item.x0:g}..{item.x1:g} y {item.y0:g}..{item.y1:g}"
    p = item.point
    return f"{p.wall} {p.kind} {'post' if p.post else 'boss'} at ({p.x:g}, {p.y:g})"


@functools.cache
def _pieces() -> tuple[tuple[str, Part], ...]:
    """Each wall (its arches and door cut) and each boss, labelled."""
    return tuple([(_label(w), _wall_solid(w)) for w in walls()] + [(_label(b), _boss_solid(b)) for b in bosses()])


@functools.cache
def solid() -> Part:
    """The walls in the body frame, foot (bottom_z()[1]) to top (top_z()[0]): W3's door, the arches and the lattice
    openings cut, a boss round each bolt point. No holes or slots."""
    parts = [s for _, s in _pieces()]
    out = parts[0].fuse(*parts[1:])
    cuts = [_through(w, _diamond(c)) for w in walls() for c in _centres(w)]
    if cuts:
        out = out.cut(*cuts)
    return Part(out.clean().wrapped)


def _xt60_reach() -> Part:
    """cad.body.xt60_reach_hits' reach box over the rail's whole travel: fingers up either side of the body's XT60
    socket (XT60_FINGER), from REACH_MARGIN below BODY_FLOOR to its top. It runs from where the box is with the pack
    fully back to where it is fully forward."""
    boxes = [next(s for label, s, _ in body.body_solids(x) if label == "xt60_body").bounding_box()
             for x in (P.BATT_X_MIN, P.BATT_X_MAX)]
    g = P.XT60_FINGER
    return _box(min(b.min.X for b in boxes), max(b.max.X for b in boxes), boxes[0].min.Y - g, boxes[0].max.Y + g,
                P.BODY_FLOOR - P.REACH_MARGIN, max(b.max.Z for b in boxes))


def _near(a, b, gap: float) -> bool:
    """Whether two bounding boxes come within gap of each other."""
    return not (a.min.X > b.max.X + gap or b.min.X > a.max.X + gap or a.min.Y > b.max.Y + gap
                or b.min.Y > a.max.Y + gap or a.min.Z > b.max.Z + gap or b.min.Z > a.max.Z + gap)


def layout_problems() -> list[str]:
    """What is wrong with the layout, each wall and boss on its own:
    - its footprint off plate_outline();
    - within SERVO_CLEAR of a coxa servo;
    - in a keep-out by more than CLEAR_VOL. The coxa leads, loops and plugs are laid after the top plate (R28); the
      body and deck leads only pass under an arch;
    - in a body solid other than the plates;
    - in the XT60's reach (`_xt60_reach`).
    """
    out = []
    outline = body.plate_outline()
    for item in walls() + bosses():
        off = sum(f.area for f in body.faces(body._rect(item.x0, item.x1, item.y0, item.y1).cut(outline)))
        if off > _AREA_TOL:
            out.append(f"{_label(item)}: {off:.2f} mm^2 off the plates' outline")
    solids = [(label, s) for label, s, _ in body.body_solids() if label not in ("body_top", "body_bottom")]
    items = solids + [(k.name, k.shape) for k in body.keep_out_parts() + body.component_keep_outs()]
    items = [(name, s, s.bounding_box()) for name, s in items + [("the XT60's reach", _xt60_reach())]]
    servos = [(name, s, bb) for name, s, bb in items if name.startswith("coxa_servo_")]
    for label, piece in _pieces():
        pb = piece.bounding_box()
        for name, s, sb in items:
            if _near(pb, sb, 0.0) and (v := _overlap(piece, s)) > P.CLEAR_VOL:
                out.append(f"{label}: in {name} by {v:.2f} mm^3")
        for name, s, sb in servos:
            if _near(pb, sb, P.SERVO_CLEAR) and (d := piece.distance_to(s)) < P.SERVO_CLEAR - 1e-6:
                out.append(f"{label}: {d:.2f} mm from {name} (SERVO_CLEAR {P.SERVO_CLEAR:g})")
    return out
