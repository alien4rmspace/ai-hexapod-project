"""Tibia shank (the leg redesign, spec s7.2): a bowed lattice from the knee yoke's seam to the foot, built on its own in
the tibia frame (cad.parts.tibia: origin on the knee axis, y along it, the tibia hanging along -z, x out the front).
s is measured along the knee-foot chord from the knee; the shank's axis is `tibia.axis_point(s)`, its sections square
to `tibia.axis_tangent(s)`. It prints on its horn-side face (bed_plane()), the idler face up.

The yoke (cad.parts.tibia, part "tibia") is bolted to the seam face by two axial M3 bolts whose nuts sit in this
block's slots; the tibia link is the yoke, the shank and the foot cap (cad.leg).

The seam face, the finished outline the yoke's end must match (Task 6), in the section's own (u, y) at s
TIBIA_JOINT_S (u along the section's +x from the axis, y the tibia's):
- the side faces at u = +-SHANK_D[0] / 2 = +-12;
- the idler face at y = 13 + 0.0082 u and the bed face at y = -(13 + 0.0082 u) (the bed plane and its mirror, seen
  in the section, which the bow's slope tilts 6.7 deg);
- the idler-side (+y) corners rounded R SHANK_EDGE_R 2, tangent at (12, 11.08) and (9.98, 13.08), and at (-12, 10.92)
  and (-10.02, 12.92);
- the bed-side corners chamfered SHANK_BED_CHAMFER 1 at 45 deg, from (12, -12.10) to (11.00, -13.09), and from
  (-12, -11.89) to (-11.00, -12.91).
The seam face's own edges stay sharp, so the two meet flush. The rounds and chamfers run from the seam to the top
block's end (s 95), where the square chords go on (a step, as at the foot block's top).
"""
from __future__ import annotations

import functools
import math
from typing import NamedTuple

from build123d import (Align, Box, Compound, Edge, Face, Location, Part, Plane, Polygon, Solid, Vector, Vertex, Wire,
                       extrude)

from cad import outline
from cad import params as P
from cad.fasteners import NutSlot, clearance_hole, counterbore, nut_slot, screw_length
from cad.part import BuiltPart
from cad.parts import tibia
from cad.parts.femur import _EPS, _OVER, _frame, _xz_prism, _yz_prism

_FAR = 2 * P.TIBIA_LEN       # half-space reach, past every shank point (not a part dimension)
_STEP = 2.0                  # mm: the bowed faces' polylines sample s at most this far apart (the brief's <= 2 mm)
_FINE = 0.5                  # mm: a side window's run along a chord is found on a polyline this fine, then made an arc
_CUT = 0.05                  # mm: the side windows reach this far into the chords past their polylines, so no sliver of
                             # face is left on a chord's inner face (the arcs keep within 0.02 of the curve)
_MIN_WINDOW = 3.0            # mm^2: a window clipped smaller than this at a block stays solid (not a part dimension)


# --- layout ---

def foot_block_top_s() -> float:
    """s where the lattice ends and the foot block starts, TIBIA_FOOT_BLOCK above the shoulder."""
    return P.TIBIA_LEN - P.FOOT_R - P.TIBIA_SPIGOT_L - P.TIBIA_FOOT_BLOCK


def _taper(s: float, ends: tuple[float, float]) -> float:
    s0, s1 = P.TIBIA_JOINT_S, foot_block_top_s()
    t = min(1.0, max(0.0, (s - s0) / (s1 - s0)))
    return (ends[0] + (ends[1] - ends[0]) * t) / 2


def half_width(s: float) -> float:
    """Half the shank's width across y at s: SHANK_W / 2, tapering linearly and symmetrically from the seam to the foot
    block's top, constant past either end."""
    return _taper(s, P.SHANK_W)


def half_depth(s: float) -> float:
    """Half the shank's depth in the leg plane at s, square to the axis: SHANK_D / 2, the same taper."""
    return _taper(s, P.SHANK_D)


# --- the lattice's statics (spec s9; cad.stiffness and cad.checks read them) ---

class LatticeSection(NamedTuple):
    i_in: float    # mm^4, bending in the leg plane (about y): the four chords only
    i_lat: float   # mm^4, sideways bending (about the section's x)
    c_in: float    # mm, the chords' farthest fibre from the axis, in the leg plane
    c_lat: float   # mm, sideways
    j: float       # mm^4, Bredt J of the chords' centre box, each face at its lattice-equivalent thickness
    tau: float     # 1/mm^3, the diagonals' shear stress per N.mm of torque, 1 / (2 A_m t)
    ga: float      # N, the two side faces' in-plane shear stiffness


def lattice_section(s: float) -> LatticeSection:
    """The lattice's section at s (spec s9): chords only for bending, 4 (a (half - CH/2)^2 + CH^4 / 12); the side faces'
    diagonals for in-plane shear, GA = 2 E A_d sin^2 th cos th at SHANK_SIDE_DEG; Bredt J on the chords' centre box with
    each face's thickness from torsion.lattice_face_t (side faces at SHANK_SIDE_DEG, front and back at SHANK_FB_DEG)."""
    from cad import torsion          # here, not at the top: it imports cad.stiffness, which imports this module
    ch, (dw, dt) = P.SHANK_CHORD, P.SHANK_DIAG
    a, ad = ch * ch, dw * dt
    hd, hw = half_depth(s), half_width(s)
    d, w = 2 * hd - ch, 2 * hw - ch                                      # the chords' centre box
    th = math.radians(P.SHANK_SIDE_DEG)
    t_side = torsion.lattice_face_t(ad, P.SHANK_SIDE_DEG, d)
    t_fb = torsion.lattice_face_t(ad, P.SHANK_FB_DEG, w)
    return LatticeSection(
        i_in=4 * (a * (hd - ch / 2) ** 2 + ch**4 / 12), i_lat=4 * (a * (hw - ch / 2) ** 2 + ch**4 / 12),
        c_in=hd, c_lat=hw,
        j=torsion.bredt_j(d * w, 2 * d / t_side + 2 * w / t_fb),
        tau=1 / (2 * d * w * dt),
        ga=2 * P.LEG_E * ad * math.sin(th) ** 2 * math.cos(th))


class Members(NamedTuple):
    """N, per kind of lattice member: a member force (member_forces) or a buckling capacity (euler_capacity)."""
    chord: float
    side: float    # a side-face (constant y) diagonal: the in-plane shear and the torque
    fb: float      # a front or back face (constant x) diagonal: the sideways shear and the torque


def member_forces(m_in: float, m_lat: float, torque: float, shear: float, lateral: float, axial: float,
                  s: float) -> Members:
    """The member forces at s under the section's loads (N.mm, N; shear in the leg plane and lateral sideways, both
    square to the axis). A chord takes |m_in| / (d - CH) / 2 + |m_lat| / (w - CH) / 2 + |axial| / 4. A side-face
    diagonal takes (|shear| / 2 + q (d - CH)) / sin SHANK_SIDE_DEG and a front or back face's (|lateral| / 2 +
    q (w - CH)) / sin SHANK_FB_DEG, q the torque's shear flow |torque| / (2 (d - CH)(w - CH)): each pair of faces shares
    its shear, and the torque runs round all four."""
    ch = P.SHANK_CHORD
    d, w = 2 * half_depth(s) - ch, 2 * half_width(s) - ch
    q = abs(torque) / (2 * d * w)
    return Members(abs(m_in) / d / 2 + abs(m_lat) / w / 2 + abs(axial) / 4,
                   (abs(shear) / 2 + q * d) / math.sin(math.radians(P.SHANK_SIDE_DEG)),
                   (abs(lateral) / 2 + q * w) / math.sin(math.radians(P.SHANK_FB_DEG)))


def euler_capacity() -> Members:
    """Pinned Euler loads, each member about its weaker axis, at the seam's size (the lattice's largest, d0 =
    SHANK_D[0], w0 = SHANK_W[0]): the longest chord bay, 2 (d0 - CH) / tan SHANK_SIDE_DEG; the longest side-face
    diagonal, (d0 - CH) / sin SHANK_SIDE_DEG; the longest front or back face diagonal, (w0 - CH) / sin SHANK_FB_DEG."""
    ch, (dw, dt) = P.SHANK_CHORD, P.SHANK_DIAG
    side, fb = math.radians(P.SHANK_SIDE_DEG), math.radians(P.SHANK_FB_DEG)
    h, b, i_diag = P.SHANK_D[0] - ch, P.SHANK_W[0] - ch, min(dw * dt**3, dt * dw**3) / 12
    euler = lambda i, length: math.pi**2 * P.LEG_E * i / length**2      # noqa: E731
    return Members(euler(ch**4 / 12, 2 * h / math.tan(side)), euler(i_diag, h / math.sin(side)),
                   euler(i_diag, b / math.sin(fb)))


# --- the print bed and the foot ---

def _bed_slope() -> float:
    """dy/ds of the horn-side face: the half width's taper."""
    return (P.SHANK_W[0] - P.SHANK_W[1]) / 2 / (foot_block_top_s() - P.TIBIA_JOINT_S)


def bed_plane() -> Plane:
    """The horn-side face's plane (y = -half_width(s) on the lattice, run on past it), outward normal into -y: the
    print bed. It meets the foot axis's plane x = 0 at y -9 at the foot block's top."""
    k = _bed_slope()
    return Plane(origin=(0.0, -P.SHANK_W[0] / 2, -P.TIBIA_JOINT_S), x_dir=(1, 0, 0),
                 z_dir=tuple(Vector(0.0, -1.0, -k).normalized()))


def _inside(plane: Plane) -> Part:
    """The half-space behind the plane (against its normal), as a box _FAR across."""
    box = Box(2 * _FAR, 2 * _FAR, 2 * _FAR, align=(Align.CENTER, Align.CENTER, Align.MAX))
    return Part(box.moved(Location(plane)).wrapped)


def spigot_solid(grow: float = 0.0, above: float = 0.0) -> Part:
    """The spigot the foot cap presses onto (grow 0), or the cap's socket (grow = FIT_PRESS / 2): the round
    TIBIA_SPIGOT_R + grow from the shoulder (+ above) to the foot centre, then the 45 deg end cone (offset by grow along
    its normal) down to a flat TIBIA_SPIGOT_TIP_CUT short of its point (R72), with a 45 deg hull on its bed side (spec
    s7.2): the round's section carries on into the two 45 deg tangents that meet under it, a teardrop pointing at the
    bed, and the cone narrows over that teardrop.
    All of it cut by bed_plane() moved out by grow, and the tip's flat likewise; no front flat."""
    r, zc, zs = P.TIBIA_SPIGOT_R + grow, tibia.foot_centre_z(), tibia.shoulder_z()
    z = zc - grow * (math.sqrt(2) - 1)                                   # the offset cone meets the offset round
    q = r / math.sqrt(2)
    left, keel, right = Vector(-q, -q, z), Vector(0.0, -r * math.sqrt(2), z), Vector(q, -q, z)
    teardrop = Wire([Edge.make_three_point_arc(right, Vector(0.0, r, z), left), Edge.make_line(left, keel),
                     Edge.make_line(keel, right)])
    round_ = Solid.extrude(Face(teardrop), Vector(0.0, 0.0, zs + above - z))
    cone = Solid.make_loft([teardrop, Vertex(0.0, 0.0, z - r)], ruled=True)
    tip = Plane((0.0, 0.0, zc - P.TIBIA_SPIGOT_R + P.TIBIA_SPIGOT_TIP_CUT), z_dir=(0.0, 0.0, -1.0)).offset(grow)
    return Part((Part(round_.wrapped) + Part(cone.wrapped)) & _inside(bed_plane().offset(grow)) & _inside(tip))


def _reach(solid: Part, z: float) -> float:
    """The farthest the solid's section at height z reaches from the foot axis (x = y = 0)."""
    cut = solid & Face.make_rect(4 * P.FOOT_R, 4 * P.FOOT_R, Plane.XY.offset(z))
    return max(math.hypot(v.X, v.Y) for v in cut.vertices())


def cap_wall_min() -> float:
    """mm of TPU the foot cap keeps round its socket at the thinnest: FOOT_R less the grown socket's farthest reach from
    the foot axis at the two ends of its round, the shoulder and the foot centre (the bed plane rises steadily between
    them, so they bound it)."""
    sock = spigot_solid(grow=P.FIT_PRESS / 2, above=_OVER)
    return P.FOOT_R - max(_reach(sock, z) for z in (tibia.shoulder_z(), tibia.foot_centre_z()))


# --- the lattice's layout (the builder's: bays, windows, and the idler face's level undersides) ---

def _knots() -> tuple[float, float, float, float]:
    """s of the seam, the top block's end, the foot block's top and the shoulder."""
    s0 = P.TIBIA_JOINT_S
    return s0, s0 + P.SHANK_TOP_BLOCK, foot_block_top_s(), -tibia.shoulder_z()


def _samples(s0: float, s1: float) -> list[float]:
    """s0, s1 and the shared grid's points between them: at most _STEP apart with the knots on it, so faces built over
    different spans share their polylines' vertices."""
    k, grid = _knots(), []
    for a, b in zip(k, k[1:]):
        n = math.ceil((b - a) / _STEP - outline.TINY)
        grid += [a + (b - a) * i / n for i in range(1, n + 1)]
    return [s0] + [g for g in grid if s0 + outline.TINY < g < s1 - outline.TINY] + [s1]


def _xz(s: float, u: float) -> tuple[float, float]:
    """(x, z) of the point u along section s's +x from the axis, in the leg plane."""
    p, t = tibia.axis_point(s), tibia.axis_tangent(s)
    return p.X - t.Z * u, p.Z + t.X * u


def _su(x: float, z: float) -> tuple[float, float]:
    """(s, u) of a leg-plane point near the shank: the section through it, and its offset along that section's +x."""
    def ahead(s):                                                        # the point's lead on p(s) along t(s)
        p, t = tibia.axis_point(s), tibia.axis_tangent(s)
        return (x - p.X) * t.X + (z - p.Z) * t.Z
    lo, hi = _knots()[0] - P.SHANK_W[0], _knots()[3] + P.SHANK_W[0]
    for _ in range(60):
        lo, hi = ((lo + hi) / 2, hi) if ahead((lo + hi) / 2) > 0 else (lo, (lo + hi) / 2)
    s = (lo + hi) / 2
    p, t = tibia.axis_point(s), tibia.axis_tangent(s)
    return s, -(x - p.X) * t.Z + (z - p.Z) * t.X


def _band(lo, hi, s0: float, s1: float) -> Part:
    """The leg plane's region lo(s) <= u <= hi(s) from section s0 to section s1, through all y."""
    ss = _samples(s0, s1)
    return _xz_prism([_xz(s, lo(s)) for s in ss] + [_xz(s, hi(s)) for s in ss[::-1]], -_FAR, _FAR)


def _top(z: float) -> float:
    """y of the idler face (+y) at height z: bed_plane() mirrored in y = 0 (the bed side is -_top(z))."""
    return P.SHANK_W[0] / 2 + _bed_slope() * (z + P.TIBIA_JOINT_S)


def _yslab(lo, hi) -> Part:
    """The region lo(z) <= y <= hi(z), lo and hi linear in z, through all x."""
    zs = (_FAR, -_FAR)
    return _yz_prism([(lo(z), z) for z in zs] + [(hi(z), z) for z in zs[::-1]], -_FAR, _FAR)


def _up() -> Vector:
    """Print-up in the tibia frame: bed_plane()'s normal, reversed."""
    return -bed_plane().z_dir


def _half_plane(nrm: tuple[float, float], at: tuple[float, float], ref: tuple[float, float],
                gap: float) -> tuple[tuple[float, float], float]:
    """outline.clip's (n, k) for the side of the line through `at` (unit normal nrm) that holds ref, from gap off it."""
    sc = math.copysign(1.0, nrm[0] * (ref[0] - at[0]) + nrm[1] * (ref[1] - at[1]))
    return (-sc * nrm[0], -sc * nrm[1]), -sc * (nrm[0] * at[0] + nrm[1] * at[1]) - gap


def _cells(nodes: list[tuple[float, float]], other: list[tuple[float, float]], bounds: list, start: list,
           straighten: bool = True) -> list[list[tuple[float, float]]]:
    """A face's windows as clipped outlines: `start` clipped by `bounds` (clip's (n, k) pairs) and, for each window, by
    the edges (SHANK_DIAG[0] / 2 off the centrelines) of the diagonals either side of it. The diagonals join the nodes
    in turn; other[i] is a point on the chord opposite node i, level with it (it closes the end windows). straighten
    False keeps a polyline standing for a curve in `start` (outline.clip)."""
    w, out = P.SHANK_DIAG[0] / 2, []
    lines = []
    for a, b in zip(nodes, nodes[1:]):
        e = outline.unit(b[0] - a[0], b[1] - a[1])
        lines.append(((-e[1], e[0]), a))
    for i in range(len(lines) + 1):
        if i == 0:
            tri = (nodes[0], nodes[1], other[0])
        elif i == len(lines):
            tri = (nodes[-2], nodes[-1], other[-1])
        else:
            tri = nodes[i - 1:i + 2]
        ref = outline.centroid(list(tri)) if outline.area(list(tri)) else tri[0]
        poly = list(start)
        for n, k in bounds + [_half_plane(*lines[j], ref, w) for j in (i - 1, i) if 0 <= j < len(lines)]:
            poly = outline.clip(poly, n, k, straighten)
            if len(poly) < 3:
                break
        if len(poly) >= 3 and abs(outline.area(poly)) > _MIN_WINDOW:
            out.append(poly)
    return out


def _fb_layout(side: int) -> tuple[list[tuple[float, float, bool]], float, float]:
    """The front (side +1) or back (-1) face's Warren in its own (z, y) (its windows cut along x): the nodes (z, y, on
    the idler chord) on the chords' centrelines, from the bed chord at the top block's face, at SHANK_FB_DEG,
    alternating, to the first past the foot block's top; and the windows' z limits at the two blocks' faces (the
    further in of the plate's two faces: the sections lean on the bow)."""
    ch, t, k, th = P.SHANK_CHORD, P.SHANK_DIAG[1], _bed_slope(), math.radians(P.SHANK_FB_DEG)
    _, s95, s142, _ = _knots()
    plate = lambda s: [side * (half_depth(s) - t), side * half_depth(s)]          # noqa: E731
    z, on_top, nodes = _xz(s95, side * (half_depth(s95) - t / 2))[1], False, []
    z_end = _xz(s142, side * (half_depth(s142) - t / 2))[1]
    while True:
        nodes.append((z, _top(z) - ch / 2 if on_top else -_top(z) + ch / 2, on_top))
        if z < z_end:
            return nodes, min(_xz(s95, u)[1] for u in plate(s95)), max(_xz(s142, u)[1] for u in plate(s142))
        z, on_top = z - (2 * _top(z) - ch) / (math.tan(th) + k), not on_top


def _chord_bays(side: int) -> list[tuple[float, float]]:
    """(z0, z1) of each bay of the front or back idler chord between the blocks and its face's nodes: z0 the knee end,
    z1 the foot end, where the chord's underside is lowest; the ends run to the blocks' faces at the chord."""
    ch, (_, s95, s142, _) = P.SHANK_CHORD, _knots()
    us = lambda s: [side * (half_depth(s) - ch), side * half_depth(s)]            # noqa: E731
    z0, z1 = max(_xz(s95, u)[1] for u in us(s95)), min(_xz(s142, u)[1] for u in us(s142))
    tops = [z for z, _, on_top in _fb_layout(side)[0] if on_top and z1 < z < z0]
    ends = [z0] + tops + [z1]
    return list(zip(ends, ends[1:]))


def _level_y(z1: float, under: float, z: float) -> float:
    """y at height z of the level plane (parallel to the bed) through the idler chord's underside at z1, `under` below
    the idler face."""
    return _top(z1) - under - _bed_slope() * (z - z1)


def _fb_windows(side: int) -> list[list[tuple[float, float]]]:
    """The front or back face's windows, sharp, in its (z, y): between the chords' inner faces and the blocks, less the
    diagonals; a window under the idler chord tops out at its bay's level line (the chord's wedge's underside)."""
    ch, k, a = P.SHANK_CHORD, _bed_slope(), P.SHANK_W[0] / 2 + _bed_slope() * P.TIBIA_JOINT_S
    nodes, za, zb = _fb_layout(side)
    other = [(z, -y) for z, y, _ in nodes]
    bounds = [((1.0, 0.0), za), ((-1.0, 0.0), -zb), ((-k, -1.0), a - ch), ((-k, 1.0), a - ch)]
    start = [(za + 1, -_FAR), (zb - 1, -_FAR), (zb - 1, _FAR), (za + 1, _FAR)]
    out = []
    for poly in _cells([(z, y) for z, y, _ in nodes], other, bounds, start):
        under = [z for z, y in poly if abs(y - (_top(z) - ch)) < outline.TINY]
        if under:
            zm = sum(under) / len(under)
            z1 = max(b for a0, b in _chord_bays(side) if b < zm)
            poly = outline.clip(poly, (k, 1.0), _level_y(z1, ch, 0.0))
        out.append(poly)
    return out


def _side_layout() -> list[tuple[float, int]]:
    """The side faces' Warren, the same in both (their windows cut along y, through both): its nodes (s, sign of the
    chord's u) on the chords' centrelines, from the front chord at the top block's face, at SHANK_SIDE_DEG in (s, u),
    alternating, to the first past the foot block's top."""
    ch, th = P.SHANK_CHORD, math.radians(P.SHANK_SIDE_DEG)
    _, s95, s142, _ = _knots()
    kd = (P.SHANK_D[0] - P.SHANK_D[1]) / 2 / (s142 - P.TIBIA_JOINT_S)
    s, sign, out = s95, 1, []
    while True:
        out.append((s, sign))
        if s > s142:
            return out
        s, sign = s + (2 * half_depth(s) - ch) / (math.tan(th) + kd), -sign


def _side_windows() -> list[tuple[list[tuple[float, float]], dict[int, tuple[float, float]]]]:
    """The side faces' windows in the leg plane's (x, z): between the chords' inner faces (run _CUT into them) and the
    blocks, less the diagonals; each as (outline, arcs), its runs along a chord turned into arcs of the bowed face."""
    ch, (_, s95, s142, _) = P.SHANK_CHORD, _knots()
    edge = lambda s: half_depth(s) - ch + _CUT                                    # noqa: E731
    nodes = _side_layout()
    pts = [_xz(s, sg * (half_depth(s) - ch / 2)) for s, sg in nodes]
    other = [_xz(s, -sg * (half_depth(s) - ch / 2)) for s, sg in nodes]
    bounds = []
    for s, sense in ((s95, 1.0), (s142, -1.0)):                       # s >= s95, s <= s142
        p, t = tibia.axis_point(s), tibia.axis_tangent(s)
        bounds.append(((-sense * t.X, -sense * t.Z), -sense * (t.X * p.X + t.Z * p.Z)))
    n = math.ceil((s142 - s95) / _FINE)
    ss = [s95 + (s142 - s95) * i / n for i in range(n + 1)]
    strip = [_xz(s, -edge(s)) for s in ss] + [_xz(s, edge(s)) for s in ss[::-1]]
    strip = strip if outline.area(strip) > 0 else strip[::-1]
    out = []
    for poly in _cells(pts, other, bounds, strip, straighten=False):
        su = [_su(*q) for q in poly]
        tags = [round(u / edge(s)) if abs(abs(u) - edge(s)) < 2e-3 else 0 for s, u in su]
        m = len(poly)
        first = next(i for i in range(m) if tags[i] == 0 or tags[i] != tags[i - 1])
        order = list(range(first, m)) + list(range(first))
        corners, arcs, i = [], {}, 0
        while i < m:
            j = i
            while tags[order[i]] and j + 1 < m and tags[order[j + 1]] == tags[order[i]]:
                j += 1
            if j > i:                                                    # a run along a chord: one arc
                sm = (su[order[i]][0] + su[order[j]][0]) / 2
                arcs[len(corners)] = _xz(sm, tags[order[i]] * edge(sm))
                corners += [poly[order[i]], poly[order[j]]]
            else:
                corners.append(poly[order[i]])
            i = j + 1
        out.append((corners, arcs))
    return out


# --- the solid ---

def _lattice() -> Part:
    """The shank from the seam to the shoulder without its joint and foot fittings: the envelope (the bed plane, its
    mirror and the depth taper about the bowed axis), the blocks (the foot block hollow, the top block's free corner
    pocketed: `_foot_hollow`, `_top_pocket`), the hollow lattice between them (4 square chords, faces SHANK_DIAG[1]
    thick with windows), and under the idler face, level wedges."""
    ch, t, k = P.SHANK_CHORD, P.SHANK_DIAG[1], _bed_slope()
    s0, s95, s142, s1 = _knots()
    hd, bed, w1 = half_depth, (lambda z: -_top(z)), P.SHANK_W[1] / 2
    body = (_band(lambda s: -hd(s), hd, s0, s142) & _yslab(bed, _top)) + _foot_block()
    core = _band(lambda s: t - hd(s), lambda s: hd(s) - t, s95, s142) & _yslab(lambda z: bed(z) + t,
                                                                              lambda z: _top(z) - t)
    core += _foot_hollow() + _top_pocket()
    chords = None
    for side in (1, -1):
        band = _band(lambda s: hd(s) - ch, hd, s0, s142) if side > 0 else _band(lambda s: -hd(s), lambda s: ch - hd(s),
                                                                                  s0, s142)
        for slab in (_yslab(lambda z: _top(z) - ch, _top), _yslab(bed, lambda z: bed(z) + ch)):
            chords = band & slab if chords is None else chords + (band & slab)
        # the idler chord's wedges: a level underside per bay, between this face's nodes
        for z0, z1 in _chord_bays(side):
            y_hi = _top(z1) - ch / 2
            wedge = _yz_prism([(_level_y(z1, ch, z1), z1), (y_hi, z1), (y_hi, z0), (_level_y(z1, ch, z0), z0)],
                              -_FAR, _FAR)
            chords += band & wedge
    body = body - core + chords
    body -= _bed_chamfer(s0, s95)                                        # the top block's long edges (spec s7.5)
    body -= _top_round(s0, s95)
    body += _idler_wedges()
    # front and back windows: (z, y) outlines turned into the print's (h, v) (v up), cut along x through the plate
    root = math.hypot(1.0, k)
    h_dir, up = Vector(0.0, k, -1.0) / root, Vector(0.0, 1.0, k) / root
    for side in (1, -1):
        plate = _band(lambda s: hd(s) - t - _OVER, lambda s: hd(s) + _OVER, s0, s142) if side > 0 else \
            _band(lambda s: -hd(s) - _OVER, lambda s: t + _OVER - hd(s), s0, s142)
        for poly in _fb_windows(side):
            hv = [((k * y - z) / root, (y + k * z) / root) for z, y in poly]
            face = outline.window(hv, P.SHANK_NODE_R, 1.0).moved(
                Location(Plane(origin=(-_FAR, 0.0, 0.0), x_dir=tuple(h_dir), z_dir=(1, 0, 0))))
            body -= Part(extrude(face, amount=2 * _FAR, dir=(1, 0, 0)).wrapped) & plate
    # side windows: (x, z) outlines, cut along y through both side faces
    xz = Plane(origin=(0.0, -_FAR, 0.0), x_dir=(1, 0, 0), z_dir=(0, -1, 0))
    for corners, arcs in _side_windows():
        face = outline.window(corners, P.SHANK_NODE_R, None, arcs).moved(Location(xz))
        body -= Part(extrude(face, amount=2 * _FAR, dir=(0, 1, 0)).wrapped)
    return body


def _idler_wedges() -> Part:
    """Level undersides for the idler face's web (Task 5 ruling: the face lies 8 deg off the bed in print): the web
    between the chords, less the windows, cut at each node's section into one stretch per diagonal (its fillets and its
    share of the nodes), and under each a wedge down to the level of its lowest point. Each underside is then a flat
    bridge from chord to chord."""
    ch, t = P.SHANK_CHORD, P.SHANK_DIAG[1]
    _, s95, s142, _ = _knots()
    ss = _samples(s95, s142)
    web = [_xz(s, ch - half_depth(s)) for s in ss] + [_xz(s, half_depth(s) - ch) for s in ss[::-1]]
    web = Polygon(*(web if outline.area(web) > 0 else web[::-1]), align=None)
    for corners, arcs in _side_windows():
        web -= outline.window(corners, P.SHANK_NODE_R, None, arcs)
    cuts = [s95] + [s for s, _ in _side_layout() if s95 < s < s142] + [s142]
    far = P.SHANK_D[0]
    out = None
    for a, b in zip(cuts, cuts[1:]):
        stretch = web & Polygon(_xz(a, -far), _xz(b, -far), _xz(b, far), _xz(a, far), align=None)
        for f in stretch.faces():
            z_lo = f.bounding_box().min.Y                                # the face's local y is the tibia's z
            y_bot = _level_y(z_lo, t, z_lo) - t
            prism = extrude(f.moved(Location(Plane(origin=(0.0, y_bot, 0.0), x_dir=(1, 0, 0), z_dir=(0, -1, 0)))),
                            amount=_top(z_lo) - 1.0 - y_bot, dir=(0, 1, 0))
            wedge = Part(prism.wrapped) & _yslab(lambda z, z_lo=z_lo: _level_y(z_lo, t, z), lambda z: _FAR)
            out = wedge if out is None else out + wedge
    return out


def _foot_block() -> Part:
    """The foot block (solid here; `_foot_hollow` hollows it) from its top to the shoulder, at the shank's 18 mm with
    the bed plane on its bed side: its print-top long edges rounded SHANK_EDGE_R and its bed-side ones chamfered
    SHANK_BED_CHAMFER, and at the shoulder a D (spec s7.2): a 45 deg collar out to FOOT_R round +y and both x sides,
    flat on the bed plane, for the cap's rim."""
    _, _, s142, s1 = _knots()
    w, r0 = P.SHANK_W[1] / 2, min(P.SHANK_W[1], P.SHANK_D[1]) / 2 - 1.0
    block = _band(lambda s: -half_depth(s), half_depth, s142, s1) & _yslab(lambda z: -_top(z), lambda z: w)
    along = lambda e: abs((e @ 1 - e @ 0).Z) > abs((e @ 1 - e @ 0).X)                # noqa: E731
    top = [e for e in block.edges() if along(e) and all(abs(v.Y - w) < 1e-6 for v in e.vertices())]
    block = Part(block.solids()[0].fillet(P.SHANK_EDGE_R, top).wrapped) - _bed_chamfer(s142, s1)
    zs = tibia.shoulder_z()
    collar = Solid.make_cone(r0, P.FOOT_R, P.FOOT_R - r0, Plane(origin=(0.0, 0.0, zs + P.FOOT_R - r0),
                                                                 z_dir=(0, 0, -1)))
    return block + (Part(Compound([collar]).wrapped) & _inside(bed_plane()))


def _foot_hollow() -> Part:
    """The foot block's hollow (Task 6, the shank lightened): the lattice's core run on past the block's top down to the
    shoulder, where the spigot's root closes it (the hollow's corners stay inside the spigot's round), inside walls of
    the faces' thickness, its roof level in print (parallel to the bed) through the lowest point that leaves the idler
    side its wall: a flat bridge across the core. It starts 1 mm inside the lattice's core, so the two share no face
    (it is cut before the chords go back on)."""
    t, hd, k = P.SHANK_DIAG[1], half_depth, _bed_slope()
    _, _, s142, s1 = _knots()
    z_end = min(_xz(s1, u)[1] for u in (t - hd(s1), hd(s1) - t))         # the hollow's foot-most point
    roof = P.SHANK_W[1] / 2 - t                                           # under the foot block's idler face, y = w
    if math.hypot(hd(s1) - t, roof) >= P.TIBIA_SPIGOT_R:
        raise ValueError("the foot block's hollow must end inside the spigot's root")
    return (_band(lambda s: t - hd(s), lambda s: hd(s) - t, s142 - 1.0, s1)
            & _yslab(lambda z: t - _top(z), lambda z: roof - k * (z - z_end)))


def _top_pocket() -> Part:
    """The top block's pocket (Task 6, the shank lightened): the one corner of its core the joint leaves free, (-x, -y),
    on into the lattice's core, inside walls of the faces' thickness, MIN_WALL off both joint nuts' slots (the (+x, -y)
    bolt's flats beside it in x, the (-x, +y) bolt's corner above it in y), its sides straight along the bolts and its
    roof level in print (parallel to the bed): a flat bridge across it. Its floor is square to the bowed axis, as the
    beam's sections are (one crossing a floor square to the seam's axis on a slant crashed OCCT's 2D offset), at the
    station that leaves at least MIN_WALL behind the seam face (_pocket_floor_s)."""
    t, hd, k = P.SHANK_DIAG[1], half_depth, _bed_slope()
    s0, s95, _, _ = _knots()
    p0, t0 = tibia.axis_point(s0), tibia.axis_tangent(s0)
    bx, by = P.TIBIA_JOINT_BOLT
    u_max = bx - P.M3_NUT_AF / 2 - P.MIN_WALL                             # the (+x, -y) slot's flats face x
    y_max = by - P.M3_NUT_AF / math.sqrt(3) - P.MIN_WALL                  # the (-x, +y) slot's corner points down
    end = s95 + 1.0                                                       # into the lattice's core
    z_far = min(_xz(end, u)[1] for u in (t - hd(end), u_max))             # its foot-most point: the roof's highest
    side = Box(_FAR, 2 * _FAR, end - s0, align=(Align.MAX, Align.CENTER, Align.MIN))
    side = Part(side.moved(Location(Plane(origin=tuple(p0 + Vector(-t0.Z, 0.0, t0.X) * u_max),
                                          x_dir=(-t0.Z, 0.0, t0.X), z_dir=tuple(t0)))).wrapped)
    sf = _pocket_floor_s(u_max)
    tf = tibia.axis_tangent(sf)
    past = Box(2 * _FAR, 2 * _FAR, _FAR, align=(Align.CENTER, Align.CENTER, Align.MIN))
    past = Part(past.moved(Location(Plane(origin=tuple(tibia.axis_point(sf)), x_dir=(-tf.Z, 0.0, tf.X),
                                          z_dir=tuple(tf)))).wrapped)
    return (side & past & _band(lambda s: t - hd(s), lambda s: hd(s) - t, s0, end)
            & _yslab(lambda z: t - _top(z), lambda z: y_max - k * (z - z_far)))


def _pocket_floor_s(u_max: float) -> float:
    """s of the top pocket's floor, square to the axis there: the nearest to the seam that leaves MIN_WALL behind the
    seam face (square to the axis at the seam) across the pocket, whose ends there are the band's (u = the faces'
    thickness - half_depth, the floor's own frame) and u_max (the seam's frame): the floor's lead on it is linear in
    u."""
    s0, s95, _, _ = _knots()
    p0, t0 = tibia.axis_point(s0), tibia.axis_tangent(s0)
    n0 = Vector(-t0.Z, 0.0, t0.X)

    def wall(sf: float) -> float:                           # the floor's least lead on the seam face, along t0
        a, tf = tibia.axis_point(sf), tibia.axis_tangent(sf)
        x, z = _xz(sf, P.SHANK_DIAG[1] - half_depth(sf))
        return min((Vector(x, 0.0, z) - p0).dot(t0), ((a - p0).dot(tf) - u_max * n0.dot(tf)) / t0.dot(tf))
    lo, hi = s0, s95
    for _ in range(60):
        lo, hi = (lo, (lo + hi) / 2) if wall((lo + hi) / 2) >= P.MIN_WALL else ((lo + hi) / 2, hi)
    return hi


def _bed_chamfer(s0: float, s1: float) -> Part:
    """Cutter for a SHANK_BED_CHAMFER 45 deg chamfer on the shank's bed-side long edges from section s0 to s1 (OCCT's
    chamfer fails on the band's polyline of edges): as the femur's, ruled from the bed face's outline (run on past both
    ends, so the ends stay square) inset by it on the bed, out at 45 deg to past the side faces (they stand a hair off
    the bed's normal, so a chamfer stopped at them could leave a sliver)."""
    c, hd, bp, past = P.SHANK_BED_CHAMFER, half_depth, bed_plane(), 0.5
    r = math.hypot(1.0, _bed_slope())
    ss = _samples(s0 - 2 * c - 1, s1 + 2 * c + 1)                       # the band's own polyline, so the chamfer
    ss = sorted(ss + [q for q in (s0, s1) if min(abs(q - g) for g in ss) > outline.TINY])   # runs true to its ends
    xz = [_xz(s, -hd(s)) for s in ss] + [_xz(s, hd(s)) for s in ss[::-1]]
    face = [(x, (z + P.TIBIA_JOINT_S) * r) for x, z in xz]                    # bed_plane()'s own (x, y)
    face = face if outline.area(face) > 0 else face[::-1]
    rings = [Wire.make_polygon([Vector(a, b, h) for a, b in pts], close=True)
             for pts, h in ((outline.inset(face, c), 0.0), (outline.inset(face, -past), -c - past))]   # -: inwards
    ring = Part(Solid.make_loft(rings, ruled=True).wrapped)
    xs, ys = [q[0] for q in face], [q[1] for q in face]
    slab = Box(max(xs) - min(xs) + 2 + 2 * past, max(ys) - min(ys) + 2 + 2 * past, c + past + _OVER,
               align=(Align.CENTER, Align.CENTER, Align.MAX))
    slab = Part(slab.moved(Location(((max(xs) + min(xs)) / 2, (max(ys) + min(ys)) / 2, _OVER))).wrapped)
    return Part((slab - ring).moved(Location(bp)).wrapped) & _band(lambda s: -hd(s) - 1, lambda s: hd(s) + 1, s0, s1)


def _top_round(s0: float, s1: float) -> Part:
    """Cutter for SHANK_EDGE_R rounds on the shank's print-top (+y, the idler face) long edges from section s0 to s1
    (OCCT's fillet fails on the band's polyline of edges there): lofted, ruled, through each of the band's sections,
    where it is the corner's outside closed by the round's arc, tangent to the side face and to the idler face."""
    r, hd, out = P.SHANK_EDGE_R, half_depth, []
    for side in (1, -1):
        wires = []
        for s in _samples(s0, s1):
            p, t = tibia.axis_point(s), tibia.axis_tangent(s)
            n, d = Vector(-t.Z, 0.0, t.X), hd(s)
            top = lambda u: _top(p.Z + t.X * u)                                   # noqa: E731
            at = lambda u, y: p + n * u + Vector(0.0, y, 0.0)                     # noqa: E731
            b = _bed_slope() * t.X                                               # the idler face's dy/du
            root = math.hypot(1.0, b)
            uc = side * (d - r)
            yc = top(uc) - r * root                                              # the round's centre
            tan_side, tan_top = (side * d, yc), (uc - r * b / root, yc + r / root)
            mid = outline.unit(side + -b / root, 1 / root)
            pts = [at(*tan_side), at(uc + r * mid[0], yc + r * mid[1]), at(*tan_top),
                   at(tan_top[0], top(tan_top[0]) + 1.0), at(side * (d + 1.0), top(side * (d + 1.0)) + 1.0),
                   at(side * (d + 1.0), yc)]
            wires.append(Wire([Edge.make_three_point_arc(*pts[:3])] +
                              [Edge.make_line(a, b) for a, b in zip(pts[2:], pts[3:] + pts[:1])]))
        out.append(Solid.make_loft(wires, ruled=True))
    return Part(Compound(out).wrapped)


@functools.cache
def build() -> BuiltPart:
    """The shank (spec s7.2), in the tibia frame; prints on its horn-side face (bed_plane() down)."""
    body = _lattice()

    # --- the joint: two axial bolts from the seam, each to a nut slot whose channel opens print-up through the idler
    # face (Task 5 ruling: no roof to bridge), and the locating key standing on the seam face ---
    s0 = P.TIBIA_JOINT_S
    p0, t0 = tibia.axis_point(s0), tibia.axis_tangent(s0)
    n0 = Vector(-t0.Z, 0.0, t0.X)
    bx, by = P.TIBIA_JOINT_BOLT
    joint_slots = []
    for sx, sy in ((1, -1), (-1, 1)):
        at = p0 + n0 * (sx * bx) + Vector(0.0, sy * by, 0.0)
        body -= clearance_hole(P.SHANK_TOP_BLOCK + 2 * _OVER).moved(_frame(tuple(at - t0 * _OVER), tuple(t0)))
        face = at + t0 * ((P.SHANK_TOP_BLOCK + P.M3_NUT_DEPTH) / 2)       # mid-block; the face toward the free end
        slot = NutSlot(_frame(tuple(face), tuple(-t0), (0, 1, 0)))
        body -= nut_slot(_top(face.Z) - face.Y + _OVER).moved(slot)
        joint_slots.append(slot)
    kl, kw, kh = P.TIBIA_JOINT_KEY
    key = Box(kl, kw, kh + _EPS, align=(Align.CENTER, Align.CENTER, Align.MIN))
    free = (n0 + Vector(0.0, 1.0, 0.0)).normalized()                     # the diagonal the bolts leave free
    body += Part(key.moved(Location(Plane(origin=tuple(p0 + t0 * _EPS), x_dir=tuple(free), z_dir=tuple(-t0)))).wrapped)

    # --- the foot: the spigot, and the cap cross-bolt along the bed's normal (a vertical hole in print). The head sits
    # print-up, on a counterbore floor TIBIA_CAP_BOLT_SEAT off the foot axis inside the spigot's round, so it bears on
    # plastic (the bed side is flat at the bed plane, 7.7 off the axis there); the nut sits centred on the foot axis in a
    # slot whose channel opens out the back (-x), its roof a level 5.8 mm bridge in print ---
    body += spigot_solid(above=_EPS)
    up, zb = _up(), tibia.bolt_z()
    seat = Vector(0.0, 0.0, zb) + up * P.TIBIA_CAP_BOLT_SEAT
    head = _frame(tuple(seat), tuple(-up))                               # head seat, +z head -> nut
    grip = P.TIBIA_CAP_BOLT_SEAT - P.M3_NUT_DEPTH / 2                    # head seat to the nut's seat
    screw = screw_length(grip)
    body -= counterbore(P.TIBIA_SPIGOT_R).moved(_frame(tuple(seat), tuple(up)))
    body -= clearance_hole(screw + _OVER).moved(head)
    cap_slot = NutSlot(_frame(tuple(Vector(0.0, 0.0, zb) - up * (P.M3_NUT_DEPTH / 2)), tuple(up), (-1, 0, 0)))
    body -= nut_slot(P.TIBIA_SPIGOT_R + _OVER).moved(cap_slot)

    solid = Part(body.wrapped)
    # print pose: the bed plane's normal onto -z, the lowest point on z 0
    turn = Location((0, 0, 0), (180, 0, 0)) * Location(bed_plane()).inverse()
    bb = solid.moved(turn).bounding_box()
    print_location = Location((-bb.min.X, -bb.min.Y, -bb.min.Z)) * turn
    return BuiltPart(
        name="tibia_shank", solid=solid, material=P.LEG_MATERIAL, print_class="link", print_location=print_location,
        datums={"foot_centre": Vector(0.0, 0.0, tibia.foot_centre_z()), "cap_bolt": head},
        screws=[screw], nuts=3, nut_pockets=[cap_slot] + joint_slots,
    )
