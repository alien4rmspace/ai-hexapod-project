"""Tibia yoke (the leg redesign, spec s7.2): the knee clevis on the femur's knee holder and a channel leaning
TIBIA_LEAN out to the seam at TIBIA_JOINT_S, where two axial M3 bolts clamp it to the lattice shank
(cad.parts.tibia_shank), which carries the foot. Part name "tibia"; the tibia link is the yoke, the shank and the foot
cap (cad.leg), and whatever sweeps the tibia reads the link's solids.

Tibia frame (the sim's tibia link frame at zero angle): origin on the knee axis, y along it, the
tibia hanging along -z (perpendicular to the femur), x the way the foot swings at positive sim
tibia angles (out along the leg at knee 90). The tibia turns about -y. The foot sphere's centre
is at (0, 0, -(TIBIA_LEN - FOOT_R)). s is measured along the knee-foot chord from the knee; the tibia's axis bows out
(+x) of it (`bow`, `axis_point`, `axis_tangent`). The yoke's part of the axis is straight, leaning TIBIA_LEAN over
TIBIA_JOINT_S, so its sections square to the axis are parallel planes (`_lean`).

- Knee: the tibia is the rider of the knee pitch stack (`pitch_stack(STS3215_GEOM)`, the femur's
  datums; at knee 90 the tibia frame is the femur frame moved to the knee axis). Its horn
  cheek's hub (PITCH_HUB_D) passes the femur's knee plate onto the knee STS3215's horn (supplied
  horn screws on the horn bolt circle, counterbored), with the centre_hole_d hole through hub and
  cheek so the horn's centre screw goes in last (R19). The idler cheek (PITCH_IDLER_CHEEK_T)
  seats a 623 flush with its inner face behind a MIN_WALL lip (R17) and runs on the femur's M3
  knee axle (the femur owns that screw and its captive nut, R21). Modelled mid-way through its
  PITCH_ASSY_CLEAR of axial play (R22). It slides on along KNEE_INSERT_DIR at KNEE_INSERT_DEG.
- Beam: the cheeks run on as side walls (TIBIA_WALL_T) on the cheek planes, outside the femur, until the femur's sweep
  clears the back face (`wall_taper_z`); from there a cubic Hermite S-curve takes them in, symmetrically, to the
  shank's width at the seam, tangent at both ends (`wall_half_width`). A web on the front face (the print bed) joins
  them: a channel open at the back all the way down to the solid end block (`end_block`, s 78.8-85). Between the cheeks
  the yoke keeps out of what the femur sweeps over TIBIA_FOLD_DEG .. KNEE_RANGE_DEG[1] (`_femur_keepout`), so the web
  starts PITCH_CLEVIS_R below the knee. The back face is the front face's parallel through the shank's back at the
  seam (`back_dist`). Windows (spec s7.2): a rounded triangle in each side wall (TIBIA_SIDE_WINDOW; the idler wall's
  stops MIN_WALL short of the cable clip) and two inverted ones in the front web (TIBIA_WEB_WINDOWS). Edges (spec
  s7.5): the walls' back edges (print-top) rounded TIBIA_EDGE_R, the front face's (bed side) chamfered
  TIBIA_BED_CHAMFER; the seam's own edges stay sharp.
- Joint (spec s11, at TIBIA_JOINT_S): two M3 bolts along the axis at (+x, -y) and (-x, +y), TIBIA_JOINT_BOLT off it,
  through clearance holes in the end block to their nuts in the shank's top block; each head sits on an M3 washer on
  the block's upper face (s 78.8), inside the channel. The shank's locating key stands in a pocket in the block's seam
  face, FIT_SLIP round it. A 2.5 mm L key reaches each head down the channel, its short arm out the open back
  (`joint_key_paths`). `joint_load`: each bolt's share of the seam's loads, and its bearing.
- Cable clip: a zip-tie tunnel through a boss on the idler wall's outer face below the knee. No
  lead runs down the tibia in this layout (the knee STS3215 sits in the femur and its lead stays
  inside the femur); the clip is a tie point beside the knee for anything that does.

Print pose: on the front face, a plane tangent to the hub (TIBIA_HALF_D off the knee axis) through the shank's front
at the seam's level, (bow + half_depth, -TIBIA_JOINT_S) = (22, -85): 6.66 deg off the chord, parallel to the yoke's
lean within 0.06 deg (`bed_angle`), so the yoke's front stands 0.08 mm short of the shank's at the seam. Support-free:
the cheek round ends meet the bed at PRINT_OVERHANG_DEG (TIBIA_KNEE_R), the bearing seat and lip hole get teardrop
roofs toward print-up, the side windows' roofs stand under PRINT_OVERHANG_DEG with teardrop points at their tops, the
front edges' chamfers at it, the key's pocket stands at 45 deg, and the channel is open print-up. Left as on the femur:
the horn hub (resting on the bed along a line), the bridged flats of the teardrop roofs, and the round roofs of the
horizontal holes under PRINT_TEARDROP_MIN_D (horn screws, counterbores, centre hole, the joint bolts' holes). The
shank prints on its own horn-side face (cad.parts.tibia_shank).

Assembly: the shank is bolted on first (its key in the pocket, a washer under each head, the nuts in the shank's
slots) and the foot cap pressed on; then the knee step slides the whole link onto the femur (`insertion_overlaps`).
"""
from __future__ import annotations

import functools
import math
from typing import TYPE_CHECKING, NamedTuple

import numpy as np
from build123d import Align, Axis, Box, Compound, Cylinder, Face, Location, Part, Plane, Polygon, Vector, Wire, extrude

from cad import outline
from cad import params as P
from cad import vendor_parts
from cad.fasteners import bearing_seat, clearance_hole, counterbore, screw_length
from cad.part import BuiltPart, Probe
from cad.paths import hits, path_overlaps, servo_without_centre_screw
from cad.parts import femur as femur_mod
from cad.parts import tibia_shank
from cad.parts.femur import (_EPS, _OVER, _PROBE_FACE, _at, _box, _frame, _teardrop_roof, _xz_prism, _y_dir, _ycyl,
                             pitch_stack)

if TYPE_CHECKING:
    from cad import loads

_FAR = 2 * P.TIBIA_LEN       # keep-out and half-space reach, past every tibia point (not a part dimension)
_FAN_STEP_DEG = 15.0         # keep-out fan polygon step (not a part dimension)
_STEP = 1.0                  # mm: the walls' S-curve, and the edges along it, are sampled at most this far apart in s
_PAST = 0.5                  # mm: the edge cutters reach this far past the faces they meet (not a part dimension)
_ROUND_FACETS = 6            # flats in each TIBIA_EDGE_R round: within 0.02 mm of the arc (not a part dimension)


# --- layout shared with the shank and the foot cap ---

def foot_centre_z() -> float:
    return -(P.TIBIA_LEN - P.FOOT_R)


def shoulder_z() -> float:
    """Where the shank's foot block ends and the spigot starts; the cap's rim butts on it."""
    return foot_centre_z() + P.TIBIA_SPIGOT_L


def bolt_z() -> float:
    """The cap cross-bolt's axis height, mid-way down the spigot's round."""
    return shoulder_z() - P.TIBIA_SPIGOT_L / 2


def _bow(s: float) -> tuple[float, float]:
    """(bow, d bow / ds) at s: see `bow`."""
    s0, s1, lean = P.TIBIA_JOINT_S, P.TIBIA_BOW_END, P.TIBIA_LEAN
    if not 0.0 < s0 < s1 <= -shoulder_z():
        raise ValueError(f"the bow needs 0 < TIBIA_JOINT_S ({s0}) < TIBIA_BOW_END ({s1}) <= the shoulder's s "
                         f"({-shoulder_z()}), so the spigot stays on the knee-foot chord")
    if s <= s0:
        return lean * s / s0, lean / s0
    if s >= s1:
        return 0.0, 0.0
    L = s1 - s0                                                 # cubic Hermite in t: (lean, lean / s0) -> (0, 0)
    t, m = (s - s0) / L, lean / s0 * L
    value = lean * (2 * t**3 - 3 * t**2 + 1) + m * (t**3 - 2 * t**2 + t)
    slope = lean * (6 * t**2 - 6 * t) + m * (3 * t**2 - 4 * t + 1)
    return value, slope / L


def bow(s: float) -> float:
    """mm out (+x) of the tibia's axis from the knee-foot chord, s along the chord from the knee (spec s7.2, the
    user's pick 2026-12-03: one sweep). The yoke leans straight, TIBIA_LEAN * s / TIBIA_JOINT_S, to the seam; one cubic
    Hermite carries on from there (TIBIA_LEAN, the lean's slope) back to the chord at TIBIA_BOW_END (0, slope 0),
    peaking at about 10.4 mm at s 91; 0 beyond. C1 everywhere. Reads params on every call. Raises ValueError unless
    0 < TIBIA_JOINT_S < TIBIA_BOW_END <= the shoulder's s, so the spigot stays on the chord."""
    return _bow(s)[0]


def axis_point(s: float) -> Vector:
    """The tibia's bowed axis at s, tibia frame."""
    return Vector(bow(s), 0.0, -s)


def axis_tangent(s: float) -> Vector:
    """The axis's unit tangent at s, toward the foot."""
    return Vector(_bow(s)[1], 0.0, -1.0).normalized()


def _normal(s: float) -> Vector:
    """Section s's +x: square to the axis, in the leg plane, toward the front."""
    t = axis_tangent(s)
    return Vector(-t.Z, 0.0, t.X)


@functools.cache
def bed_angle() -> float:
    """The front face (print bed): outward normal (cos a, 0, sin a), a in rad from +x toward +z. The plane stands
    TIBIA_HALF_D off the knee axis (tangent to the hub) and passes (bow + the shank's half depth, -s) at TIBIA_JOINT_S,
    (22, -85): parallel to the yoke's lean within 0.06 deg."""
    s = P.TIBIA_JOINT_S
    qx, qz = bow(s) + tibia_shank.half_depth(s), -s
    return math.atan2(qz, qx) + math.acos(P.TIBIA_HALF_D / math.hypot(qx, qz))


def front_x(z: float, dist: float = P.TIBIA_HALF_D) -> float:
    """x at height z of the plane parallel to the front face, `dist` off the knee axis."""
    a = bed_angle()
    return (dist - math.sin(a) * z) / math.cos(a)


def back_dist() -> float:
    """The back face's distance from the knee axis along the front face's normal (negative: behind it): the front
    face's parallel through the shank's back at the seam, so the two are flush there."""
    s, a = P.TIBIA_JOINT_S, bed_angle()
    q = axis_point(s) - _normal(s) * tibia_shank.half_depth(s)
    return q.X * math.cos(a) + q.Z * math.sin(a)


def section_faces(s: float) -> tuple[float, float]:
    """(front, back): where the front face and the back face cross section s, along its +x from the axis (the yoke's
    sections, up to the seam)."""
    a, p, n = bed_angle(), axis_point(s), _normal(s)
    along = n.X * math.cos(a) + n.Z * math.sin(a)
    at = p.X * math.cos(a) + p.Z * math.sin(a)
    return (P.TIBIA_HALF_D - at) / along, (back_dist() - at) / along


def wall_taper_z() -> float:
    """Where the femur's flank, at TIBIA_FOLD_DEG and PITCH_CLEVIS_CLEAR off, leaves the back face
    (x = -TIBIA_HALF_D; the yoke's back face leans in from there, so it clears it sooner): above it the walls stay on
    the cheek planes, outside the femur."""
    a = math.radians(P.TIBIA_FOLD_DEG)
    half = P.FEMUR_HALF_H + P.PITCH_CLEVIS_CLEAR
    return -(half + P.TIBIA_HALF_D * math.cos(a)) / math.sin(a)


def _cheek_faces() -> tuple[float, float, float, float]:
    """Tibia y of the horn cheek's outer and inner faces and the idler cheek's inner and outer faces."""
    s = pitch_stack(P.STS3215_GEOM)
    y = lambda v: _at(_knee_servo(), 0, 0, v).Y                          # noqa: E731
    return y(s.horn_cheek_out), y(s.horn_cheek_in), y(s.idler_cheek_in), y(s.idler_cheek_out)


def wall_half_width(s: float) -> float:
    """|y| of the side walls' outer faces at s, the same both sides: on the cheek planes, TIBIA_WALL_T outside the
    cheeks' inner faces (the idler's, 0.15 the wider), down to -wall_taper_z(); then a cubic Hermite S-curve to the
    shank's half width at the seam, slope 0 at the cheek plane and the shank's taper slope at the seam, so the outline
    is tangent at both ends (spec s7.2); the shank's beyond."""
    _, h_in, i_in, _ = _cheek_faces()
    w0 = max(P.TIBIA_WALL_T - h_in, i_in + P.TIBIA_WALL_T)
    s0, s1 = -wall_taper_z(), P.TIBIA_JOINT_S
    if s <= s0:
        return w0
    if s >= s1:
        return tibia_shank.half_width(s)
    L, t = s1 - s0, (s - s0) / (s1 - s0)
    m1 = -tibia_shank._bed_slope()                                       # the shank's half width's slope
    return w0 * (2 * t**3 - 3 * t**2 + 1) + tibia_shank.half_width(s1) * (3 * t**2 - 2 * t**3) + m1 * L * (t**3 - t**2)


def end_block() -> tuple[float, float]:
    """The s span of the yoke's solid end block: its upper face, where the joint bolts' washers sit (s 78.8), to the
    seam. TIBIA_END_BLOCK is 6.2 (6.24 along the lean), lightened from 8 for the mass target in Task 6: it leaves
    MIN_WALL between the shank key's pocket floor (key_pocket_depth(), 3.15) and that face, 3.09; build() refuses
    less. The joint bolts stay 16 mm (test_joint_bolts_engage_their_nuts_and_run_clear)."""
    return P.TIBIA_JOINT_S - P.TIBIA_END_BLOCK, P.TIBIA_JOINT_S


def key_pocket_depth() -> float:
    """mm along the axis, the end block's pocket for the shank's key in the seam face: the key's height
    (TIBIA_JOINT_KEY) and half the slip fit."""
    return P.TIBIA_JOINT_KEY[2] + P.FIT_SLIP / 2


@functools.cache
def _knee_servo() -> Location:
    """The knee STS3215's servo frame in the tibia frame at knee 90 (where its horn pattern lines up)."""
    f = femur_mod.build().datums
    p = f["knee_axis"].position
    return Location((-p.X, -p.Y, -p.Z)) * f["tibia_servo"]


# --- shape helpers (tibia frame) ---

def _behind(a: float, dist: float) -> Part:
    """Half-space {p : p . (cos a, 0, sin a) <= dist}, a in rad, as a box _FAR across."""
    box = _box(-_FAR, 0, -_FAR, _FAR, -_FAR, _FAR)
    return Part(box.moved(Location((dist * math.cos(a), 0, dist * math.sin(a)))
                          * Location((0, 0, 0), (0, -math.degrees(a), 0))).wrapped)


def _hole_roof(r: float, y0: float, y1: float) -> Part:
    """Teardrop roof toward print-up for a hole of radius r along y on the knee axis."""
    a = bed_angle()
    ux, uz = -math.cos(a), -math.sin(a)                                  # print-up, tibia (x, z)
    return Part(_teardrop_roof(r, y0, y1).moved(
        Location((0, 0, 0), (0, math.degrees(math.atan2(-ux, -uz)), 0))).wrapped)


# --- the yoke's own frame: its sections are planes square to its straight lean ---

def _lean() -> Location:
    """The yoke's leaning frame in the tibia frame (the same origin): its x along the sections' +x, its y the tibia's,
    its z back up the axis, so section s lies at its z = _zl(s)."""
    t = axis_tangent(0.0)
    return Location((0, 0, 0), (0, -math.degrees(math.atan2(t.X, -t.Z)), 0))


def _zl(s: float) -> float:
    """The leaning frame's z of section s (up to the seam: the lean is straight)."""
    return -s * math.hypot(1.0, P.TIBIA_LEAN / P.TIBIA_JOINT_S)


def _lean_yz_prism(pts: list[tuple[float, float]], x0: float, x1: float) -> Part:
    """A polygon of (y, z) points in the leaning frame, extruded along its x from x0 to x1, in the tibia frame."""
    area2 = sum(a[0] * b[1] - b[0] * a[1] for a, b in zip(pts, pts[1:] + pts[:1]))
    face = Polygon(*(pts if area2 > 0 else pts[::-1]), align=None).moved(_frame((x0, 0, 0), (1, 0, 0), (0, 1, 0)))
    return Part(extrude(face, amount=x1 - x0, dir=(1, 0, 0)).moved(_lean()).wrapped)


def _wall_samples(s_lo: float, s_hi: float) -> list[float]:
    """s_lo, s_hi and the S-curve's points between them: its ends and at most _STEP apart (the walls run straight on
    the cheek planes above it)."""
    s0, s1 = -wall_taper_z(), P.TIBIA_JOINT_S
    n = math.ceil((s1 - s0) / _STEP - 1e-9)
    grid = [s0 + (s1 - s0) * i / n for i in range(n + 1)]
    return [s_lo] + [g for g in grid if s_lo + outline.TINY < g < s_hi - outline.TINY] + [s_hi]


def _edge_cutters() -> Part:
    """Cutters for the long edges (spec s7.5) along the walls' sections from above the knee to past the seam (OCCT's
    fillet and chamfer fail on the walls' polyline of edges): the front face's two (bed side) chamfered
    TIBIA_BED_CHAMFER at 45 deg, the back face's two (print-top) rounded TIBIA_EDGE_R in _ROUND_FACETS flats. Each
    section's profile is the last one's moved, so between two sections a cutter is a prism of planar faces (a loft's
    B-spline faces stall the stiffness sections' skin offsets). Taken off the walls before the cheeks go on, so they
    stop where the cheeks' round ends start."""
    c, r, out = P.TIBIA_BED_CHAMFER, P.TIBIA_EDGE_R, []
    chamfer = [(_PAST, -c - _PAST), (-c - _PAST, _PAST), (_PAST, _PAST)]           # (u, y) off the front edge
    arc = [(r - r * math.cos(k * math.pi / 2 / _ROUND_FACETS), r * math.sin(k * math.pi / 2 / _ROUND_FACETS) - r)
           for k in range(_ROUND_FACETS + 1)]                                     # (u, y) off the back edge
    round_ = arc + [(r, _PAST), (-_PAST, _PAST), (-_PAST, -r)]
    for side in (1, -1):
        for profile, face in ((chamfer, 0), (round_, 1)):
            corners = []
            for s in _wall_samples(-1.0, P.TIBIA_JOINT_S + 1.0):                  # straight on past the seam
                g = min(s, P.TIBIA_JOINT_S)
                corners.append(Vector(section_faces(g)[face], side * wall_half_width(g), _zl(s)))
            for a, b in zip(corners, corners[1:]):
                pts = [a + Vector(u, side * y, 0.0) for u, y in profile]
                out.append(extrude(Face(Wire.make_polygon(pts, close=True)), amount=(b - a).length, dir=tuple(b - a)))
    return Part(Compound(out).moved(_lean()).wrapped)


def _web_clear_s() -> float:
    """s where what the femur sweeps (`_femur_keepout`) leaves the front web's inner face: the web is whole below it."""
    keep = _femur_keepout(-1.0, 1.0)
    inside = lambda s: keep.is_inside(axis_point(s) + _normal(s) * (section_faces(s)[0] - P.TIBIA_WEB_T))  # noqa: E731
    lo, hi = 0.0, P.TIBIA_WEB_WINDOWS[0][1]
    for _ in range(40):
        lo, hi = ((lo + hi) / 2, hi) if inside((lo + hi) / 2) else (lo, (lo + hi) / 2)
    return hi


def _side_windows() -> dict[int, list[tuple[float, float]]]:
    """Each side wall's window (side -1 the horn wall, +1 the idler), sharp, in the leaning frame's (z, x): a triangle,
    its base on the front frame (MIN_WALL in from the front face) over TIBIA_SIDE_WINDOW, its apex on the back frame
    half-way along. The idler wall's is clipped MIN_WALL below the cable clip's boss."""
    s0, s1 = P.TIBIA_SIDE_WINDOW
    base = min(section_faces(s)[0] for s in (s0, s1)) - P.MIN_WALL
    apex = max(section_faces(s)[1] for s in (s0, s1)) + P.MIN_WALL
    tri = [(_zl(s0), base), (_zl((s0 + s1) / 2), apex), (_zl(s1), base)]
    t = axis_tangent(0.0)
    cos_l, sin_l = -t.Z, t.X                                             # the lean's cos and sin
    z_lim = P.TIBIA_CLIP_Z - P.FEMUR_TIE_SLOT[1] / 2 - 2 * P.MIN_WALL    # tibia z: the boss's bottom less MIN_WALL
    return {-1: tri, 1: outline.clip(tri, (cos_l, sin_l), z_lim)}       # tibia z = x sin + z cos, in the lean frame


def _web_windows() -> list[list[tuple[float, float]]]:
    """The front web's windows, sharp, in the leaning frame's (y, z): inverted triangles over TIBIA_WEB_WINDOWS, the
    base toward the knee as wide as keeps MIN_WALL off the walls' inner faces all the way down, the apex on the axis.
    The first starts MIN_WALL past where the femur's sweep leaves the web, if that is further down."""
    out = []
    for k, (sa, sb) in enumerate(P.TIBIA_WEB_WINDOWS):
        if k == 0:
            sa = max(sa, _web_clear_s() + P.MIN_WALL)
        n = math.ceil((sb - sa) / 0.5)
        frame = lambda s: wall_half_width(s) - P.TIBIA_WALL_T - P.MIN_WALL         # noqa: E731
        b = min(frame(s) * (sb - sa) / (sb - s) for s in (sa + (sb - sa) * i / n for i in range(n)))
        out.append([(-b, _zl(sa)), (b, _zl(sa)), (0.0, _zl(sb))])
    return out


def window_points() -> dict[str, list[Vector]]:
    """A point in each window, tibia frame: its outline's centroid, mid-way through its wall ("sides") or the web
    ("web"). The tibia tests check them open."""
    w, lean = wall_half_width(P.TIBIA_SIDE_WINDOW[0]), _lean()
    sides = [(lean * Location((u, side * (w - P.TIBIA_WALL_T / 2), z))).position
             for side, poly in _side_windows().items() for z, u in [outline.centroid(poly)]]
    web = []
    for poly in _web_windows():
        y, z = outline.centroid(poly)
        s = -z / math.hypot(1.0, P.TIBIA_LEAN / P.TIBIA_JOINT_S)
        web.append((lean * Location((section_faces(s)[0] - P.TIBIA_WEB_T / 2, y, z))).position)
    return {"sides": sides, "web": web}


def _windows() -> Part:
    """The cutters for the windows: the side walls' cut along y through each wall (print-up is the leaning frame's -x,
    so their tops are teardrop points), the web's along x through the web."""
    w, T, r = wall_half_width(0.0), P.TIBIA_WALL_T, P.TIBIA_WINDOW_R
    cuts = []
    for side, poly in _side_windows().items():
        y0 = -(w + 1.0) if side < 0 else w - T - 1.0
        face = outline.window(poly, r, -1.0).moved(Location(Plane(origin=(0, y0, 0), x_dir=(0, 0, 1),
                                                                  z_dir=(0, 1, 0))))
        cuts.append(extrude(face, amount=T + 2.0, dir=(0, 1, 0)))
    fronts = [section_faces(s)[0] for s in (0.0, P.TIBIA_JOINT_S)]
    x0 = min(fronts) - P.TIBIA_WEB_T - 1.0
    for poly in _web_windows():
        face = outline.window(poly, r).moved(Location(Plane(origin=(x0, 0, 0), x_dir=(0, 1, 0), z_dir=(1, 0, 0))))
        cuts.append(extrude(face, amount=max(fronts) + 1.0 - x0, dir=(1, 0, 0)))
    return Part(Compound(cuts).moved(_lean()).wrapped)


def _femur_keepout(y0: float, y1: float) -> Part:
    """What the femur sweeps in the tibia frame over TIBIA_FOLD_DEG .. KNEE_RANGE_DEG[1]: the knee
    end (PITCH_CLEVIS_R round the axis; the femur keeps inside PITCH_CLEVIS_R - PITCH_CLEVIS_CLEAR),
    the fan between the femur's directions at the two range ends, and a flank strip (FEMUR_HALF_H +
    PITCH_CLEVIS_CLEAR either side of its centre line) at each end. y0..y1 across."""
    lo, hi = P.TIBIA_FOLD_DEG, P.KNEE_RANGE_DEG[1]
    half = P.FEMUR_HALF_H + P.PITCH_CLEVIS_CLEAR
    steps = max(2, math.ceil((hi - lo) / _FAN_STEP_DEG))

    def toward_hip(knee_deg):            # femur direction (knee -> hip) in the tibia frame at knee_deg
        k = math.radians(knee_deg)
        return -math.sin(k), -math.cos(k)

    fan = [(0.0, 0.0)] + [tuple(_FAR * c for c in toward_hip(lo + (hi - lo) * i / steps)) for i in range(steps + 1)]
    keep = _xz_prism(fan, y0, y1) + _ycyl(P.PITCH_CLEVIS_R, y0, y1)
    for knee_deg in (lo, hi):            # femur frame at the knee -> tibia frame: turn about y by the sim angle
        strip = _box(-_FAR, 0, y0, y1, -half, half)
        keep += strip.moved(Location((0, 0, 0), (0, knee_deg - 90.0, 0)))
    return keep


@functools.cache
def build() -> BuiltPart:
    if P.KNEE_INSERT_DIR != (0.0, 0.0, 1.0) or P.KNEE_INSERT_DEG != 90.0:
        raise ValueError("the tibia is laid out to slide on from below, hanging straight down")
    g = P.STS3215_GEOM
    s = pitch_stack(g)
    servo = _knee_servo()                                                # knee STS3215 servo frame
    zk = _y_dir(P.KNEE_SERVO_Z_DIR)                                      # servo +z along tibia y (same as femur y)
    y = lambda v: _at(servo, 0, 0, v).Y                                  # noqa: E731  stack -> tibia y
    h, a = P.TIBIA_HALF_D, bed_angle()
    h_out, h_in, i_in, i_out = _cheek_faces()
    T, s_top, s_seam = P.TIBIA_WALL_T, *end_block()
    if not P.PITCH_CLEVIS_R < -wall_taper_z() < s_top:
        raise ValueError("the walls must leave the cheek planes between the knee and the end block")
    if not P.TIBIA_KNEE_R < P.TIBIA_SIDE_WINDOW[0] < P.TIBIA_SIDE_WINDOW[1] < -wall_taper_z():
        raise ValueError("the side windows must sit on the cheek planes, past the cheeks' round ends")
    if not P.TIBIA_WEB_WINDOWS[-1][1] + P.MIN_WALL <= s_top:
        raise ValueError("the web's windows must end MIN_WALL short of the end block")
    if (axis_point(s_seam) - axis_point(s_top)).dot(axis_tangent(s_seam)) < key_pocket_depth() + P.MIN_WALL:
        raise ValueError("the end block must leave MIN_WALL between the key's pocket floor and the washers' face")
    if P.TIBIA_HALF_D * math.sqrt(2) > P.TIBIA_KNEE_R + 1e-9:
        raise ValueError("TIBIA_KNEE_R too small: the cheek round ends would overhang the bed")

    # depth slab: the front face (the print bed) to the back face, parallel to it
    slab = _behind(a, h) - _behind(a, back_dist())

    # --- the walls and the web: the walls' outline in the leaning frame (on the cheek planes, then the S-curve to the
    # seam) less the channel behind the web, open at the back down to the end block; the long edges taken off ---
    ss = _wall_samples(0.0, s_seam)
    w = [wall_half_width(v) for v in ss]
    walls = [(-wi, _zl(v)) for wi, v in zip(w, ss)] + [(wi, _zl(v)) for wi, v in zip(w[::-1], ss[::-1])]
    sc = _wall_samples(0.0, s_top)
    channel = [(-(wall_half_width(v) - T), _zl(v)) for v in sc] + [(wall_half_width(v) - T, _zl(v)) for v in sc[::-1]]
    channel[0], channel[-1] = (channel[0][0], _OVER), (channel[-1][0], _OVER)       # open past the knee
    beam = _lean_yz_prism(walls, -_FAR, _FAR) & slab
    beam -= _lean_yz_prism(channel, -_FAR, _FAR) & _behind(a, h - P.TIBIA_WEB_T)
    beam -= _edge_cutters()

    # --- cheeks: round ends about the knee axis, over the walls' tops ---
    body = (_ycyl(P.TIBIA_KNEE_R, h_out, h_in) + _ycyl(P.TIBIA_KNEE_R, i_in, i_out)) & slab
    body += beam

    # --- cable clip: boss on the idler wall's outer face with a zip-tie tunnel front to back (the boss fills the
    # wall's edges where it stands) ---
    slot_w, slot_h, _ = P.FEMUR_TIE_SLOT
    zt, y_wall = P.TIBIA_CLIP_Z, wall_half_width(0.0)
    if not wall_taper_z() < zt - slot_h / 2 - P.MIN_WALL < zt + slot_h / 2 + P.MIN_WALL < -P.TIBIA_KNEE_R:
        raise ValueError("the cable clip must sit on the straight idler wall below the cheek")
    body += _box(-_FAR, _FAR, y_wall - P.TIBIA_EDGE_R, y_wall + slot_w + P.MIN_WALL,
                 zt - slot_h / 2 - P.MIN_WALL, zt + slot_h / 2 + P.MIN_WALL) & slab

    # --- stay out of the femur's sweep between the cheeks (cheek face to cheek face) ---
    body -= _femur_keepout(h_in, i_in)

    # --- hub on the horn face, after the keep-out (it lives in the femur plate's hole) ---
    body += _ycyl(s.hub_d / 2, y(s.hub_face), y(s.horn_cheek_in))

    # --- knee holes: horn screws and counterbores, centre-screw hole (R19), bearing seat and lip ---
    out = (0.0, float(zk), 0.0)                                          # servo +z: horn cheek outward
    r_bolt = g.horn_bolt_circle / 2
    for k in range(g.horn_bolts):
        ang = math.radians(g.horn_bolt_angle + 360 / g.horn_bolts * k)
        p = _at(servo, r_bolt * math.cos(ang), r_bolt * math.sin(ang), 0)
        body -= _ycyl(P.HORN_SCREW_CLEAR / 2, y(g.horn_h - _EPS), y(s.horn_cheek_out + _OVER), p.X, p.Z)
        cb_depth = s.horn_cheek_out - s.horn_cheek_in + _OVER
        body -= counterbore(cb_depth).moved(_frame((p.X, y(s.horn_cheek_in), p.Z), out))
    body -= _ycyl(s.centre_hole_d / 2, y(g.horn_h - _EPS), y(s.horn_cheek_out + _OVER))
    into = (0.0, -float(zk), 0.0)                                        # servo -z: idler cheek's inner face outward
    seat_y0, seat_y1 = y(s.idler_cheek_in + _EPS), y(s.lip_in)
    body -= bearing_seat(P.BRG_W + _EPS).moved(_frame((0, seat_y0, 0), into))
    body -= _hole_roof((P.BRG_OD + P.FIT_PRESS) / 2, seat_y0, seat_y1)
    lip_y0, lip_y1 = y(s.lip_in + _EPS), y(s.idler_cheek_out - _OVER)
    body -= _ycyl(P.PITCH_LIP_D / 2, lip_y0, lip_y1)
    if P.PITCH_LIP_D >= P.PRINT_TEARDROP_MIN_D:
        body -= _hole_roof(P.PITCH_LIP_D / 2, lip_y0, lip_y1)

    # --- cable clip tunnel, and the windows ---
    body -= _box(-_FAR, _FAR, y_wall, y_wall + slot_w, zt - slot_h / 2, zt + slot_h / 2)
    body -= _windows()

    # --- the joint: each bolt's clearance hole through the end block on the shank's bolt axis, its head on a washer
    # on the block's upper face; the pocket for the shank's key in the seam face, FIT_SLIP round it (its sides stand
    # 45 deg in print) ---
    shank = tibia_shank.build()
    p0, t0, n0 = axis_point(s_seam), axis_tangent(s_seam), _normal(s_seam)
    block = (p0 - axis_point(s_top)).dot(t0)                             # the block's length along the bolts
    bx, by = P.TIBIA_JOINT_BOLT
    heads, grips = [], []
    for (sx, sy), nut in zip(((1, -1), (-1, 1)), shank.nut_pockets[1:]):
        at = p0 + n0 * (sx * bx) + Vector(0.0, sy * by, 0.0)
        if (nut.position - at).cross(t0).length > 1e-6:
            raise ValueError("the yoke's joint bolts must run on the shank's")
        body -= clearance_hole(block + 2 * _OVER).moved(_frame(tuple(at - t0 * (block + _OVER)), tuple(t0)))
        head = at - t0 * (block + P.M3_WASHER_T)                         # on the washer's top
        heads.append(_frame(tuple(head), tuple(t0)))
        grips.append((nut.position - head).dot(t0) - P.M3_NUT_DEPTH)    # head to the nut's seat
    kl, kw, _ = P.TIBIA_JOINT_KEY
    pocket = Box(kl + P.FIT_SLIP, kw + P.FIT_SLIP, key_pocket_depth() + _OVER,
                 align=(Align.CENTER, Align.CENTER, Align.MIN))
    free = (n0 + Vector(0.0, 1.0, 0.0)).normalized()                     # the shank key's long way
    body -= Part(pocket.moved(Location(Plane(origin=tuple(p0 + t0 * _OVER), x_dir=tuple(free),
                                             z_dir=tuple(-t0)))).wrapped)
    screw = screw_length(max(grips))

    solid = Part(body.wrapped)

    # print pose: the front face down on the bed (turn its normal onto -z about y)
    turn = Location((0, 0, 0), (0, math.degrees(a) + 90.0, 0))
    bb = solid.moved(turn).bounding_box()
    print_location = Location((-bb.min.X, -bb.min.Y, -bb.min.Z)) * turn

    datums = {
        "knee_axis": Axis((0, 0, 0), (0, 1, 0)),
        "foot_centre": Vector(0, 0, foot_centre_z()),                    # the link's, on the shank's spigot
        "knee_servo": servo,                                             # knee STS3215 servo frame at knee 90
        "knee_bearing": _frame(_at(servo, 0, 0, s.bearing_centre), tuple(servo.z_axis.direction)),
        "joint_bolts": heads,                                            # on the washers, +z along the bolts
    }
    return BuiltPart(
        name="tibia", solid=solid, material=P.LEG_MATERIAL, print_class="link",
        print_location=print_location, datums=datums,
        screws=[screw, screw], nuts=0, nut_pockets=[], washers=2,
    )


@functools.cache
def link_solid() -> Part:
    """The yoke and the shank fused: the tibia as one solid, for its sections (cad.stiffness) and the knee step."""
    return Part((build().solid + tibia_shank.build().solid).wrapped)


def joint_key_paths() -> list[Part]:
    """Per joint bolt, the room a 2.5 mm L key sweeps to turn it: a HEX_KEY_D round HEX_KEY_ARMS[0] up the bolt's axis
    from its head (inside the channel), and from that arm's end another HEX_KEY_ARMS[1] straight out the back (-x)."""
    r, (arm, short) = P.HEX_KEY_D / 2, P.HEX_KEY_ARMS
    rod = lambda length: Cylinder(r, length, align=(Align.CENTER, Align.CENTER, Align.MIN))   # noqa: E731
    out = []
    for head in build().datums["joint_bolts"]:
        up = -head.z_axis.direction
        end = head.position + up * arm
        out.append(Part((rod(arm).moved(_frame(tuple(head.position), tuple(up)))
                         + rod(short).moved(_frame(tuple(end), (-1, 0, 0), (0, 0, 1)))).wrapped))
    return out


class JointLoad(NamedTuple):
    bolt_n: float             # N, the most loaded bolt's tension
    nut_bearing_mpa: float    # its nut on the shank: the hex (M3_NUT_S) less the hole
    head_bearing_mpa: float   # its washer on the yoke's end block: the round (M3_WASHER_OD) less the hole


def joint_load(case: loads.LoadCase) -> JointLoad:
    """The joint's bolts under the case, at the seam (s TIBIA_JOINT_S on the bowed axis): each takes |m_in| /
    (2 TIBIA_JOINT_BOLT[0]) + |m_lat| / (2 TIBIA_JOINT_BOLT[1]) + |axial| / 2, the two bolts taken as the couple for
    both moments (conservative: the seam's far edge is the real one); the bearing under its nut and its washer, both
    along the layers in both print poses."""
    from cad import loads, stiffness                    # they import this module
    p, e = stiffness.link_point(case.stance, "tibia", P.TIBIA_JOINT_S)
    force = np.array(case.force)
    m_in, m_lat, _ = stiffness.section_loads(p, e, loads.leg_plane(case.stance).contact, force, case.lateral)
    bx, by = P.TIBIA_JOINT_BOLT
    n = abs(m_in) / (2 * bx) + abs(m_lat) / (2 * by) + abs(float(force @ e)) / 2
    hole = math.pi * P.M3_CLEAR**2 / 4
    return JointLoad(n, n / (math.sqrt(3) / 2 * P.M3_NUT_S**2 - hole), n / (math.pi * P.M3_WASHER_OD**2 / 4 - hole))


def lip_probes() -> list[Probe]:
    """R17: the knee idler cheek seats the 623 behind a MIN_WALL lip: material in the lip ring (servo -y = tibia +z,
    away from the roof), the lip's hole, the seat and the cheek's open side toward the femur open. The tibia tests
    and cad.checks.run_all check them."""
    s, loc = pitch_stack(P.STS3215_GEOM), build().datums["knee_servo"]
    r = (P.PITCH_LIP_D / 2 + (P.BRG_OD + P.FIT_PRESS) / 2) / 2
    out = []
    for z in (s.lip_in - _PROBE_FACE, s.idler_cheek_out + _PROBE_FACE):
        out += [Probe(f"lip at {z:.2f}", _at(loc, 0, -r, z), True),
                Probe(f"lip hole at {z:.2f}", _at(loc, 0, 0, z), False)]
    return out + [Probe("bearing seat", _at(loc, 0, -r, s.lip_in + _PROBE_FACE), False),
                  Probe("open toward the femur", _at(loc, 0, -r, s.idler_cheek_in + _PROBE_FACE), False)]


def wall_probes() -> list[Probe]:
    """Every MIN_WALL probe of the tibia."""
    return lip_probes()


def insertion_overlaps(shift: float) -> list[tuple[float, int, float]]:
    """R19 (b), R22: the tibia link (the yoke, the shank bolted on and the cap pressed on), at KNEE_INSERT_DEG, slides
    along KNEE_INSERT_DIR from clear of the femur to seated, shifted `shift` along the knee axis (within half of
    PITCH_ASSY_CLEAR either way): path_overlaps against the femur and the knee STS3215 (horn on; its centre screw goes
    in last). The tibia tests and cad.checks.run_all call it."""
    from cad.parts import foot_cap                       # it imports this module
    femur = femur_mod.build()
    sim = P.KNEE_INSERT_DEG - 90.0
    rider = Part(Compound([link_solid(), foot_cap.build().solid]).wrapped).moved(
        Location((P.FEMUR_LEN, shift, 0)) * Location((0, 0, 0), (0, -sim, 0)))
    servo = servo_without_centre_screw(vendor_parts.load("sts3215").solid, P.STS3215_GEOM)
    return path_overlaps(rider, [femur.solid, servo.moved(femur.datums["tibia_servo"])], P.KNEE_INSERT_DIR)


def knee_posed(solid, knee_deg: float, shift: float = 0.0):
    """A tibia-frame solid in the femur frame at knee angle knee_deg (brief convention): the tibia turns about -y by
    the sim angle knee_deg - 90 (zero hangs along -z), shifted `shift` along the knee axis."""
    return solid.moved(Location((P.FEMUR_LEN, shift, 0)) * Location((0, 0, 0), (0, -(knee_deg - 90.0), 0)))


def femur_end_overlaps(knee_deg: float) -> list[tuple[str, str, float]]:
    """(part, solid, volume) where a solid of the tibia link (cad.leg.link_solids: the yoke, the shank, the cap),
    posed at knee_deg, overlaps one of the femur link's (the femur, the knee STS3215) by more than COLLISION_VOL (R26:
    both ends of KNEE_RANGE_DEG among the poses; the tibia tests sweep 30..160 every 10 deg and the gait's deepest
    fold, run_all KNEE_RANGE_DEG every JOINT_SWEEP_STEP_DEG[1]). The links' solids are read at each call."""
    from cad import leg                                  # it imports this module
    links = leg.link_solids()
    out = []
    for label, solid in links["tibia"]:
        posed = knee_posed(solid, knee_deg)
        out += [(label, name, round(v, 3)) for name, other in links["femur"]
                if (v := hits(posed, other)) > P.COLLISION_VOL]
    return out


def flank_probes() -> list[Probe]:
    """Between its cheeks the tibia stays PITCH_CLEVIS_CLEAR off the femur's flank (FEMUR_HALF_H either side of its
    centre line) at TIBIA_FOLD_DEG, all along the femur: points of that zone, in the tibia frame, hold no tibia."""
    to_tibia = Location((0, 0, 0), (0, P.TIBIA_FOLD_DEG - 90.0, 0))   # femur frame at the knee -> tibia
    flank = P.FEMUR_HALF_H + P.PITCH_CLEVIS_CLEAR - 0.2
    return [Probe(f"off the femur's flank at x {x}, y {y:g}, z {z:.2f}", (to_tibia * Location((x, y, z))).position,
                  False)
            for x in range(-int(P.FEMUR_LEN), 0, 5) for y in (-20.0, 0.0, 20.0) for z in (-flank, 0.0)]
