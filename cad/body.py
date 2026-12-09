"""The body: two ASA plates sandwiching the six coxa STS3215s, the walls between them hung from the top
one (the closed box, cad.body_walls), the hip mounts, the arm pad and the battery bay; the body side of each
coxa lead's yaw crossing.

    python -m cad.body [--out DIR]    renders the bare body (iso, top, front; also with its cable keep-outs)
                                      into DIR/renders (default cad/out) and prints each part's size and mass

Body frame: x forward, y left, z up, origin at the body centre, z = 0 at the femur axes. Each leg's
frame (`hip_location`) is the sim's leg mount (hexapod.config.leg_mounts, metres -> mm): its origin on
the hip yaw axis at z = 0, x along the leg's outward direction. In it the coxa bracket's frame is
the leg frame at zero yaw, so the bracket's datums (`coxa_servo`, `coxa_axle`, ...) place the yaw
joint's body-fixed parts.

Plates (`plate_outline`, one sheet each, inside the bed): the rectangle through the hips, a slim lobe
round each hip (`hip_nose`: a collar of BODY_HIP_COLLAR_R round the hip axis and a tab round the coxa
lead's tie, `hip_tie_tab`, and one round the coxa plug window, `plug_window` grown by BODY_PLUG_WINDOW_WALL, their
concave corners rounded to BODY_LOBE_FILLET_R; no fan over the lead's slack loop since 2026-12-04, and the window's
tab since then, so the lobe that holds the coxa idler axle joins the plate on both sides of the window; `hip_keep`
follows it), a tab ahead of the front hips for the arm pad and a
tongue behind the rear hips for the battery bay's floor, less every leg's swept footprint (the bracket
and STS3250 between the plates, the femur near the hip and its hip loop; plan view, over
COXA_RANGE_DEG, grown by BODY_LEG_CLEAR). Nothing of the plates stands proud where a bracket's horn
arm or idler arm sweeps over or under them (`under_horn_arm`).

Coxa lead (R25; the chain runs body -> coxa STS3215 -> STS3250 -> knee STS3215). The coxa STS3215's
connector faces down onto the bottom plate, so both its plugs go on from below through a window in
the plate (`keep_out_parts`, leg frame moved to each hip):
- plug 0 carries the coxa lead: it turns in the window, runs out along the servo's -y flank
  (COXA_LEAD_Y, the side the spine carries it on) on the plate's top, is tied there through the plate
  past the servo's near end (COXA_LEAD_TIE_X, the strap flush in the plate's underside), and rises
  into a slack loop: the annular sector COXA_LOOP_R x COXA_LOOP_DEG at the plates' height, outside the
  coxa servo and inside the spine's sweep. The plates don't cover it (no fan, the user's choice of
  2026-12-04): the slack hangs free between this tie and the spine's zip ties (COXA_TIE_Z). On the bracket
  the lead comes up the spine's inner face to z 30.75 (cad.leg "coxa_lead"); `coxa_lead_exit` is its run
  off the spine into the loop, moving with the bracket. Nothing of the body enters the loop, and the
  bracket never does (it stays outside COXA_SPINE_X), so the lead's slack has the whole sector over the
  coxa range.
- plug 1 carries the body's bus lead: it runs inward in a groove under the servo to BODY_LEAD_EXIT_X,
  where it rises into the body; from there (`deck_lead_route`) it runs on edge along the floor to a riser,
  up through the top plate (the window by the centre for the middle legs, an opening the plug passes on the
  side strips for the corner legs), under the deck to where the six gather (BODY_LEAD_GATHER_Y), and as one
  bundle up through a notch in the deck's front edge to the legs' URT-2's ports on the deck.

Components (Task 12, COMPONENT_POS): the battery on its rail on the bay floor with its latch and its XT60s
(`battery_location`, moving with battery_x), the BNO085 and the fuse on the floor, the deck on posts over the
top plate carrying the Jetson in its case (the kit in the deck's recess, the case's cover a body solid: the user's
mesh, or a stand-in without it, cad.jetson_case) and the two URT-2 bus adapters beside it (the arm's on the adapter
frame over the legs'), with the power board (PDB) and the Jetson's ideal diode with its capacitor hung under it.
`component_keep_outs` reserves the room to plug both URT-2s' ports, the Jetson's ports and the PDB's XT60, the air
over the Jetson and the bus leads' runs. `leg_max_z` is the legs' highest point over the
gait. (The lidar and its mast came off 2026-12-04.)

Task 12's checks live here too (`component_overlaps`, `battery_slide_hits`, `xt60_reach_hits`, `airflow_hits`,
`arm_keepout_hits`): its tests and cad.checks.run_all call them. So do
the final review's: the pack's way out past the rear legs (`battery_leg_slide_hits`, `battery_leg_slide_limit`),
the measured BATT_REAR_LIMIT_X (`rear_limit_x`) and the COMPONENT_POS rules (`component_pos_targets`).
`body_parts` gives each body solid with its placement, unplaced, for the whole robot's sweeps (cad.checks).
"""
from __future__ import annotations

import argparse
import functools
import math
from pathlib import Path
from typing import NamedTuple, Sequence

import numpy as np
from build123d import Align, Box, Cylinder, Face, Kind, Location, Part, Shape, Vector, Wire, extrude, offset
from OCP.BRepOffsetAPI import BRepOffsetAPI_MakeOffset
from OCP.GeomAbs import GeomAbs_JoinType
from OCP.TopAbs import TopAbs_WIRE
from OCP.TopExp import TopExp_Explorer
from OCP.TopoDS import TopoDS

from cad import params as P
from cad import vendor_parts
from cad.leg import KeepOut, _overlap, _plug_boxes, _ribbon
from cad.leg import keep_out_parts as leg_keep_out_parts
from cad.leg import keep_outs as leg_keep_outs
from cad.leg import posed as leg_posed
from cad.parts import coxa_bracket
from cad.parts import femur as femur_mod
from cad.parts.femur import _at, _box, pitch_stack
from cad.part import Probe, probe_misses
from cad.paths import path_overlaps, servo_without_centre_screw
from hexapod.config import LEG_NAMES, GaitParams, RobotConfig, leg_mounts
from hexapod.kinematics import leg_ik

_ARC_STEP = 1.0     # deg between the vertices of arcs drawn as polygons (not a part dimension)
_MIN_WINDOW = 400.0  # mm^2: smaller leftovers of a plate's window layout stay solid (not a part dimension)
_FRAME_TOL = 1e-6  # mm (and unit-vector length): frames that should coincide (not a part dimension)
_REACH = 100.0      # mm: a check box's reach past the parts it checks (not a part dimension)
_PLUG_RISE, _PLUG_STEP = 30, 2   # mm: a lead's plug is fed up through the top plate this far, this much at a time
_LOOP_STEP_DEG = 5.0  # the coxa lead's loop is checked at every this many deg of yaw (not a part dimension)
WALL_SAMPLE_PAST = 1.0  # mm: a wall's thickness is sampled this far past its faces (not a part dimension)


# --- frames and heights ---

@functools.cache
def _mounts() -> dict:
    return {m.name: m for m in leg_mounts(RobotConfig(mass_props=None))}


def hip_location(leg: str) -> Location:
    """The leg frame in the body frame: hip xy, z = 0, turned by the leg's yaw."""
    m = _mounts()[leg]
    return Location((m.hip_xy[0] * 1000.0, m.hip_xy[1] * 1000.0, 0.0), (0.0, 0.0, math.degrees(m.yaw)))


def coxa_servo_location(leg: str) -> Location:
    """The coxa STS3215's servo frame in the body frame (body-fixed; its output axis is the hip axis)."""
    return hip_location(leg) * coxa_bracket.build().datums["coxa_servo"]


def bottom_z() -> tuple[float, float]:
    """The bottom plate's underside and top: the yaw stack's holder arm, z -11.85 .. -4.85."""
    s = pitch_stack(P.STS3215_GEOM)
    return P.COXA_SERVO_Z + s.arm_out, P.COXA_SERVO_Z + s.arm_in


def top_z() -> tuple[float, float]:
    """The top plate's underside and top: the yaw stack's holder plate on the coxa housing, z 33.15 .. 37.15."""
    s = pitch_stack(P.STS3215_GEOM)
    return P.COXA_SERVO_Z, P.COXA_SERVO_Z + s.plate_out


class WallLine(NamedTuple):
    """A wall between the plates, for the body's shell model (cad.body_stiffness): its mid-line in plan from a to b,
    the half-width to sample its thickness across, and the body_solids() label of the solid that holds it."""
    name: str
    a: tuple[float, float]
    b: tuple[float, float]
    half: float
    label: str


def wall_lines() -> list[WallLine]:
    """The walls between the plates: each of cad.body_walls.walls() along its centre line end to end, held by the top
    plate's solid ("body_top"), sampled WALL_SAMPLE_PAST past its faces (a WallLine's half is BODY_WALL_T / 2 +
    WALL_SAMPLE_PAST, BR13), named by its footprint."""
    from cad import body_walls                                         # it imports this module
    half = P.BODY_WALL_T / 2 + WALL_SAMPLE_PAST
    out = []
    for w in body_walls.walls():
        a, b = ((w.x0, w.line), (w.x1, w.line)) if w.along_x else ((w.line, w.y0), (w.line, w.y1))
        out.append(WallLine(f"{w.name} x {w.x0:g}..{w.x1:g} y {w.y0:g}..{w.y1:g}", a, b, half, "body_top"))
    return out


# --- plan view: the plates' outline and the legs' sweeps ---

def _polygon(pts) -> Face:
    return Face(Wire.make_polygon([Vector(x, y, 0.0) for x, y in pts], close=True))


def _rect(x0: float, x1: float, y0: float, y1: float) -> Face:
    return _polygon([(x0, y0), (x1, y0), (x1, y1), (x0, y1)])


def _disc(r: float, x: float = 0.0, y: float = 0.0) -> Face:
    return Face(Wire.make_circle(r)).moved(Location((x, y, 0.0)))


def _sector(r0: float, r1: float, deg0: float, deg1: float) -> Face:
    """Annular sector about the origin, r0..r1, deg0..deg1 from +x."""
    n = max(2, math.ceil((deg1 - deg0) / _ARC_STEP))
    a = [math.radians(deg0 + (deg1 - deg0) * k / n) for k in range(n + 1)]
    return _polygon([(r1 * math.cos(t), r1 * math.sin(t)) for t in a] +
                    [(r0 * math.cos(t), r0 * math.sin(t)) for t in reversed(a)])


def _swept(a: float, b: float, c: float, d: float, deg0: float, deg1: float) -> Face:
    """Plan region a rectangle [a, b] x [c, d] (a > 0, c < 0 < d) covers turning about the origin from
    deg0 to deg1. At radius r its points span the angles -asin(min(-c, sqrt(r^2 - a^2)) / r) ..
    asin(min(d, sqrt(r^2 - a^2)) / r) (out to its far corners); the turn widens that by deg0 .. deg1."""
    r_up, r_lo = math.hypot(b, d), math.hypot(b, c)
    r_max = max(r_up, r_lo)

    def top(r):        # largest angle of a rectangle point at radius r
        if r <= r_up:
            return math.asin(min(d, math.sqrt(max(0.0, r * r - a * a))) / r)
        return -math.asin(min(1.0, math.sqrt(max(0.0, r * r - b * b)) / r))

    def bottom(r):     # smallest
        if r <= r_lo:
            return -math.asin(min(-c, math.sqrt(max(0.0, r * r - a * a))) / r)
        return math.asin(min(1.0, math.sqrt(max(0.0, r * r - b * b)) / r))

    n = math.ceil((r_max - a) / 0.5)
    rs = [a + (r_max - a) * i / n for i in range(n + 1)]
    t0, t1 = math.radians(deg0), math.radians(deg1)
    up = [(r, t1 + top(r)) for r in rs]
    lo = [(r, t0 + bottom(r)) for r in rs]
    m = max(2, math.ceil((deg1 - deg0) / _ARC_STEP))
    outer = [(r_max, up[-1][1] + (lo[-1][1] - up[-1][1]) * k / m) for k in range(1, m)]
    inner = [(a, t0 + (t1 - t0) * k / m) for k in range(1, m)]
    pts = up + outer + lo[::-1] + inner
    return _polygon([(r * math.cos(t), r * math.sin(t)) for r, t in pts])


@functools.cache
def leg_footprints() -> tuple[tuple[float, float, float, float], ...]:
    """Plan rectangles (coxa frame, [x0, x1] x [y0, y1], grown by BODY_LEG_CLEAR) of what a leg puts
    where the plates are: the bracket and STS3250 from the spine's inner face out (its arms pass over
    and under the plates), and the femur near the hip with the knee lead's hip loop (the femur turns
    about its axis, so behind it the femur reaches as far as its bounding box's corner)."""
    g = P.BODY_LEG_CLEAR
    bracket = coxa_bracket.build()
    bb = bracket.solid.bounding_box()
    sb = vendor_parts.load("sts3250").solid.moved(bracket.datums["femur_servo"]).bounding_box()
    fb = femur_mod.build().solid.bounding_box()
    r_back = math.hypot(fb.min.X, max(-fb.min.Z, fb.max.Z))
    loop = next(k for k in leg_keep_out_parts() if k.name == "hip_loop").shape.bounding_box()
    return ((P.COXA_SPINE_X - g, max(bb.max.X, sb.max.X) + g, min(bb.min.Y, sb.min.Y) - g, max(bb.max.Y, sb.max.Y) + g),
            (P.COXA_LEN - r_back - g, P.COXA_LEN + fb.max.X + g, min(fb.min.Y, loop.min.Y) - g, fb.max.Y + g))


@functools.cache
def leg_sweep() -> Face:
    """Every leg's footprints swept over COXA_RANGE_DEG, in the body frame."""
    lo, hi = P.COXA_RANGE_DEG
    faces = [_swept(*r, lo, hi).moved(hip_location(n)) for n in LEG_NAMES for r in leg_footprints()]
    out = faces[0]
    for f in faces[1:]:
        out = out.fuse(f)
    return out


def faces(shapes) -> list[Face]:
    """The faces of a 2D boolean's result (it returns a Face or a list of them), slivers dropped."""
    if shapes is None:                                                 # nothing left
        return []
    return [f for f in ([shapes] if isinstance(shapes, Face) else shapes.faces()) if f.area > 1e-6]


def _one(shapes) -> Face:
    """The single face of a 2D boolean's result."""
    faces_ = faces(shapes)
    if len(faces_) != 1:
        raise ValueError(f"a plan shape falls into {len(faces_)} pieces")
    return faces_[0]


def plug_window_xy() -> tuple[float, float, float, float]:
    """The bottom plate's coxa plug window at a hip (leg frame, [x0, x1] x [y0, y1]): BUS_PLUG_WINDOW round the coxa
    STS3215's connector, run out past the servo's -y flank to the coxa lead's line (BUS_CABLE_W / 2 beyond it)."""
    g = P.STS3215_GEOM
    xc = _at(coxa_bracket.build().datums["coxa_servo"], *g.cable_exit).X
    wx, wy = P.BUS_PLUG_WINDOW[0] / 2, P.BUS_PLUG_WINDOW[1] / 2
    return xc - wx, xc + wx, P.COXA_LEAD_Y - P.BUS_CABLE_W / 2, wy


def plug_window() -> Face:
    """The coxa plug window's plan rectangle at a hip (leg frame, `plug_window_xy`)."""
    return _rect(*plug_window_xy())


@functools.cache
def hip_tie_tab() -> Face:
    """The tab a lobe keeps round the coxa lead's body-side tie (leg frame): both slots' rectangle (COXA_LEAD_TIE_X,
    COXA_LEAD_Y, FEMUR_TIE_SLOT) grown by BODY_TIE_TAB_WALL. Its outer slot is past the collar."""
    w, h, off = P.FEMUR_TIE_SLOT
    x, y, m = P.COXA_LEAD_TIE_X, P.COXA_LEAD_Y, P.BODY_TIE_TAB_WALL
    return _rect(x - w / 2 - m, x + w / 2 + m, y - off - h / 2 - m, y + off + h / 2 + m)


@functools.cache
def hip_nose() -> Face:
    """What each plate keeps round a hip (leg frame): a collar of BODY_HIP_COLLAR_R, the coxa lead's tie tab
    (hip_tie_tab) and a tab round the coxa plug window (`plug_window` grown by BODY_PLUG_WINDOW_WALL, square), their
    concave corners rounded to BODY_LOBE_FILLET_R. No fan over the lead's slack loop since 2026-12-04 (the user's
    choice: the lead is zip-tied and its slack hangs free); the window's tab since the same day (the user's call: at
    the corner hips the window met the plates' edge)."""
    w0, w1, v0, v1 = plug_window_xy()
    m = P.BODY_PLUG_WINDOW_WALL
    window_tab = _rect(w0 - m, w1 + m, v0 - m, v1 + m)
    nose = _one(_disc(P.BODY_HIP_COLLAR_R).fuse(hip_tie_tab()).fuse(window_tab))
    r = P.BODY_LOBE_FILLET_R
    return _one(offset(_one(offset(nose, amount=r, kind=Kind.ARC)), amount=-r, kind=Kind.ARC))


def outline_with(nose: Face) -> Face:
    """Both plates' plan outline (z = 0) with each hip's lobe a copy of `nose` (leg frame)."""
    hips = [hip_location(n).position for n in LEG_NAMES]
    x0, x1 = min(p.X for p in hips), max(p.X for p in hips)
    y0, y1 = min(p.Y for p in hips), max(p.Y for p in hips)
    base = _rect(x0, x1, y0, y1)
    for n in LEG_NAMES:
        base = base.fuse(nose.moved(hip_location(n)))
    base = base.fuse(_rect(x1, P.BODY_FRONT_X, -P.BODY_FRONT_TAB_Y, P.BODY_FRONT_TAB_Y))
    half_bay = P.BATT_W / 2 + P.BATT_CLEAR
    base = base.fuse(_rect(P.BODY_REAR_X, x0, -half_bay, half_bay))
    trimmed = _one(base.cut(leg_sweep()))
    return _one(trimmed.intersect(_rect(P.BODY_REAR_X, P.BODY_FRONT_X, -P.BODY_HALF_W, P.BODY_HALF_W)))


@functools.cache
def plate_outline() -> Face:
    """Both plates' plan outline (z = 0)."""
    return outline_with(hip_nose())


def edge_wall_problems(part) -> list[str]:
    """Through-cuts of the part's flat (bed) face smaller than _MIN_WINDOW (holes and slots, not lightening windows)
    that lie within MIN_WALL of the plates' outer edge: where each is (body frame), and how far."""
    edge = plate_outline().outer_wire()
    pose = part.print_location
    printed = part.solid.moved(pose)
    z_bed = printed.bounding_box().min.Z
    flat = [f for f in printed.faces() if f.geom_type.name == "PLANE" and f.normal_at().Z < -0.999
            and abs(f.center().Z - z_bed) < 1e-6]
    out = []
    for w in max(flat, key=lambda f: f.area).inner_wires():
        hole = Face(w)
        if hole.area >= _MIN_WINDOW or not _goes_through(printed, hole):
            continue
        w_body = w.moved(pose.inverse())
        w_plan = w_body.moved(Location((0.0, 0.0, -w_body.center().Z)))
        gap = w_plan.distance_to(edge)
        if gap < P.MIN_WALL - 1e-6:
            c = w_plan.center()
            out.append(f"{part.name}: cut at ({c.X:.1f}, {c.Y:.1f}) is {gap:.2f} mm from the edge")
    return out


def _goes_through(solid: Shape, hole: Face) -> bool:
    """Whether the cut whose mouth is `hole` (a face on the solid's lowest plane) leaves the solid's far side too: a
    point of the hole, one layer in from either end, is outside the solid."""
    bb = solid.bounding_box()
    pts = [hole.center()] + [hole.position_at(u / 4, v / 4) for u in range(1, 4) for v in range(1, 4)]
    for p in pts:
        if hole.is_inside(p):
            lo, hi = Vector(p.X, p.Y, bb.min.Z + 0.01), Vector(p.X, p.Y, bb.max.Z - 0.01)
            return not solid.is_inside(lo) and not solid.is_inside(hi)
    return False


def plate_outline_contains(p) -> bool:
    """Whether the point's (x, y) lies on the plates' outline (body frame)."""
    x, y, *_ = tuple(p)
    return plate_outline().is_inside(Vector(x, y, 0.0), 1e-6)


def prism(face, z0: float, z1: float) -> Part:
    """A plan face (or a list of them) extruded from z0 up to z1, whichever way the face's normal points."""
    out = None
    for f in ([face] if isinstance(face, Face) else face):
        p = extrude(f.moved(Location((0.0, 0.0, z0))), amount=z1 - z0, dir=(0.0, 0.0, 1.0))
        out = p if out is None else out + p
    return Part(out.wrapped)


def hip_keep(margin: float, leads: bool) -> Face:
    """Where a plate stays whole at a hip (leg frame), grown by margin: the nose ahead of the hip axis
    (the hub slot and its prongs, the nut slot's channel, the lead's tie) and the coxa servo's footprint with
    its case-screw pads; with leads (the bottom plate), also
    the coxa lead along the servo's flank and the body lead's groove under it."""
    g = P.STS3215_GEOM
    r_pad = P.SERVO_SCREW_CBORE_D / 2 + P.MIN_WALL
    far = min(-h[0] for h in g.case_holes) - r_pad
    near = g.shaft_from_end + P.SERVO_CLEAR
    half = max(abs(h[1]) for h in g.case_holes) + r_pad
    if leads:
        far = min(far, P.BODY_LEAD_EXIT_X - P.BUS_LEAD[1])
        half = max(half, abs(P.COXA_LEAD_Y) + P.BUS_LEAD[0] / 2)
    r = P.COXA_SPINE_X - P.BODY_LEG_CLEAR + margin
    grown = _one(offset(hip_nose(), amount=margin, kind=Kind.ARC))
    nose = grown.intersect(_rect(0.0, r, -r, r))                        # ahead of the hip axis
    return _one(_one(nose).fuse(_rect(far - margin, near + margin, -half - margin, half + margin)))


def cross_webs(width: float) -> list[Face]:
    """Plan strips a plate keeps whole between its lightening windows: along y = 0, and across the middle
    of the free span between the battery bay and the arm pad."""
    x_mid = (P.BATT_BAY_FRONT_X + P.ARM_PAD_X - P.ARM_PAD_HALF) / 2
    return [_rect(P.BODY_REAR_X, P.BODY_FRONT_X, -width / 2, width / 2),
            _rect(x_mid - width / 2, x_mid + width / 2, -P.BODY_HALF_W, P.BODY_HALF_W)]


def windows(sheet: Face, web: float, keep: list[Face]) -> list[Face]:
    """Lightening windows (plan) in a plate's sheet: inside `web` of its edges, outside the keep zones,
    leftovers under _MIN_WINDOW dropped."""
    out = list(offset(sheet, amount=-web, kind=Kind.ARC).faces())
    for k in keep:
        out = [piece for f in out for piece in faces(f.cut(k))]
    return [f for f in out if f.area >= _MIN_WINDOW]


@functools.cache
def hip_core() -> tuple[Face, ...]:
    """Where the bottom plate keeps its full thickness at a hip (leg frame, plan; spec 2026-12-02 section 4): the yaw
    stack's features in it, each grown by BODY_HIP_CORE_MARGIN: the axle's boss and its nut slot (the hex's
    circumcircle) with the channel out along the leg to the plate's edge; the coxa lead's tie slots and the strap's
    channel between them; the plug window; the body lead's groove; the bottom case screws' counterbores. The rest of
    hip_keep is thinned. Its pieces: the case screws' pads stand apart from the rest."""
    from cad.parts import body_servo_pad                               # it imports this module
    servo = coxa_bracket.build().datums["coxa_servo"]
    w0 = plug_window_xy()[0]
    c = P.BUS_CABLE_W / 2
    slot_w, slot_h, off = P.FEMUR_TIE_SLOT
    x, y = P.COXA_LEAD_TIE_X, P.COXA_LEAD_Y
    a = P.M3_NUT_AF / 2
    out = tuple(-k for k in P.COXA_INSERT_DIR)                           # the nut slot's channel, along the leg
    if out != (1.0, 0.0, 0.0):
        raise ValueError("the axle nut's channel is laid out along the leg's +x")
    features = [_disc(max(P.PITCH_SPACER_D / 2, P.M3_NUT_AF / math.sqrt(3))),
                _rect(0.0, P.COXA_SPINE_X + P.BODY_LEG_CLEAR, -a, a),
                _rect(x - slot_w / 2, x + slot_w / 2, y - off - slot_h / 2, y + off + slot_h / 2),
                plug_window(),
                _rect(P.BODY_LEAD_EXIT_X - P.BUS_LEAD[1], w0, -c, c)]
    features += [_disc(P.SERVO_SCREW_CBORE_D / 2, p.X, p.Y)
                 for p in (_at(servo, *h) for h in body_servo_pad.screw_holes())]
    core = None
    for f in features:
        grown = _one(offset(f, amount=P.BODY_HIP_CORE_MARGIN, kind=Kind.ARC))
        core = grown if core is None else core.fuse(grown)
    return tuple(faces(core.clean()))


def isogrid_windows(region: Face, pitch: float, rib: float, fillet: float) -> list[Face]:
    """Isogrid lightening windows (plan) in the region: the equilateral triangles of a lattice fixed in the body frame
    (its vertices at ((i + j / 2) pitch, j pitch sqrt 3 / 2), its own mirror image in y = 0), each `rib` / 2 in from
    its sides (the ribs `rib` wide on the lattice's lines) with its corners rounded to `fillet`, clipped to the region.
    Each clipped piece is opened by `fillet` (`opened`), so every corner the clip leaves is rounded too and the ribs
    only grow; a piece round an island of the region (it would cut it free), or under _MIN_WINDOW, is dropped."""
    h = pitch * math.sqrt(3) / 2
    shrink = rib / 2 + fillet                                          # the sharp triangle's inset, before rounding
    if shrink >= h / 3:
        raise ValueError(f"isogrid: rib {rib:g} and fillet {fillet:g} leave no window in a {pitch:g} triangle")
    bb = region.bounding_box()
    out = []
    for j in range(math.floor(bb.min.Y / h), math.ceil(bb.max.Y / h)):
        for i in range(math.floor(bb.min.X / pitch - j / 2) - 1, math.ceil(bb.max.X / pitch - j / 2) + 1):
            a, b = ((i + j / 2) * pitch, j * h), ((i + 1 + j / 2) * pitch, j * h)
            c, d = ((i + (j + 1) / 2) * pitch, (j + 1) * h), ((i + 1 + (j + 1) / 2) * pitch, (j + 1) * h)
            for tri in ((a, b, c), (b, d, c)):
                cx, cy = sum(p[0] for p in tri) / 3, sum(p[1] for p in tri) / 3
                k = 1 - shrink / (h / 3)                               # the inset triangle, about the centroid
                sharp = _polygon([(cx + k * (px - cx), cy + k * (py - cy)) for px, py in tri])
                cell = _one(offset(sharp, amount=fillet, kind=Kind.ARC))
                out += [g for piece in faces(cell.intersect(region)) if not piece.inner_wires()
                        for g in opened(piece, fillet)]
    return [f for f in out if f.area >= _MIN_WINDOW and not f.inner_wires()]


def _wire_offset(wire: Wire, d: float) -> list[Face]:
    """The faces the closed plan wire's offset by d bounds (round corners; d < 0 in), in as many pieces as it leaves,
    [] if nothing is left. build123d's offset raises alike for nothing left and for a result split into several wires
    (a neck narrower than 2 |d|), so this calls OCCT's offset itself and keeps every wire."""
    w = Face(wire).outer_wire()
    if len(w.edges()) == 1:                                            # OCCT's offset fails on a one-edge wire
        e = w.edges()[0]
        w = Wire([e.trim(0.0, 0.5), e.trim(0.5, 1.0)])
    maker = BRepOffsetAPI_MakeOffset()
    maker.Init(GeomAbs_JoinType.GeomAbs_Arc)
    maker.AddWire(w.wrapped)
    maker.Perform(d)
    if not maker.IsDone():
        return []
    out, found = [], TopExp_Explorer(maker.Shape(), TopAbs_WIRE)
    while found.More():
        w = Wire(TopoDS.Wire(found.Current()))
        if w.is_closed:                    # OCCT leaves a stray open arc round a reflex corner of a piece with no room
            out.append(Face(w))
        found.Next()
    return [f for f in out if f.area > 1e-6]


def opened(face: Face, r: float) -> list[Face]:
    """The plan face opened by r (offset in by r, then out by r): its convex corners rounded to r and every part of it
    narrower than 2 r gone, in as many pieces as that leaves (a neck splits it); [] if nothing is left. Its holes are
    kept, grown by the same opening."""
    pieces = _wire_offset(face.outer_wire(), -r)
    for w in face.inner_wires():
        hole = _one(offset(Face(w), amount=r, kind=Kind.ARC))
        pieces = [g for f in pieces for g in faces(f.cut(hole))]
    return [g for f in pieces for g in faces(offset(f, amount=r, kind=Kind.ARC))]


def window_zones(plate: str) -> dict[str, list[Face]]:
    """The candidate zones for a plate's windows (plan, body frame, both sides; spec 2026-12-02 section 4), in the order
    the stiffness check tries them: "bay floor" (body_bottom only: the bay between the W4s, round and between the
    rail's bolt lines), "noses" (outboard of every cell, round the hips), "tab" (ahead of W2's jog, outside its nose
    sides), "side boxes" (between their walls) and "main box" (body_top only: the bottom plate's keeps its openings and
    the fuse panel). Each is a list of faces drawn from the walls' footprints, out to the plates' bounding square (the
    sheet clips them: `window_region`, with the plate's own rules in its _windows).
    The walls are found by name: W1's and W4's faces (their side box segments are never cut), W5, W6 and W7 (the side
    boxes, never cut). The main box's lines stand on params that keep the uncut box's: BODY_MAIN_BOX_REAR_X (W3's rear
    face), BODY_MAIN_BOX_NOSE_X (the jog's), BODY_FRONT_TAB_Y (the nose sides' outer faces) and BODY_FRONT_X (the front
    wall's), so a wall the search cuts (Task 9c) moves no zone: its windows change only by what they keep off."""
    if plate not in ("body_top", "body_bottom"):
        raise ValueError(f"no window zones for {plate}")
    w: dict[str, list] = {}
    for name, x0, x1, y0, y1, *_ in P.BODY_WALLS:                      # the +y footprints, in BODY_WALLS order
        w.setdefault(name, []).append((x0, x1, y0, y1))
    (_, _, w1y0, w1y1), (_, _, w4y0, w4y1) = w["W1"][0], w["W4"][0]
    (w5x0, _, w5y0, w5y1), (_, w6x1, w6y0, w6y1) = w["W5"][0], w["W6"][0]
    w7f = next(r for r in w["W7"] if r[0] > 0)
    w7r = next(r for r in w["W7"] if r[0] < 0)
    t, rear, nose = P.BODY_WALL_T, P.BODY_MAIN_BOX_REAR_X, P.BODY_MAIN_BOX_NOSE_X
    side0, side1, front = P.BODY_FRONT_TAB_Y - t, P.BODY_FRONT_TAB_Y, P.BODY_FRONT_X - t

    def both(*rects) -> list[Face]:
        return [f for x0, x1, y0, y1 in rects for f in (_rect(x0, x1, y0, y1), _rect(x0, x1, -y1, -y0))]

    def union(pieces: list[Face]):
        out = pieces[0]
        for f in pieces[1:]:
            out = out.fuse(f)
        return out

    main = [_one(_rect(rear + t, nose, -w1y0, w1y0).fuse(_rect(nose, front, -side0, side0)))]
    tab = both((nose + t, P.BODY_FRONT_X, side1, P.BODY_HALF_W))
    cells = union([_rect(rear, nose + t, -w1y1, w1y1), _rect(nose, P.BODY_FRONT_X, -side1, side1),
                   _rect(P.BODY_REAR_X, rear, -w4y1, w4y1)]
                  + both((w7f[0], w6x1, w1y0, w6y1), (w5x0, w7r[1], w4y0, w5y1)) + tab)   # the cells, their walls
    square = _rect(P.BODY_REAR_X, P.BODY_FRONT_X, -P.BODY_HALF_W, P.BODY_HALF_W)
    zones = {"bay floor": [_rect(P.BODY_REAR_X, rear, -w4y0, w4y0)], "noses": faces(square.cut(cells)), "tab": tab,
             "side boxes": both((w7f[1], w6x1, w1y1, w6y0), (w5x0, w7r[0], w4y1, w5y0)), "main box": main}
    drop = "main box" if plate == "body_bottom" else "bay floor"
    return {k: z for k, z in zones.items() if k != drop}


def window_region(zones: list[Face], sheet: Face, edge: float, keep: list[Face], clear: list[Face] = ()) -> list[Face]:
    """Where a plate's windows may go (plan; spec 2026-12-02 section 4, BR37): the zones' union inside the sheet,
    `edge` in from the sheet's edges (the plate's rim rule), MIN_WALL off every keep face (a fixing, an opening, a
    wall; grown round) and off every `clear` face, which carries its own clearance, as is (hip_keep's MIN_WALL), its
    convex corners rounded to BODY_WINDOW_FILLET_R (`opened`) so the region's inside corners are round: hip_keep's
    square corners are its servo footprint's grown square by MIN_WALL, so rounding them by BODY_WINDOW_FILLET_R
    (MIN_WALL) leaves them MIN_WALL round the footprint's corners. One union, so a window may run across the line
    between two zones that are both on."""
    union = zones[0]
    for z in zones[1:]:
        union = union.fuse(z)
    inner = faces(offset(sheet, amount=-edge, kind=Kind.ARC))
    out = [piece for u in faces(union.clean()) for s in inner for piece in faces(u.intersect(s))]
    cuts = [_one(offset(k, amount=P.MIN_WALL, kind=Kind.ARC)) for k in keep]
    cuts += [g for c in clear for g in opened(c, P.BODY_WINDOW_FILLET_R)]
    for c in cuts:
        out = [piece for f in out for piece in faces(f.cut(c))]
    return out


def under_horn_arm(p, margin: float = 0.0) -> bool:
    """Whether the point (x, y in its leg's frame) is within `margin` of where the bracket's horn arm
    (and its idler arm, the same plan near the hip) sweeps over COXA_RANGE_DEG: its round end
    (COXA_ARM_END_R) about the yaw axis or the full-width arm out to the spine's buttress."""
    bb = coxa_bracket.build().solid.bounding_box()
    half_w = max(-bb.min.Y, bb.max.Y) + margin
    x_out = P.COXA_SPINE_X + P.COXA_SPINE_T + P.COXA_SPINE_BRACE + margin
    x, y, *_ = tuple(p)
    if math.hypot(x, y) <= P.COXA_ARM_END_R + margin:
        return True
    lo, hi = P.COXA_RANGE_DEG
    for k in range(int(round((hi - lo) * 2)) + 1):
        a = math.radians(lo + k * 0.5)
        xr, yr = x * math.cos(a) + y * math.sin(a), -x * math.sin(a) + y * math.cos(a)
        if -margin <= xr <= x_out and abs(yr) <= half_w:
            return True
    return False


# --- the coxa lead's yaw crossing (R25) ---

def _lead_route() -> list[tuple[Vector, tuple[float, float, float]]]:
    """The coxa lead from plug 0 to past its tie (leg frame): (point, half-sizes x, y, z)."""
    g = P.STS3215_GEOM
    servo = coxa_bracket.build().datums["coxa_servo"]
    w, t = P.BUS_LEAD
    x, _, z = g.cable_exit
    z_rear = z - P.BUS_PLUG[2]
    p0 = _at(servo, x, P.BUS_PLUG[1] / 2, z_rear)                  # plug 0: servo +y = leg -y
    p1 = _at(servo, x, P.BUS_PLUG[1] / 2, z_rear - P.BUS_LEAD_BEND_R)
    z_top = bottom_z()[1] + t / 2
    p2 = Vector(p1.X, P.COXA_LEAD_Y, p1.Z)
    p3 = Vector(p1.X, P.COXA_LEAD_Y, z_top)
    p4 = Vector(P.COXA_LEAD_TIE_X + P.FEMUR_TIE_SLOT[0], P.COXA_LEAD_Y, z_top)
    return [(p0, (t / 2, w / 2, t / 2)), (p1, (w / 2, w / 2, t / 2)), (p2, (w / 2, t / 2, t / 2)),
            (p3, (w / 2, w / 2, t / 2)), (p4, (t / 2, w / 2, t / 2))]


def _body_lead_route() -> list[tuple[Vector, tuple[float, float, float]]]:
    """The body's bus lead from plug 1 inward to BODY_LEAD_EXIT_X and up out of its groove (leg frame)."""
    g = P.STS3215_GEOM
    servo = coxa_bracket.build().datums["coxa_servo"]
    w, t = P.BUS_LEAD
    x, _, z = g.cable_exit
    z_rear = z - P.BUS_PLUG[2]
    p0 = _at(servo, x, -P.BUS_PLUG[1] / 2, z_rear)                 # plug 1: leg +y
    p1 = _at(servo, x, -P.BUS_PLUG[1] / 2, z_rear - P.BUS_LEAD_BEND_R)
    p2 = Vector(p1.X, 0.0, p1.Z)
    p3 = Vector(P.BODY_LEAD_EXIT_X, 0.0, p1.Z)
    p4 = Vector(P.BODY_LEAD_EXIT_X, 0.0, bottom_z()[1] + w)
    return [(p0, (t / 2, w / 2, t / 2)), (p1, (w / 2, w / 2, t / 2)), (p2, (w / 2, w / 2, t / 2)),
            (p3, (t / 2, w / 2, t / 2)), (p4, (t / 2, w / 2, t / 2))]


def lead_routes() -> dict[str, list[tuple[Vector, tuple[float, float, float]]]]:
    """The body-side lead stations in the leg frame (the plates' windows and grooves follow them)."""
    return {"coxa_lead": _lead_route(), "body_lead": _body_lead_route()}


@functools.cache
def keep_out_parts() -> tuple[KeepOut, ...]:
    """The body's bus-cable keep-outs at every hip, in the body frame; `link` is the leg's name. Per
    hip: the coxa STS3215's two plugs (they may touch only that servo), the coxa lead and the body lead
    (`lead_routes`) and the coxa lead's slack loop (COXA_LOOP_R x COXA_LOOP_DEG at the plates' height, out
    of every leg's sweep; past the collar and the tie tab it is off the plates)."""
    servo = coxa_bracket.build().datums["coxa_servo"]
    z_loop = (bottom_z()[1], top_z()[0])
    sector = _sector(*P.COXA_LOOP_R, *P.COXA_LOOP_DEG)
    out = []
    for n in LEG_NAMES:
        hip = hip_location(n)
        mate = (f"coxa_servo_{n}",)
        for i, box in enumerate(_plug_boxes(servo, P.STS3215_GEOM)):
            out.append(KeepOut(f"{n}_coxa_plug_{i}", n, Part(box.moved(hip).wrapped), mate))
        for name, route in lead_routes().items():
            out.append(KeepOut(f"{n}_{name}", n, Part(_ribbon(route).moved(hip).wrapped), ()))
        loop = _one(sector.moved(hip).cut(leg_sweep()))
        out.append(KeepOut(f"{n}_coxa_loop", n, prism(loop, *z_loop), ()))
    return tuple(out)


@functools.cache
def coxa_lead_exit() -> Part:
    """The coxa lead's run off the bracket spine's inner face into the slack loop, in the coxa frame
    (it moves with the bracket): from the top of the spine run (cad.leg "coxa_lead", at COXA_TIE_Y)
    inward to BUS_LEAD[0] inside the loop's outer radius."""
    w, t = P.BUS_LEAD
    x0 = P.COXA_SPINE_X
    x1 = P.COXA_LOOP_R[1] - w
    z = max(P.COXA_TIE_Z) + P.FEMUR_TIE_SLOT[0]
    return _box(x1, x0, P.COXA_TIE_Y - w / 2, P.COXA_TIE_Y + w / 2, z - t / 2, z + t / 2)


# --- Task 12: the bus leads on to the adapter ---

def _lead_exit(leg: str) -> Vector:
    """Where Task 11's body lead ends, risen out of its groove (body frame)."""
    return (hip_location(leg) * Location(tuple(_body_lead_route()[-1][0]))).position


def _bundle_x() -> tuple[float, float]:
    """The lead bundle's x span in the deck's notch, 0.5 inside its sides."""
    return P.DECK_LEAD_NOTCH[0] + 0.5, P.DECK_FRONT_X - 0.5


def deck_lead_route(leg: str) -> list[tuple[Vector, tuple[float, float, float]]]:
    """The body bus lead from its groove exit to the bundle under the deck's notch (body frame; point, half-sizes
    along x, y, z): on edge along the floor to its riser, up through the top plate to BODY_LEAD_RUN_Z, then flat
    under the deck (the rear legs first run forward to BODY_LEAD_IN_X, ahead of the bay) to BODY_LEAD_GATHER_Y
    and along it into the bundle (`lead_bundle`), which takes it up to the adapter's ports."""
    w, t = P.BUS_LEAD
    p, hip = _lead_exit(leg), hip_location(leg).position
    sy = 1.0 if hip.Y > 0 else -1.0
    z = P.BODY_LEAD_RUN_Z
    on_edge, rising = (w / 2, t / 2, w / 2), (w / 2, t / 2, t / 2)
    if abs(hip.X) < 1e-6:                                # middle legs: in along the floor, up the centre window
        rx, ry = p.X, sy * P.BODY_LEAD_MID_Y
        route = [(p, on_edge)]
    else:                                                # corner legs: into the side box, to the side strip
        rx, ry = math.copysign(P.BODY_LEAD_RISE_X, hip.X), sy * P.BODY_LEAD_RISE_Y
        route = [(p, (t / 2, t / 2, w / 2))]
    route += [(Vector(rx, ry, p.Z), on_edge), (Vector(rx, ry, z), rising)]     # the riser: route[1] .. route[2]
    if hip.X < 0:                                        # rear legs: forward first, ahead of the bay
        rx = P.BODY_LEAD_IN_X
        route.append((Vector(rx, ry, z), (w / 2, w / 2, t / 2)))
    route.append((Vector(rx, P.BODY_LEAD_GATHER_Y, z), (w / 2, w / 2, t / 2)))
    route.append((Vector(sum(_bundle_x()) / 2, P.BODY_LEAD_GATHER_Y, z), (0.0, w / 2, t / 2)))
    return route


def adapter_ports(board: str = "urt2_legs") -> list[Vector]:
    """A URT-2's port centres on its top face (ADAPTER_PORTS, ESTIMATE), body frame: the legs' board's (the default) or
    the arm's ("urt2_arm")."""
    loc = component_location(board) * Location((0.0, 0.0, P.VENDOR[component_part(board)].size[2]))
    return [(loc * Location((px, py, 0.0))).position for px, py in P.ADAPTER_PORTS]


def _port_room(board: str) -> Part:
    """Room over a URT-2's ports to plug the leads in: the plugs (BUS_PLUG, their long side along x) standing
    on its top face, and PLUG_FINGER round them and over them to push them home."""
    ports = adapter_ports(board)
    m, h = P.PLUG_FINGER
    px, py, pz = P.BUS_PLUG
    z0 = ports[0].Z
    return _box(min(p.X for p in ports) - py / 2 - m, max(p.X for p in ports) + py / 2 + m,
                min(p.Y for p in ports) - px / 2 - m, max(p.Y for p in ports) + px / 2 + m, z0, z0 + pz + h)


def lead_bundle() -> Part:
    """The gathered bus leads from BODY_LEAD_GATHER_Y under the deck up through the deck's notch, past the
    adapter's port end, and over to its plugs' tops."""
    t = P.BUS_LEAD[1]
    x0, x1 = _bundle_x()
    y = P.BODY_LEAD_GATHER_Y
    half = (P.DECK_LEAD_NOTCH[2] - P.DECK_LEAD_NOTCH[1]) / 2 - 0.5
    ports = adapter_ports()
    z_top = ports[0].Z + P.BUS_PLUG[2]
    riser = _box(x0, x1, y - half, y + half, P.BODY_LEAD_RUN_Z - t / 2, z_top + t)
    over = _box(min(p.X for p in ports) - P.BUS_PLUG[1] / 2, x1, y - half,
                max(p.Y for p in ports) + P.BUS_PLUG[0] / 2, z_top, z_top + t)
    return Part((riser + over).wrapped)


def lead_plug_through_top(leg: str) -> Part:
    """The lead's far plug (BUS_PLUG, its long side along x) just under the top plate at the leg's riser: the
    top plate is lowered over it in assembly, so it goes up through the plate's window or opening."""
    r = deck_lead_route(leg)[1][0]
    px, py, pz = P.BUS_PLUG
    z1 = top_z()[0] - P.FIT_SLIP
    return _box(r.X - py / 2, r.X + py / 2, r.Y - px / 2, r.Y + px / 2, z1 - pz, z1)


# --- Task 12: placements ---

def battery_location(battery_x: float | None = None) -> Location:
    """The battery frame (the centre of the pack's underside on its rail; the rail and latch are built in it)."""
    x = P.BATT_X if battery_x is None else battery_x
    return Location((x, 0.0, P.COMPONENT_POS["battery"][2]))


def open_latch_location(battery_x: float | None = None) -> Location:
    """Where the battery latch's solid lies swung open (a quarter turn about its pivot, under the pack), at
    battery_x."""
    from cad.parts import battery_latch                  # it imports this module
    return battery_location(battery_x) * battery_latch.open_location()


def open_latch(battery_x: float | None = None) -> Shape:
    """The battery latch swung open, body frame, at battery_x."""
    from cad.parts import battery_latch
    return battery_latch.build().solid.moved(open_latch_location(battery_x))


_ON_BATTERY = ("battery", "xt60")      # COMPONENT_POS entries that move with the pack


def component_location(name: str, battery_x: float | None = None) -> Location:
    """A bought part's VENDOR frame in the body frame (COMPONENT_POS; the pack's parts follow battery_x)."""
    x, y, z, yaw = P.COMPONENT_POS[name]
    if name in _ON_BATTERY and battery_x is not None:
        x += battery_x - P.BATT_X
    return Location((x, y, z), (0.0, 0.0, yaw))


def component_part(name: str) -> str:
    """A COMPONENT_POS name's VENDOR part: its own name, or COMPONENT_PART's (the two URT-2s)."""
    return P.COMPONENT_PART.get(name, name)


def board_holes(board: str) -> list[tuple[float, float]]:
    """A URT-2's four M3 holes (URT2_HOLE_PITCH, centred on the board), body frame (x, y)."""
    loc = component_location(board)
    hx, hy = P.URT2_HOLE_PITCH[0] / 2, P.URT2_HOLE_PITCH[1] / 2
    out = []
    for sx in (-1, 1):
        for sy in (-1, 1):
            p = (loc * Location((sx * hx, sy * hy, 0.0))).position
            out.append((p.X, p.Y))
    return out


def pdb_holes() -> list[tuple[float, float]]:
    """The PDB's four M3 holes (PDB_HOLE_PITCH square, centred on the PDB_BOARD square at its VENDOR frame's -x end,
    away from the XT60PW), body frame (x, y)."""
    loc = component_location("pdb")
    cx, h = -P.VENDOR["pdb"].size[0] / 2 + P.PDB_BOARD / 2, P.PDB_HOLE_PITCH / 2
    out = []
    for sx in (-1, 1):
        for sy in (-1, 1):
            p = (loc * Location((cx + sx * h, sy * h, 0.0))).position
            out.append((p.X, p.Y))
    return out


def urt2_case_gap() -> float:
    """mm from the legs' URT-2's +y edge to the Jetson case's -y face (CASE_OUTER[1] / 2 off CASE_Y)."""
    edge = P.COMPONENT_POS["urt2_legs"][1] + P.VENDOR[component_part("urt2_legs")].size[1] / 2
    return P.CASE_Y - P.CASE_OUTER[1] / 2 - edge


def jetson_air() -> Part:
    """The air over the Jetson's fan face, the case cover's top (its fan window): the cover's plan (CASE_PLAN at
    (CASE_X, CASE_Y)), AIRFLOW_GAP tall from its top (CASE_OUTER[2] over the deck's top, where its rim stands)."""
    z = P.DECK_Z + P.DECK_T + P.CASE_OUTER[2]
    hx, hy = P.CASE_PLAN[0] / 2, P.CASE_PLAN[1] / 2
    return _box(P.CASE_X - hx, P.CASE_X + hx, P.CASE_Y - hy, P.CASE_Y + hy, z, z + P.AIRFLOW_GAP)


@functools.cache
def component_keep_outs() -> tuple[KeepOut, ...]:
    """Task 12's keep-outs (link "body", body frame): the air over the Jetson's fan face (`jetson_air`; the cover
    under it is its mate); the room off its case's port face (+y) to plug its ports (CASE_PORT_SPAN along x, out to
    the deck's edge, the case's height; the cover's ears reach into its ends); the room at the PDB's XT60PW end to
    plug the pack's XT60 in (PDB_PLUG_ROOM); each body bus lead's run from its groove exit (it continues Task 11's
    lead) to the bundle that takes the leads up to the legs' URT-2's ports (leads, bundle and ports are each other's
    mates); the room to plug both URT-2s' ports."""
    out = [KeepOut("jetson_airflow", "body", jetson_air(), ("jetson_cover",))]
    top = P.DECK_Z + P.DECK_T
    ports = _box(P.CASE_X + P.CASE_PORT_SPAN[0], P.CASE_X + P.CASE_PORT_SPAN[1], P.CASE_Y + P.CASE_OUTER[1] / 2,
                 P.DECK_HALF_W, top, top + P.CASE_OUTER[2])
    out.append(KeepOut("jetson_ports", "body", ports, ("jetson", "jetson_cover")))
    pdb = vendor_parts.load("pdb").solid.moved(component_location("pdb")).bounding_box()   # its XT60PW end toward -y
    w, h = P.VENDOR["xt60"].size[:2]                  # the plug: 16 across x, 8 tall
    zc, xc = (pdb.min.Z + pdb.max.Z) / 2, (pdb.min.X + pdb.max.X) / 2
    plug = _box(xc - w / 2, xc + w / 2, pdb.min.Y - P.PDB_PLUG_ROOM, pdb.min.Y, zc - h / 2, zc + h / 2)
    out.append(KeepOut("pdb_plug", "body", plug, ("pdb",)))
    leads = tuple(f"{n}_deck_lead" for n in LEG_NAMES)
    for n in LEG_NAMES:
        mates = (f"{n}_body_lead", "deck_lead_bundle") + tuple(m for m in leads if m != f"{n}_deck_lead")
        out.append(KeepOut(f"{n}_deck_lead", "body", _ribbon(deck_lead_route(n)), mates))
    out.append(KeepOut("deck_lead_bundle", "body", lead_bundle(), leads + ("urt2_legs_ports",)))
    out.append(KeepOut("urt2_legs_ports", "body", _port_room("urt2_legs"), ("urt2_legs", "deck_lead_bundle")))
    out.append(KeepOut("urt2_arm_ports", "body", _port_room("urt2_arm"), ("urt2_arm",)))
    return tuple(out)


# --- Task 12: the legs' height ---

@functools.cache
def gait_angles() -> tuple[tuple[float, float, float], ...]:
    """Every leg pose (sim convention, deg) the gait asks for: at the low, walk and tall heights, at the sim's
    stance reach (GaitParams.stance_reach) and the brief's reaches, each at the stride's ends (+-max_stride / 2
    along and across the leg) and at the top of a step_height step. Angles from hexapod.kinematics.leg_ik."""
    cfg, gait = RobotConfig(mass_props=None), GaitParams()
    half = gait.max_stride * 1000.0 / 2
    step = gait.step_height * 1000.0
    reaches = sorted({round(gait.stance_reach * 1000.0, 6)} |
                     {P.COXA_LEN + r for r in (P.LOW_REACH, P.WALK_REACH, P.TALL_REACH)})
    offsets = ((half, 0.0, 0.0), (-half, 0.0, 0.0), (0.0, half, 0.0), (0.0, -half, 0.0), (0.0, 0.0, step))
    out = []
    for h in (P.LOW_HEIGHT, P.WALK_HEIGHT, P.TALL_HEIGHT):
        for r in reaches:
            for dx, dy, lift in offsets:
                angles, ok = leg_ik(np.array([r + dx, dy, -h + P.FOOT_R + lift]) / 1000.0, cfg)
                if not ok:
                    raise ValueError(f"the gait's foot at reach {r}, height {h} ({dx}, {dy}, {lift}) is out of reach")
                out.append(tuple(math.degrees(a) for a in angles))
    return tuple(out)


@functools.cache
def leg_max_z() -> float:
    """The highest point of a leg (its parts and bus-cable keep-outs, body z) over the gait (`gait_angles`); the
    coxa's yaw doesn't change a height."""
    top = -math.inf
    for deg in gait_angles():
        top = max([top] + [s.bounding_box().max.Z for _, s in leg_posed(deg)] +
                  [k.bounding_box().max.Z for k in leg_keep_outs(deg)])
    return top


# --- the assembled body ---

def body_parts(battery_x: float | None = None) -> list[tuple[str, Shape, Location | None, str]]:
    """(label, solid, placement, kind) for every body solid: the part's own solid (a printed part's build frame, a
    bought part's VENDOR frame, the Jetson case's cover in the case frame: the user's mesh or its stand-in,
    cad.jetson_case.cover_or_box) and where it goes in the body frame (None: built in place). `body_solids` places
    them; the sweeps (cad.checks) place them without copying, so the six coxa servos share one solid."""
    from cad import jetson_case
    from cad.parts import (adapter_frame, battery_latch, battery_rail, body_bottom,  # they import this module
                           body_servo_pad, body_top, deck, deck_post, fuse_panel)
    out: list[tuple[str, Shape, Location | None, str]] = [
        ("body_bottom", body_bottom.build().solid, None, "printed:body_bottom"),
        ("body_top", body_top.build().solid, None, "printed:body_top"),
        ("fuse_panel", fuse_panel.build().solid, None, "printed:fuse_panel")]
    pad = body_servo_pad.build().solid
    servo = vendor_parts.load("sts3215").solid
    for n in LEG_NAMES:
        out.append((f"body_servo_pad_{n}", pad, hip_location(n), "printed:body_servo_pad"))
        out.append((f"coxa_servo_{n}", servo, coxa_servo_location(n), "vendor:sts3215"))
    batt = battery_location(battery_x)
    out += [("battery_rail", battery_rail.build().solid, batt, "printed:battery_rail"),
            ("battery_latch", battery_latch.build().solid, batt, "printed:battery_latch"),
            ("deck", deck.build().solid, None, "printed:deck")]
    post = deck_post.build().solid
    out += [(f"deck_post_{i}", post, Location((x, y, 0)), "printed:deck_post") for i, (x, y) in enumerate(P.DECK_POSTS)]
    out += [("adapter_frame", adapter_frame.build().solid, None, "printed:adapter_frame"),
            ("jetson_cover", jetson_case.cover_or_box()[0], jetson_case.cover_location(), "printed:jetson_cover")]
    for name in P.COMPONENT_POS:
        loc = component_location(name, battery_x)
        part = component_part(name)
        solid = vendor_parts.load(part).solid
        if name == "xt60":
            out.append(("xt60_pack", solid, loc, "vendor:xt60"))
            out.append(("xt60_body", solid, Location((P.VENDOR["xt60"].size[0], 0, 0)) * loc, "vendor:xt60"))
        else:
            out.append((name, solid, loc, f"vendor:{part}"))
    return out


def body_solids(battery_x: float | None = None) -> list[tuple[str, Shape, str]]:
    """(label, solid, kind) in the body frame: the plates (the top one with its walls), at each hip a coxa STS3215
    and its pad; the pack on its rail with the latch closed and its XT60s (the pack's plug, the body's socket mated
    ahead of it) at battery_x (default BATT_X), the deck, the Jetson case's cover on it and every other bought part at
    COMPONENT_POS."""
    return [(label, s if loc is None else s.moved(loc), kind) for label, s, loc, kind in body_parts(battery_x)]


# --- Task 12's checks (tests/cad/test_components.py and cad.checks.run_all call them) ---

_SOLID_MATES = {frozenset({"jetson", "jetson_cover"})}  # body solids that may overlap, which the overlap checks skip:
# the kit's box (VENDOR "jetson": the case's inside at the rim, to its ceiling) meets the cover's walls where they step
# inward over the rim and its ledges, ribs and dividers hang into it


def component_overlaps(battery_x: float | None = None) -> list[tuple[str, str, float]]:
    """(a, b, volume) for every two body solids or keep-outs overlapping by more than COLLISION_VOL, but mates (a
    plug on its servo, a lead on the lead it continues and the adapter it plugs into, the solids in _SOLID_MATES).
    Task 11's own keep-outs join each other by design (the coxa lead runs into its loop), so only pairs with a solid or
    a Task 12 keep-out count."""
    task11 = {k.name for k in keep_out_parts()}
    items = [(label, s, ()) for label, s, _ in body_solids(battery_x)]
    items += [(k.name, k.shape, k.mates) for k in keep_out_parts() + component_keep_outs()]
    out = []
    for i, (la, sa, ma) in enumerate(items):
        for lb, sb, mb in items[i + 1:]:
            if la in task11 and lb in task11 or lb in ma or la in mb or frozenset({la, lb}) in _SOLID_MATES:
                continue
            v = _overlap(sa, sb)
            if v > P.COLLISION_VOL:
                out.append((la, lb, round(v, 3)))
    return out


def body_solid_overlaps() -> list[tuple[str, str, float]]:
    """(a, b, volume) for every two body solids sharing CLEAR_VOL or more, but the pairs in _SOLID_MATES: the body's
    parts only touch, never overlap (component_overlaps counts collisions, over COLLISION_VOL, with the keep-outs too).
    The top plate without its crush ribs (body_top.without_ribs): they stand into the coxa servos by design (R48), and
    body_top.cradle_problems checks them."""
    from cad.parts import body_top                       # it imports this module
    items = [(label, body_top.without_ribs() if label == "body_top" else s, kind) for label, s, kind in body_solids()]
    return [(la, lb, round(v, 3)) for i, (la, sa, _) in enumerate(items) for lb, sb, _ in items[i + 1:]
            if frozenset({la, lb}) not in _SOLID_MATES and (v := _overlap(sa, sb)) >= P.CLEAR_VOL]


def battery_slide_hits(battery_x: float | None = None) -> list[tuple[float, str]]:
    """(distance, obstacle) wherever the pack or its XT60 (on its leads at the pack's front) touches something, by
    more than CLEAR_VOL, as they slide along -x with the latch open: from where the rail holds them, BATT_SLIDE_STEP
    at a time, until both are REACH_MARGIN past the body's rear edge. Everything else stays in place: the deck,
    every keep-out, the open latch and the rail they ride on (never into)."""
    items = body_solids(battery_x)
    moving = [s for label, s, _ in items if label in ("battery", "xt60_pack")]
    obstacles = [(label, s) for label, s, _ in items if label not in ("battery", "xt60_pack", "battery_latch")]
    obstacles += [(k.name, k.shape) for k in keep_out_parts() + component_keep_outs()]
    obstacles.append(("battery_latch_open", open_latch(battery_x)))
    travel = max(s.bounding_box().max.X for s in moving) - P.BODY_REAR_X + P.REACH_MARGIN
    steps = [k * P.BATT_SLIDE_STEP for k in range(int(travel // P.BATT_SLIDE_STEP) + 1)] + [travel]
    out = []
    for d in steps:
        for s in moving:
            m = s.moved(Location((-d, 0, 0)))
            out += [(d, label) for label, o in obstacles if _overlap(m, o) > P.CLEAR_VOL]
    return out


@functools.cache
def rear_legs() -> tuple[str, ...]:
    """The legs whose hips are behind the body centre: the battery slides out between them."""
    return tuple(m.name for m in leg_mounts(RobotConfig(mass_props=None)) if m.hip_xy[0] < 0)


def _rearward(leg: str) -> float:
    """+1 or -1: the sign of the coxa angle that swings this leg toward -x (its outward direction's x falls)."""
    yaw = next(m.yaw for m in leg_mounts(RobotConfig(mass_props=None)) if m.name == leg)
    return math.copysign(1.0, math.sin(yaw))


@functools.cache
def leg_obstacles(rear_back_deg: float = 0.0, stance: str = "walk") -> tuple[tuple[str, Shape, object], ...]:
    """(label, shape, bounding box) of every leg at the stance in the body frame, its solids and its bus-cable
    keep-outs: every coxa at 0 but the rear legs', each swung rear_back_deg rearward (toward the pack's way out)."""
    from cad.stances import STANCES
    out = []
    for n in LEG_NAMES:
        angles = STANCES[stance].sim_angles_deg(rear_back_deg * _rearward(n) if n in rear_legs() else 0.0)
        hip = hip_location(n)
        shapes = [(f"{n}_{label}", s.moved(hip)) for label, s in leg_posed(angles)]
        shapes += [(f"{n}_{k.name}", s.moved(hip)) for k, s in zip(leg_keep_out_parts(), leg_keep_outs(angles))]
        out += [(label, s, s.bounding_box()) for label, s in shapes]
    return tuple(out)


def _boxes_meet(a, b) -> bool:
    return not (a.min.X > b.max.X or b.min.X > a.max.X or a.min.Y > b.max.Y or b.min.Y > a.max.Y
                or a.min.Z > b.max.Z or b.min.Z > a.max.Z)


@functools.cache
def battery_leg_slide_hits(battery_x: float | None = None, rear_back_deg: float = 0.0,
                           stance: str = "walk") -> tuple[tuple[float, str], ...]:
    """Important 6, the README's removal: (distance, leg solid or keep-out) wherever the pack or its XT60 (on its
    leads) touches a leg, by more than CLEAR_VOL, as they slide out along -x from where the rail holds them
    (battery_slide_hits' way out past the body), BATT_SLIDE_STEP at a time, until both are REACH_MARGIN behind the
    legs' rearmost point. The legs stand at the stance, every coxa at 0 but the rear legs', each swung rear_back_deg
    rearward (leg_obstacles)."""
    items = body_solids(battery_x)
    moving = [s for label, s, _ in items if label in ("battery", "xt60_pack")]
    legs = leg_obstacles(float(rear_back_deg), stance)
    rear = min(bb.min.X for _, _, bb in legs)
    travel = max(s.bounding_box().max.X for s in moving) - rear + P.REACH_MARGIN
    steps = [k * P.BATT_SLIDE_STEP for k in range(int(travel // P.BATT_SLIDE_STEP) + 1)] + [travel]
    out = []
    for d in steps:
        for s in moving:
            m = s.moved(Location((-d, 0, 0)))
            mb = m.bounding_box()
            out += [(round(d, 3), label) for label, o, ob in legs
                    if _boxes_meet(mb, ob) and _overlap(m, o) > P.CLEAR_VOL]
    return tuple(out)


def battery_leg_slide_limit(battery_x: float | None = None, stance: str = "walk") -> float | None:
    """Reported (Important 6): the largest rear-leg coxa swing rearward (deg, both rear legs together, to
    ROM_RESOLUTION_DEG) at which the pack still slides out past the legs (battery_leg_slide_hits); the end of
    COXA_RANGE_DEG when it slides out at every swing, None when it doesn't even at coxa 0. Stepped out from 0 every
    COXA_SWEEP_STEP_DEG / 5 to the first swing that blocks it, then halved down to the resolution between that and
    the last clear one."""
    top = min(abs(a) for a in P.COXA_RANGE_DEG)
    if battery_leg_slide_hits(battery_x, 0.0, stance):
        return None
    step = P.COXA_SWEEP_STEP_DEG / 5
    clear, k = 0.0, 1
    while clear < top:
        c = min(top, k * step)
        if battery_leg_slide_hits(battery_x, c, stance):
            lo, hi = clear, c
            while hi - lo > P.ROM_RESOLUTION_DEG + 1e-9:
                mid = round((lo + hi) / 2 / P.ROM_RESOLUTION_DEG) * P.ROM_RESOLUTION_DEG
                if mid <= lo or mid >= hi:
                    break
                if battery_leg_slide_hits(battery_x, mid, stance):
                    hi = mid
                else:
                    lo = mid
            return lo
        clear, k = c, k + 1
    return top


def xt60_reach_hits(battery_x: float | None = None) -> list[str]:
    """What is in the way of unplugging the XT60 at this rail position: fingers reach up from under the robot
    (REACH_MARGIN below BODY_FLOOR) either side of the body's socket (XT60_FINGER) to its top, and pull it XT60_PULL
    forward off the pack's plug. "reach: <label>" or "pull: <label>" for each solid or keep-out in those boxes."""
    items = body_solids(battery_x)
    xb = next(s for label, s, _ in items if label == "xt60_body").bounding_box()
    g = P.XT60_FINGER
    reach = _box(xb.min.X, xb.max.X, xb.min.Y - g, xb.max.Y + g, P.BODY_FLOOR - P.REACH_MARGIN, xb.max.Z)
    pull = _box(xb.max.X, xb.max.X + P.XT60_PULL, xb.min.Y, xb.max.Y, xb.min.Z, xb.max.Z)
    out = [f"reach: {label}" for label, o, _ in items if label != "xt60_body" and _overlap(reach, o) > P.CLEAR_VOL]
    out += [f"reach: {k.name}" for k in keep_out_parts() + component_keep_outs()
            if _overlap(reach, k.shape) > P.CLEAR_VOL]
    out += [f"pull: {label}" for label, o, _ in items if _overlap(pull, o) > P.CLEAR_VOL]
    return out


def airflow_hits() -> list[tuple[str, str]]:
    """("jetson", solid) for every body solid in the AIRFLOW_GAP of air over the Jetson's fan face (`jetson_air`, over
    the case cover's top), but the cover it stands on."""
    air = jetson_air()
    return [("jetson", label) for label, o, _ in body_solids()
            if label != "jetson_cover" and _overlap(air, o) > P.CLEAR_VOL]


def arm_keepout_hits() -> list[str]:
    """Body solids and Task 12 keep-outs inside ARM_KEEPOUT standing on the arm pad's top face (only the pad, the top
    plate, may touch it)."""
    kx, ky, kz = P.ARM_KEEPOUT
    box = _box(P.ARM_PAD_X - kx / 2, P.ARM_PAD_X + kx / 2, -ky / 2, ky / 2, P.BODY_TOP_Z, P.BODY_TOP_Z + kz)
    out = [label for label, o, _ in body_solids() if _overlap(box, o) > P.CLEAR_VOL]
    return out + [k.name for k in component_keep_outs() if _overlap(box, k.shape) > P.CLEAR_VOL]


# --- Task 11's assembly checks and more of Task 12's (their tests and cad.checks.run_all call them) ---

def _yaw(deg: float) -> Location:
    return Location((0, 0, 0), (0, 0, deg))


def _named_keep_out(name: str) -> KeepOut:
    return next(k for k in keep_out_parts() + component_keep_outs() if k.name == name)


@functools.cache
def _insertion_obstacles(leg: str) -> tuple[Shape, ...]:
    """What the leg's bracket slides onto: both plates round the hip, the coxa STS3215 without its horn's centre
    screw, and the hip's plugs and leads (not the slack loop)."""
    from cad.parts import body_bottom, body_top          # they import this module
    near = _box(-40.0, 120.0, -60.0, 60.0, -40.0, 60.0).moved(hip_location(leg))     # the plates round this hip
    obstacles = [body_top.build().solid & near, body_bottom.build().solid & near,
                 servo_without_centre_screw(vendor_parts.load("sts3215").solid, P.STS3215_GEOM).moved(
                     coxa_servo_location(leg))]
    return tuple(obstacles + [k.shape for k in keep_out_parts() if k.link == leg and not k.name.endswith("loop")])


@functools.cache
def bracket_insertion_overlaps(leg: str, shift: float) -> list[tuple[float, int, float]]:
    """R19, R22, Task 8's contract with the real plates: at zero yaw the leg's bracket slides along COXA_INSERT_DIR onto
    the body (both plates round the hip, the bottom one with its spacer boss, and the coxa STS3215 with its horn on,
    centre screw not yet in, its plugs on and leads laid and tied), shifted `shift` along the yaw axis: path_overlaps
    against them."""
    hip = hip_location(leg)
    rider = coxa_bracket.build().solid.moved(hip * Location((0, 0, shift)))
    return path_overlaps(rider, list(_insertion_obstacles(leg)), tuple(hip.x_axis.direction * P.COXA_INSERT_DIR[0]))


def coxa_plug_overlaps(leg: str) -> list[tuple[float, int, float]]:
    """With the coxa servo seated, each of its plugs goes on straight up its pins through the bottom plate's window
    from below: path_overlaps of both against the plate, step 1 mm."""
    from cad.parts import body_bottom
    bottom = body_bottom.build().solid
    out = []
    for i in (0, 1):
        out += path_overlaps(_named_keep_out(f"{leg}_coxa_plug_{i}").shape, [bottom], (0, 0, 1), step=1.0)
    return out


@functools.cache
def coxa_lead_tie_problems(leg: str) -> list[str]:
    """The body-side tie of the leg's coxa lead: a slot pair through the bottom plate either side of the lead, past the
    servo's near end; the strap runs in a TIE_STRAP_RECESS channel in the plate's underside (flush, the bracket's idler
    arm 1.15 below), over the lead on the top face where the band is free; the nut slot's channel keeps MIN_WALL off
    the slots. What fails, if anything."""
    from cad.parts import body_bottom
    bottom = body_bottom.build().solid
    z_out, z_in = bottom_z()
    hip = hip_location(leg)
    slot_w, slot_h, off = P.FEMUR_TIE_SLOT
    x, y = P.COXA_LEAD_TIE_X, P.COXA_LEAD_Y
    out = []
    if x - slot_w / 2 <= P.STS3215_GEOM.shaft_from_end + P.SERVO_CLEAR:
        out.append("the tie isn't past the servo's near end")
    for sy in (-1, 1):
        for z in (z_out + 0.2, (z_out + z_in) / 2, z_in - 0.2):
            if bottom.is_inside(_at(hip, x, y + sy * off, z)):
                out.append(f"slot {sy:+d} closed at z {z:.2f}")
    if bottom.is_inside(_at(hip, x, y, z_out + P.TIE_STRAP_RECESS - 0.2)):
        out.append("no strap channel in the underside")
    if not (bottom.is_inside(_at(hip, x, y, z_out + P.TIE_STRAP_RECESS + 0.3))
            and bottom.is_inside(_at(hip, x, y, z_in - 0.3))):
        out.append("no bar for the strap to wrap")
    t = P.BUS_LEAD[1]
    under = _box(x - slot_w / 2, x + slot_w / 2, y - off + slot_h / 2, y + off - slot_h / 2, z_in, z_in + t).moved(hip)
    if _overlap(under, _named_keep_out(f"{leg}_coxa_lead").shape) <= P.COLLISION_VOL:
        out.append("no lead to tie")
    band = _box(x - slot_w / 2, x + slot_w / 2, y - off - slot_h / 2, y + off + slot_h / 2,
                z_in + t, z_in + t + 1.0).moved(hip)
    out += [f"the band meets {label}" for label, s, _ in body_solids() if _overlap(band, s) >= P.CLEAR_VOL]
    if abs(y) - off - slot_h / 2 - P.M3_NUT_AF / 2 < P.MIN_WALL - 1e-9:
        out.append("the axle nut's channel comes within MIN_WALL of the slots")
    return out


@functools.cache
def coxa_lead_loop_problems() -> list[str]:
    """The coxa lead runs on at every hip: the lead's run off the spine (moving with the bracket) reaches the body's
    slack loop at every coxa angle (every _LOOP_STEP_DEG), the loop joins the body-side lead, and the run joins the
    lead on the spine. What fails, if anything."""
    spine_lead = next(k for k in leg_keep_out_parts() if k.name == "coxa_lead").shape
    out = [] if _overlap(coxa_lead_exit(), spine_lead) > P.COLLISION_VOL else ["the run off the spine misses its lead"]
    lo, hi = P.COXA_RANGE_DEG
    n = int(round((hi - lo) / _LOOP_STEP_DEG))
    for leg in LEG_NAMES:
        loop = _named_keep_out(f"{leg}_coxa_loop").shape
        if _overlap(loop, _named_keep_out(f"{leg}_coxa_lead").shape) <= P.COLLISION_VOL:
            out.append(f"{leg}: the loop misses the body-side lead")
        for k in range(n + 1):
            coxa = lo + (hi - lo) * k / n
            if _overlap(coxa_lead_exit().moved(hip_location(leg) * _yaw(coxa)), loop) <= P.COLLISION_VOL:
                out.append(f"{leg}: the run off the spine misses the loop at coxa {coxa:g}")
    return out


def deck_lead_problems(leg: str) -> list[str]:
    """The leg's body bus lead continues from its groove exit (Task 11's keep-out) up through the top plate and under
    the deck into the bundle; where it passes the top plate the opening lets its plug through (raised from under the
    plate _PLUG_RISE mm, _PLUG_STEP at a time). What fails, if anything."""
    from cad.parts import body_top
    lead = _named_keep_out(f"{leg}_deck_lead").shape
    out = []
    if _overlap(lead, _named_keep_out(f"{leg}_body_lead").shape) <= P.COLLISION_VOL:
        out.append("the deck lead doesn't continue the body lead")
    if _overlap(lead, _named_keep_out("deck_lead_bundle").shape) <= P.COLLISION_VOL:
        out.append("the deck lead doesn't reach the bundle")
    plug, top = lead_plug_through_top(leg), body_top.build().solid
    out += [f"the plug meets the top plate {d} mm up" for d in range(0, _PLUG_RISE, _PLUG_STEP)
            if _overlap(plug.moved(Location((0, 0, d))), top) >= P.CLEAR_VOL]
    return out


def adapter_port_problems() -> list[str]:
    """Over both URT-2s' ports (ADAPTER_PORTS, ESTIMATE) there is room to push the plugs home (PLUG_FINGER): standing
    on the board's top face, covering every port's plug and finger margin, clear of every other body solid and
    keep-out; the legs' bundle reaches the legs' board's room through the deck's notch, which is open to the deck's
    front edge (the leads lie in). What fails, if anything."""
    items = body_solids()
    by = {label: s for label, s, _ in items}
    m, h = P.PLUG_FINGER
    out = []
    for which in ("urt2_legs", "urt2_arm"):
        board = by[which]
        k_room = _named_keep_out(f"{which}_ports")
        room = k_room.shape
        out += [f"{which}: {k.name} in the port room" for k in component_keep_outs() + keep_out_parts()
                if k.name != k_room.name and k.name not in k_room.mates and _overlap(room, k.shape) >= P.CLEAR_VOL]
        rb, bb = room.bounding_box(), board.bounding_box()
        if abs(rb.min.Z - bb.max.Z) > 1e-6 or abs(rb.max.Z - rb.min.Z - (P.BUS_PLUG[2] + h)) > 1e-6:
            out.append(f"{which}: the room doesn't stand on the board, BUS_PLUG[2] + PLUG_FINGER tall")
        for pt in adapter_ports(which):
            hx, hy = P.BUS_PLUG[1] / 2 + m - 1e-6, P.BUS_PLUG[0] / 2 + m - 1e-6
            covered = (rb.min.X <= pt.X - hx and rb.max.X >= pt.X + hx and rb.min.Y <= pt.Y - hy
                       and rb.max.Y >= pt.Y + hy)
            on_board = abs(pt.Z - bb.max.Z) < 1e-6 and bb.min.X < pt.X < bb.max.X and bb.min.Y < pt.Y < bb.max.Y
            if not (covered and on_board):
                out.append(f"{which}: the port at ({pt.X:.1f}, {pt.Y:.1f}) lacks room or board")
        out += [f"{which}: {label} in the port room" for label, o, _ in items if _overlap(room, o) >= P.CLEAR_VOL]
    bundle = _named_keep_out("deck_lead_bundle").shape
    if _overlap(bundle, _named_keep_out("urt2_legs_ports").shape) <= P.COLLISION_VOL:
        out.append("the bundle doesn't reach the port room")
    out += [f"{label} in the bundle's way" for label, o, _ in items if _overlap(bundle, o) >= P.CLEAR_VOL]
    x0, y0, y1 = P.DECK_LEAD_NOTCH
    for x in (x0 + 0.5, (x0 + P.DECK_FRONT_X) / 2, P.DECK_FRONT_X - 0.2):          # open to the front edge
        if by["deck"].is_inside(Vector(x, (y0 + y1) / 2, P.DECK_Z + P.DECK_T / 2)):
            out.append(f"the deck's notch is closed at x {x:.1f}")
    return out


@functools.cache
def battery_end_problems(battery_x: float) -> list[str]:
    """At this end of its travel the pack, its XT60s, the rail and the latch (closed or open) clear the rest of the
    body, every keep-out and the legs' swept footprint; the pack stays behind the bay's front; and the rail's fixing
    bolts stand in the floor's slots. What fails, if anything."""
    from cad.parts import battery_rail, body_bottom
    items = body_solids(battery_x)
    batt = {"battery", "xt60_pack", "xt60_body", "battery_rail", "battery_latch"}
    moving = [(label, s) for label, s, _ in items if label in batt] + [("latch_open", open_latch(battery_x))]
    rest = [(label, s) for label, s, _ in items if label not in batt]
    rest += [(k.name, k.shape) for k in keep_out_parts() + component_keep_outs()]
    sweep = prism(leg_sweep(), P.BODY_FLOOR, _REACH)
    out = []
    for la, sa in moving:
        if _overlap(sa, sweep) >= P.CLEAR_VOL:
            out.append(f"{la} in the legs' sweep")
        out += [f"{la} meets {lb}" for lb, sb in rest if _overlap(sa, sb) >= P.CLEAR_VOL]
    pack = next(s for label, s, _ in items if label == "battery").bounding_box()
    if pack.max.X > P.BATT_BAY_FRONT_X + 1e-6:
        out.append("the pack is past the bay's front")
    bottom = body_bottom.build().solid
    z0, z1 = bottom_z()
    for x, y in battery_rail.bolt_points():
        q = (battery_location(battery_x) * Location((x, y, 0))).position
        for z in (z0 + 0.2, (z0 + z1) / 2, z1 - 0.2):
            if bottom.is_inside(Vector(q.X, q.Y, z)):
                out.append(f"the fixing bolt at ({x:g}, {y:g}) meets the floor at z {z:.2f}")
    return out


def latch_key_hits(battery_x: float) -> list[str]:
    """A hex key reaches the latch's pivot screw straight from behind the robot along the screw (a rod M3_HEAD_D across
    running 2 * _REACH back from the head): the body solids in its way at this rail position."""
    from cad.parts import battery_latch
    head = battery_location(battery_x) * battery_latch.build().datums["pivot_head"]
    key = Cylinder(P.M3_HEAD_D / 2, 2 * _REACH, align=(Align.CENTER, Align.CENTER, Align.MIN)).moved(head)
    return [label for label, s, _ in body_solids(battery_x)
            if label != "battery_latch" and _overlap(key, s) >= P.CLEAR_VOL]


def _on_before_posts(label: str) -> bool:
    """A body solid that is on when the deck's post screws are driven: all but the deck itself and what goes on after
    them (DECK_AFTER_POSTS: the adapter frame and the arm's URT-2)."""
    return label != "deck" and label not in P.DECK_AFTER_POSTS


def post_screw_hits(post: tuple[float, float]) -> list[str]:
    """The body solids in a deck post's M3's way in from above, but the deck and what goes on after the post screws
    (DECK_AFTER_POSTS): a rod M3_HEAD_D across from its head's seat (cad.parts.deck.post_screw) up the screw's length
    and its head (the head's sweep while the screw goes in)."""
    from cad.parts import deck
    seat, length = deck.post_screw()
    rod = Cylinder(P.M3_HEAD_D / 2, length + P.M3_HEAD_H, align=(Align.CENTER, Align.CENTER, Align.MIN))
    rod = rod.moved(Location((post[0], post[1], seat)))
    return [label for label, s, _ in body_solids() if _on_before_posts(label) and _overlap(rod, s) >= P.CLEAR_VOL]


def post_key_hits(post: tuple[float, float]) -> list[str]:
    """The body solids in a hex driver's way down to a deck post's M3 head, but the deck and what goes on after the
    post screws (DECK_AFTER_POSTS): a rod HEX_KEY_D across, _REACH up from the head's top."""
    from cad.parts import deck
    seat, _ = deck.post_screw()
    rod = Cylinder(P.HEX_KEY_D / 2, _REACH, align=(Align.CENTER, Align.CENTER, Align.MIN))
    rod = rod.moved(Location((post[0], post[1], seat + P.M3_HEAD_H)))
    return [label for label, s, _ in body_solids() if _on_before_posts(label) and _overlap(rod, s) >= P.CLEAR_VOL]


def post_screw_problems() -> list[str]:
    """Each deck post's M3 goes in from above (post_screw_hits empty: what goes on after the post screws,
    DECK_AFTER_POSTS, isn't on yet) or its post is in DECK_POST_PRELOAD (the screw dropped in before what blocks it
    goes on: listed only if blocked), and a hex driver reaches every head (post_key_hits). What is wrong, if
    anything."""
    out = [f"DECK_POST_PRELOAD ({x:g}, {y:g}) isn't a post"
           for x, y in P.DECK_POST_PRELOAD if (x, y) not in P.DECK_POSTS]
    for x, y in P.DECK_POSTS:
        hits, pre = post_screw_hits((x, y)), (x, y) in P.DECK_POST_PRELOAD
        if hits and not pre:
            out.append(f"post ({x:g}, {y:g}): its M3 can't go in from above past {', '.join(hits)} (DECK_POST_PRELOAD)")
        elif pre and not hits:
            out.append(f"post ({x:g}, {y:g}) is in DECK_POST_PRELOAD but its M3 goes in from above")
        if keys := post_key_hits((x, y)):
            out.append(f"post ({x:g}, {y:g}): no hex driver to its head past {', '.join(keys)}")
    return out


def hip_problems() -> list[str]:
    """The leg frames come from the sim's leg_mounts (metres -> mm): each hip at the sim's hip xy and z = 0, its x
    along the sim's yaw, its z up. What is off, if anything."""
    out = []
    for m in leg_mounts(RobotConfig(mass_props=None)):
        loc = hip_location(m.name)
        if (loc.position - Vector(m.hip_xy[0] * 1000, m.hip_xy[1] * 1000, 0)).length > _FRAME_TOL:
            out.append(f"{m.name}'s hip isn't the sim's")
        if ((loc.x_axis.direction - Vector(math.cos(m.yaw), math.sin(m.yaw), 0)).length > _FRAME_TOL
                or (loc.z_axis.direction - Vector(0, 0, 1)).length > _FRAME_TOL):
            out.append(f"{m.name}'s hip isn't turned to the sim's yaw")
    return out


def head_seat(plate: Shape, x: float, y: float, z_from: float, up: bool = False) -> float:
    """The z of a counterbore's floor (or the plate's face) under a bolt head at (x, y): the first plate material met
    going down from z_from (up, for a head under the plate) in 0.05 mm steps, between the bolt's hole and the head's
    rim."""
    r = (P.M3_CLEAR / 2 + P.M3_HEAD_D / 2) / 2
    for k in range(200):
        z = z_from + (0.05 if up else -0.05) * k
        if plate.is_inside(Vector(x + r, y, z)) and plate.is_inside(Vector(x - r, y, z)):
            return z
    raise ValueError(f"no head seat under ({x}, {y})")


def arm_pad_problems() -> list[str]:
    """Brief section 6, past arm_keepout_hits (the solids): under the pad's footprint the bottom plate is whole and
    full thickness (no window, no thinning) but for the walls' foot bolts' holes, so the arm's loads reach it through
    the pad's walls (W2). Nothing stands on the top plate's top face, so no head can enter the ARM_KEEPOUT box. What
    fails."""
    from cad.parts import body_bottom                                  # it imports this module
    s = pitch_stack(P.STS3215_GEOM)
    a = P.ARM_PAD_HALF
    under = _box(P.ARM_PAD_X - a, P.ARM_PAD_X + a, -a, a, P.COXA_SERVO_Z + s.arm_out, P.COXA_SERVO_Z + s.arm_in)
    under = Part((under - body_bottom.wall_bolt_cutter()).wrapped)
    if abs(_overlap(body_bottom.build().solid, under) - under.volume) > _FRAME_TOL * under.volume:
        return ["the bottom plate isn't whole under the arm pad"]
    return []


def coxa_axle_problems(leg: str) -> list[str]:
    """The bottom plate keeps a closed M3_CLEAR axle hole on the hip axis through the stack's spacer boss
    (PITCH_SPACER_D, boss_end .. arm_out), which bears on the 623's inner race, and the axle's nut sits in a
    side-loaded NutSlot captured on both faces whose channel runs out to the plate's edge along the leg's +x, clear of
    the seated coxa servo (R21). What fails, if anything."""
    from cad.fasteners import NutSlot
    from cad.parts import body_bottom                                  # it imports this module
    s, bottom, hip = pitch_stack(P.STS3215_GEOM), body_bottom.build(), hip_location(leg)
    probes = []
    for z in (P.COXA_SERVO_Z + s.arm_out + 0.3, P.COXA_SERVO_Z + s.arm_in - 0.3):
        probes.append(Probe(f"axle hole at z {z:.2f}", _at(hip, 0, 0, z), False))
        r = P.M3_CLEAR / 2 + 2.5
        probes += [Probe(f"round the axle hole at z {z:.2f}, {45 * k} deg",
                         _at(hip, r * math.cos(math.radians(45 * k)), r * math.sin(math.radians(45 * k)), z), True)
                   for k in range(8)]
    z_boss = P.COXA_SERVO_Z + (s.boss_end + s.arm_out) / 2
    for k in range(8):
        c, n = math.cos(math.radians(45 * k)), math.sin(math.radians(45 * k))
        r_boss, r_out = (P.M3_CLEAR / 2 + P.PITCH_SPACER_D / 2) / 2, P.PITCH_SPACER_D / 2 + 0.2
        probes += [Probe(f"boss at {45 * k} deg", _at(hip, r_boss * c, r_boss * n, z_boss), True),
                   Probe(f"outside the boss at {45 * k} deg", _at(hip, r_out * c, r_out * n, z_boss), False)]
    probes.append(Probe("axle hole through the boss", _at(hip, 0, 0, z_boss), False))
    slot = body_bottom.axle_nut_slot(leg)
    held = any(isinstance(q, NutSlot) and (q.position - slot.position).length < _FRAME_TOL for q in bottom.nut_pockets)
    if not (isinstance(slot, NutSlot) and held):
        return ["the axle's nut has no side-loaded slot in the bottom plate"] + probe_misses(bottom, probes)
    out = []
    if (abs(slot.position.Z - (P.COXA_SERVO_Z + s.nut_slot_in)) > _FRAME_TOL
            or math.hypot(slot.position.X - hip.position.X, slot.position.Y - hip.position.Y) > _FRAME_TOL):
        out.append("the nut slot is off the axle")
    if (slot.x_axis.direction - hip.x_axis.direction).length > _FRAME_TOL:
        out.append("the nut's channel doesn't run along the leg's +x")
    d, w = P.M3_NUT_DEPTH, P.M3_NUT_WALL
    rr = (P.M3_CLEAR / 2 + P.M3_NUT_AF / 2) / 2                          # between bolt hole and flats
    probes += [Probe(f"slot face at {z:.1f}, {y:+.1f}", _at(slot, 0, y, z), True)
               for z in (-w / 2, d + w / 2) for y in (rr, -rr)]
    reach = max(t for t in (x * 0.5 for x in range(0, 200)) if plate_outline_contains(_at(slot, t, 0, 0)))
    probes += [Probe(f"channel at {t:.1f}", _at(slot, t, 0, d / 2), False) for t in (0.0, 5.0, reach - 0.3)]
    path = Box(P.COXA_LOOP_R[1] + 5, P.M3_NUT_AF, d, align=(Align.MIN, Align.CENTER, Align.MIN)).moved(slot)
    if _overlap(path, vendor_parts.load("sts3215").solid.moved(coxa_servo_location(leg))) >= P.CLEAR_VOL:
        out.append("the nut's way in meets the coxa servo")
    return out + probe_misses(bottom, probes)


def horn_arm_problems() -> list[str]:
    """Nothing standing on the top plate is where a horn arm sweeps (under_horn_arm: over COXA_RANGE_DEG at every
    hip): the deck's posts (DECK_POST_D, 1 mm off). What is in the way."""
    things = [("deck post", x, y, P.DECK_POST_D / 2 + 1.0) for x, y in P.DECK_POSTS]
    return [f"{what} at ({x:g}, {y:g}) under {n}'s horn arm" for what, x, y, margin in things for n in LEG_NAMES
            if under_horn_arm((hip_location(n).inverse() * Location((x, y, 0))).position, margin)]


_PLACEMENT_GAP = 2.0     # mm: the side gaps COMPONENT_POS's comments give ("2 mm off" the Jetson)


def component_pos_targets() -> dict[tuple[str, int], float]:
    """Where COMPONENT_POS's comments say a bought part goes, worked out from today's params: (name, 0 for x or 1
    for y) -> the value. The literals stay inputs (cad/README.md, "Changing params.py"); the rows that guard the
    placements print the ones that no longer match (`component_pos_hint`)."""
    size = {n: P.VENDOR[component_part(n)].size for n in P.COMPONENT_POS}
    ul, uw = size["urt2_legs"][:2]
    hx, hy = P.URT2_HOLE_PITCH[0] / 2, P.URT2_HOLE_PITCH[1] / 2
    uy = -min(P.CASE_OUTER[1] / 2 - P.CASE_Y + _PLACEMENT_GAP + uw / 2,                   # off the case, or its outer
              P.DECK_HALF_W - P.MIN_WALL - P.M3_CLEAR / 2 - hy)            # holes MIN_WALL in from the deck's edge
    px, py = P.DECK_POSTS[1]                                                              # (42, -80)
    near = min(abs(uy + s * hy - py) for s in (-1, 1))                     # a front hole's y off the post's, the nearer
    off = P.DECK_POST_D / 2 + P.M3_HEAD_D / 2 + 0.5                        # a head under the deck 0.5 off the tube
    ux = min(P.DECK_LEAD_NOTCH[0] - P.MIN_WALL - ul / 2,                   # its ports MIN_WALL short of the lead notch
             px - (P.M3_HEAD_D + P.FIT_SLIP) / 2 - 0.5 - ul / 2,           # 0.5 behind the post's counterbore
             px - math.sqrt(off ** 2 - near ** 2) - hx if near < off else math.inf)
    sx, sy = size["pdb"][:2]                                               # turned -90: sy along x, its XT60PW to -y
    csk = (P.M3_CSK_D + P.FIT_SLIP) / 2
    return {
        ("jetson", 0): P.DECK_FRONT_X - P.CASE_PLAN[0] / 2,     # its case's front (the ears) on the deck's front (CASE_X)
        ("urt2_legs", 0): math.floor(round(ux * 10, 6)) / 10,                               # rounded down to 0.1
        ("urt2_legs", 1): uy,                                                               # beside the case
        ("urt2_arm", 0): P.COMPONENT_POS["urt2_legs"][0] - P.URT2_HOLE_PITCH[0],            # a hole pitch behind it
        ("urt2_arm", 1): P.COMPONENT_POS["urt2_legs"][1],                                   # at its y
        ("pdb", 0): P.DECK_POSTS[0][0] - P.DECK_POST_D / 2 - _PLACEMENT_GAP - sy / 2,       # behind the (42, 80) tube
        ("pdb", 1): (P.DECK_HALF_W - P.MIN_WALL - csk                                       # its outer hole row's
                     - (P.PDB_HOLE_PITCH / 2 + sx / 2 - P.PDB_BOARD / 2)),                  # countersink in from the edge
        ("fuse", 0): math.ceil(P.BATT_X_MAX + P.BATT_L / 2 + 2 * size["xt60"][0]               # ahead of the body's
                               + P.BODY_BOTTOM_RIM + 2 * P.FIT_SLIP + size["fuse"][0] / 2),   # XT60 (pack forward)
    }                                                   # by the floor between their openings, rounded up (BR30)


def component_pos_hint() -> str:
    """Empty when every COMPONENT_POS literal with a rule in its comment matches the rule, else "; COMPONENT_POS as
    its comments work out today: <name> <x|y> <value> (now <literal>), ...": the values to set."""
    off = {k: v for k, v in component_pos_targets().items() if abs(v - P.COMPONENT_POS[k[0]][k[1]]) > 1e-6}
    if not off:
        return ""
    return "; COMPONENT_POS as its comments work out today: " + ", ".join(
        f"{n} {'xy'[i]} {v:g} (now {P.COMPONENT_POS[n][i]:g})" for (n, i), v in off.items())


def imu_centre_offset() -> float:
    """mm, in plan, from the body centre to the IMU's place (Task 12: at most IMU_CENTRE_MAX)."""
    x, y, *_ = P.COMPONENT_POS["bno085"]
    return math.hypot(x, y)


def battery_travel_problems() -> list[str]:
    """R29: the rail's travel BATT_X_MIN .. BATT_X_MAX is at least BATT_RAIL_TRAVEL and holds BATT_X; the pack stays
    behind the middle hips' servos (BATT_BAY_FRONT_X) and BATT_CLEAR ahead of BATT_REAR_LIMIT_X, which is where the
    rear legs' measured sweep (leg_sweep) ends across the pack's width. What fails, if anything."""
    out = []
    if P.BATT_X_MAX - P.BATT_X_MIN < P.BATT_RAIL_TRAVEL:
        out.append(f"{P.BATT_X_MAX - P.BATT_X_MIN:g} mm of travel, under BATT_RAIL_TRAVEL")
    if not P.BATT_X_MIN <= P.BATT_X <= P.BATT_X_MAX:
        out.append("BATT_X off the rail")
    if P.BATT_X_MAX + P.BATT_L / 2 > P.BATT_BAY_FRONT_X:
        out.append("the pack reaches past the bay's front")
    if P.BATT_X_MIN - P.BATT_L / 2 < P.BATT_REAR_LIMIT_X + P.BATT_CLEAR:
        out.append(f"the pack reaches into the rear legs' sweep (its rear at {P.BATT_X_MIN - P.BATT_L / 2:g}, "
                   f"BATT_REAR_LIMIT_X + BATT_CLEAR {P.BATT_REAR_LIMIT_X + P.BATT_CLEAR:g})")
    sweep, half = leg_sweep(), P.BATT_W / 2 + P.BATT_CLEAR
    if not (any(sweep.is_inside(Vector(P.BATT_REAR_LIMIT_X - 0.1, sy * half, 0), 1e-6) for sy in (-1, 1))
            and not any(sweep.is_inside(Vector(P.BATT_REAR_LIMIT_X + 0.1, sy * half, 0), 1e-6) for sy in (-1, 1))):
        x = rear_limit_x()
        out.append(f"BATT_REAR_LIMIT_X {P.BATT_REAR_LIMIT_X:g} isn't where the rear legs' sweep ends: measured "
                   + ("nowhere on the bay's sides" if x is None else f"{x:.2f}, set BATT_REAR_LIMIT_X = {x:.2f}"))
    return out


@functools.cache
def rear_limit_x(resolution: float = 0.005) -> float | None:
    """Measured, what BATT_REAR_LIMIT_X holds: going rearward from the bay's front (BATT_BAY_FRONT_X) along either
    side of the pack's path (y = +-(BATT_W / 2 + BATT_CLEAR)), the first x inside the legs' sweep (leg_sweep), the
    frontmost of the two sides, to `resolution`; None if the sweep never reaches the path's sides."""
    sweep, half, coarse = leg_sweep(), P.BATT_W / 2 + P.BATT_CLEAR, 0.5
    found = []
    for sy in (-1, 1):
        def inside(x: float) -> bool:
            return sweep.is_inside(Vector(x, sy * half, 0), 1e-6)
        x = P.BATT_BAY_FRONT_X
        while x > P.BODY_REAR_X - _REACH and not inside(x):
            x -= coarse
        if not inside(x):
            continue
        lo, hi = x, x + coarse                      # lo inside, hi outside
        while hi - lo > resolution:
            mid = (lo + hi) / 2
            lo, hi = (mid, hi) if inside(mid) else (lo, mid)
        found.append(lo)
    return max(found) if found else None


# --- renders ---

_ORANGE, _DARK = (0.9, 0.6, 0.25, 1.0), (0.15, 0.15, 0.18, 1.0)
_COLOURS = {"printed:body_bottom": (0.55, 0.65, 0.8, 1.0), "printed:body_top": (0.75, 0.78, 0.85, 1.0),
            "printed:fuse_panel": (0.35, 0.45, 0.65, 1.0), "printed:body_servo_pad": _ORANGE,
            "printed:battery_rail": _ORANGE, "printed:battery_latch": (0.85, 0.2, 0.2, 1.0),
            "printed:deck": (0.6, 0.75, 0.6, 1.0), "printed:deck_post": (0.6, 0.75, 0.6, 1.0),
            "printed:adapter_frame": (0.6, 0.75, 0.6, 1.0), "printed:jetson_cover": (0.3, 0.3, 0.33, 1.0),
            "vendor:sts3215": _DARK,
            "vendor:battery": (0.3, 0.45, 0.85, 1.0), "vendor:jetson": (0.2, 0.5, 0.25, 1.0),
            "vendor:xt60": (0.95, 0.85, 0.2, 1.0)}
_OTHER_RGBA = (0.4, 0.3, 0.6, 1.0)            # the other boards and modules
_KEEP_OUT_RGBA = (0.1, 0.8, 0.9, 0.6)


def colour(kind: str) -> tuple[float, float, float, float]:
    """A body solid's render colour by its kind (body_solids)."""
    return _COLOURS.get(kind, _OTHER_RGBA)


def render(out_dir: Path, views: Sequence[str] = ("iso", "top", "rear", "front")) -> list[Path]:
    """The body with every component per view, out_dir/body_<view>.png, and with its keep-outs (bus cables,
    the URT-2s' port room, the air over the Jetson) in cyan, out_dir/body_cables_<view>.png."""
    from cad.render import render_png                                  # mujoco only when rendering
    items = [(s, colour(kind)) for _, s, kind in body_solids()]
    cables = items + [(k.shape, _KEEP_OUT_RGBA) for k in keep_out_parts() + component_keep_outs()]
    out = []
    for v in views:
        out.append(render_png(items, Path(out_dir) / f"body_{v}.png", view=v, size=(1000, 800)))
        out.append(render_png(cables, Path(out_dir) / f"body_cables_{v}.png", view=v, size=(1000, 800)))
    return out


def main(argv: Sequence[str] | None = None) -> int:
    from cad.parts import (adapter_frame, battery_latch, battery_rail, body_bottom, body_servo_pad, body_top, deck,
                           deck_post, fuse_panel)
    from cad.render import summarize
    ap = argparse.ArgumentParser(prog="python -m cad.body")
    ap.add_argument("--out", type=Path, default=Path(__file__).parent / "out")
    args = ap.parse_args(argv)
    for p in render(args.out / "renders"):
        print(p)
    print(f"leg max z {leg_max_z():.2f} mm")
    for part in (body_bottom.build(), body_top.build(), fuse_panel.build(), body_servo_pad.build(),
                 battery_rail.build(), battery_latch.build(), deck.build(), deck_post.build(), adapter_frame.build()):
        s = summarize(part)
        print(f"{part.name}: bbox {s['bbox_mm'][0]:.1f} x {s['bbox_mm'][1]:.1f} x {s['bbox_mm'][2]:.1f} mm, "
              f"volume {s['volume_cm3']:.2f} cm^3, printed mass ~{s['mass_g']:.1f} g")
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
