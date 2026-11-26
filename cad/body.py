"""The body: two PETG plates sandwiching the six coxa STS3215s, spacer walls between them, the hip
mounts, the arm pad and the battery bay; the body side of each coxa lead's yaw crossing.

    python -m cad.body [--out DIR]    renders the bare body (iso, top, front; also with its cable keep-outs)
                                      into DIR/renders (default cad/out) and prints each part's size and mass

Body frame: x forward, y left, z up, origin at the body centre, z = 0 at the femur axes. Each leg's
frame (`hip_location`) is the sim's leg mount (hexapod.config.leg_mounts, metres -> mm): its origin on
the hip yaw axis at z = 0, x along the leg's outward direction. In it the coxa bracket's frame is
the leg frame at zero yaw, so the bracket's datums (`coxa_servo`, `coxa_axle`, ...) place the yaw
joint's body-fixed parts.

Plates (`plate_outline`, one sheet each, inside the bed): the rectangle through the hips, a nose
round each hip (r = COXA_SPINE_X - BODY_LEG_CLEAR), a tab ahead of the front hips for the arm pad and a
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
  into a slack loop: the annular sector COXA_LOOP_R x COXA_LOOP_DEG between the plates, outside the
  coxa servo and inside the spine's sweep. On the bracket the lead comes up the spine's inner face to
  z 30.75 (cad.leg "coxa_lead"); `coxa_lead_exit` is its run off the spine into the loop, moving with
  the bracket. Nothing of the body enters the loop, and the bracket never does (it stays outside
  COXA_SPINE_X), so the lead's slack has the whole sector over the coxa range.
- plug 1 carries the body's bus lead: it runs inward in a groove under the servo to BODY_LEAD_EXIT_X,
  where it rises into the body; from there (`deck_lead_route`) it runs on edge along the floor to a riser,
  up through the top plate (the window by the centre for the middle legs, an opening the plug passes on the
  side strips for the corner legs), under the deck to where the six gather (BODY_LEAD_GATHER_Y), and as one
  bundle up through a notch in the deck's front edge to the servo adapter's ports on the deck.

Components (Task 12, COMPONENT_POS): the battery on its rail on the bay floor with its latch and its XT60s
(`battery_location`, moving with battery_x), the BNO085 and the fuse on the floor, the deck on posts over the
top plate carrying the Jetson, the bucks, the servo adapter (its reserved twin stacked over it) and, under it,
the ESP32, and the lidar mast on the deck carrying the D500 and the kill switch. `component_keep_outs` reserves
the twin's box, the room to plug both adapters' ports, the air over the Jetson and the bucks, the bus leads'
runs and the kill switch's strap. The lidar's scan plane clears `leg_max_z`.

Task 12's checks live here too (`component_overlaps`, `battery_slide_hits`, `xt60_reach_hits`, `airflow_hits`,
`kill_switch_problems`, `arm_keepout_hits`, `scan_plane_hits`): its tests and cad.checks.run_all call them.
`body_parts` gives each body solid with its placement, unplaced, for the whole robot's sweeps (cad.checks).
"""
from __future__ import annotations

import argparse
import functools
import math
from pathlib import Path
from typing import Sequence

import numpy as np
from build123d import Align, Box, Face, Kind, Location, Part, Shape, Vector, Wire, extrude, offset

from cad import params as P
from cad import vendor_parts
from cad.leg import KeepOut, _overlap, _plug_boxes, _ribbon
from cad.leg import keep_out_parts as leg_keep_out_parts
from cad.leg import keep_outs as leg_keep_outs
from cad.leg import posed as leg_posed
from cad.parts import coxa_bracket
from cad.parts import femur as femur_mod
from cad.parts.femur import _at, _box, pitch_stack
from hexapod.config import LEG_NAMES, GaitParams, RobotConfig, leg_mounts
from hexapod.kinematics import leg_ik

_ARC_STEP = 1.0     # deg between the vertices of arcs drawn as polygons (not a part dimension)
_MIN_WINDOW = 400.0  # mm^2: smaller leftovers of a plate's window layout stay solid (not a part dimension)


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


def spacer_locations() -> list[Location]:
    """Each spacer wall's frame (BODY_SPACERS): its centre, its columns along x."""
    return [Location((x, y, 0.0)) for x, y in P.BODY_SPACERS]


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
    return [f for f in ([shapes] if isinstance(shapes, Face) else shapes.faces()) if f.area > 1e-6]


def _one(shapes) -> Face:
    """The single face of a 2D boolean's result."""
    faces_ = faces(shapes)
    if len(faces_) != 1:
        raise ValueError(f"a plan shape falls into {len(faces_)} pieces")
    return faces_[0]


@functools.cache
def plate_outline() -> Face:
    """Both plates' plan outline (z = 0)."""
    hips = [hip_location(n).position for n in LEG_NAMES]
    x0, x1 = min(p.X for p in hips), max(p.X for p in hips)
    y0, y1 = min(p.Y for p in hips), max(p.Y for p in hips)
    r_nose = P.COXA_SPINE_X - P.BODY_LEG_CLEAR
    base = _rect(x0, x1, y0, y1)
    for p in hips:
        base = base.fuse(_disc(r_nose, p.X, p.Y))
    base = base.fuse(_rect(x1, P.BODY_FRONT_X, -P.BODY_FRONT_TAB_Y, P.BODY_FRONT_TAB_Y))
    half_bay = P.BATT_W / 2 + P.BATT_CLEAR
    base = base.fuse(_rect(P.BODY_REAR_X, x0, -half_bay, half_bay))
    trimmed = _one(base.cut(leg_sweep()))
    return _one(trimmed.intersect(_rect(P.BODY_REAR_X, P.BODY_FRONT_X, -P.BODY_HALF_W, P.BODY_HALF_W)))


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
    (the hub slot and its prongs over the coxa lead's slack loop, the nut slot's channel, the lead's
    tie) and the coxa servo's footprint with its case-screw pads; with leads (the bottom plate), also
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
    nose = _disc(r).intersect(_rect(0.0, r, -r, r))                     # ahead of the hip axis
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
    (`lead_routes`) and the coxa lead's slack loop (COXA_LOOP_R x COXA_LOOP_DEG between the plates, out
    of every leg's sweep; it runs past the plates' edge where the bed trims them)."""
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
    else:                                                # corner legs: along the spacer wall to the side strip
        rx, ry = math.copysign(P.BODY_LEAD_RISE_X, hip.X), sy * P.BODY_LEAD_RISE_Y
        route = [(p, (t / 2, t / 2, w / 2))]
    route += [(Vector(rx, ry, p.Z), on_edge), (Vector(rx, ry, z), rising)]     # the riser: route[1] .. route[2]
    if hip.X < 0:                                        # rear legs: forward first, ahead of the bay
        rx = P.BODY_LEAD_IN_X
        route.append((Vector(rx, ry, z), (w / 2, w / 2, t / 2)))
    route.append((Vector(rx, P.BODY_LEAD_GATHER_Y, z), (w / 2, w / 2, t / 2)))
    route.append((Vector(sum(_bundle_x()) / 2, P.BODY_LEAD_GATHER_Y, z), (0.0, w / 2, t / 2)))
    return route


def adapter_ports(reserved: bool = False) -> list[Vector]:
    """The servo adapter's port centres on its top face (ADAPTER_PORTS, ESTIMATE), body frame; reserved: its
    twin's."""
    x, y, z, yaw = P.ADAPTER_RESERVED_POS if reserved else P.COMPONENT_POS["servo_adapter"]
    loc = Location((x, y, z + P.VENDOR["servo_adapter"].size[2]), (0.0, 0.0, yaw))
    return [(loc * Location((px, py, 0.0))).position for px, py in P.ADAPTER_PORTS]


def _port_room(reserved: bool) -> Part:
    """Room over an adapter's ports to plug the leads in: the plugs (BUS_PLUG, their long side along x) standing
    on its top face, and PLUG_FINGER round them and over them to push them home."""
    ports = adapter_ports(reserved)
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


def kill_switch_strap() -> Part:
    """The kill switch's strap (KILL_STRAP): over the switch's top, down through the slots in the mast's foot
    and the deck beside its cradle, and across under the deck."""
    from cad.parts import lidar_mast                     # it imports this module
    a, t = P.KILL_STRAP
    top = vendor_parts.load("kill_switch").solid.moved(component_location("kill_switch")).bounding_box().max.Z
    slots = [f.bounding_box() for f in lidar_mast.strap_slots()]
    x = P.COMPONENT_POS["kill_switch"][0]
    y0, y1 = min(b.min.Y for b in slots), max(b.max.Y for b in slots)
    z0 = P.DECK_Z - t
    out = _box(x - a / 2, x + a / 2, y0, y1, top, top + t) + _box(x - a / 2, x + a / 2, y0, y1, z0, P.DECK_Z)
    for b in slots:
        out += _box(x - a / 2, x + a / 2, b.min.Y, b.max.Y, z0, top + t)
    return Part(out.wrapped)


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


@functools.cache
def component_keep_outs() -> tuple[KeepOut, ...]:
    """Task 12's keep-outs (link "body", body frame): the second (arm) adapter's reserved box stacked over the
    first; the room to plug both adapters' ports; the air over the Jetson's fan face and over each buck
    (AIRFLOW_GAP); each body bus lead's run from its groove exit (it continues Task 11's lead) to the bundle that
    takes the leads up to the adapter's ports (leads, bundle and ports are each other's mates); the kill switch's
    strap."""
    x, y, z, yaw = P.ADAPTER_RESERVED_POS
    reserved = Box(*P.VENDOR["servo_adapter"].size, align=(Align.CENTER, Align.CENTER, Align.MIN))
    reserved = Part(reserved.moved(Location((x, y, z), (0, 0, yaw))).wrapped)
    out = [KeepOut("servo_adapter_reserved", "body", reserved, ())]
    for name in ("jetson", "buck_servo", "buck_jetson"):
        bb = vendor_parts.load(name).solid.moved(component_location(name)).bounding_box()
        air = _box(bb.min.X, bb.max.X, bb.min.Y, bb.max.Y, bb.max.Z, bb.max.Z + P.AIRFLOW_GAP)
        out.append(KeepOut(f"{name}_airflow", "body", air, ()))
    leads = tuple(f"{n}_deck_lead" for n in LEG_NAMES)
    for n in LEG_NAMES:
        mates = (f"{n}_body_lead", "deck_lead_bundle") + tuple(m for m in leads if m != f"{n}_deck_lead")
        out.append(KeepOut(f"{n}_deck_lead", "body", _ribbon(deck_lead_route(n)), mates))
    out.append(KeepOut("deck_lead_bundle", "body", lead_bundle(), leads + ("servo_adapter_ports",)))
    out.append(KeepOut("servo_adapter_ports", "body", _port_room(False), ("servo_adapter", "deck_lead_bundle")))
    out.append(KeepOut("servo_adapter_reserved_ports", "body", _port_room(True), ("servo_adapter_reserved",)))
    out.append(KeepOut("kill_switch_strap", "body", kill_switch_strap(), ()))
    return tuple(out)


# --- Task 12: the lidar's height ---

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


def lidar_scan_z() -> float:
    """The D500's scan plane (body z): its base (COMPONENT_POS) plus D500_SCAN_H."""
    return P.COMPONENT_POS["d500"][2] + P.D500_SCAN_H


def lidar_mast_h() -> float:
    """The mast's height over the deck's top, up to the lidar's base; zero if the deck already clears the legs."""
    return max(0.0, P.COMPONENT_POS["d500"][2] - (P.DECK_Z + P.DECK_T))


def arm_blocked_azimuth() -> tuple[float, float]:
    """The azimuths (deg, 0 = +x, counter-clockwise) the arm's future ARM_KEEPOUT box over the pad would block
    in the lidar's scan plane, seen from the lidar's centre (spec: reported, not solved); (0, 0) if the box
    stays under the plane."""
    kx, ky, kz = P.ARM_KEEPOUT
    if P.BODY_TOP_Z + kz <= lidar_scan_z():
        return (0.0, 0.0)
    lx, ly = P.LIDAR_XY
    a = [math.degrees(math.atan2(y - ly, x - lx)) for x in (P.ARM_PAD_X - kx / 2, P.ARM_PAD_X + kx / 2)
         for y in (-ky / 2, ky / 2)]
    return min(a), max(a)


# --- the assembled body ---

def body_parts(battery_x: float | None = None) -> list[tuple[str, Shape, Location | None, str]]:
    """(label, solid, placement, kind) for every body solid: the part's own solid (a printed part's build frame, a
    bought part's VENDOR frame) and where it goes in the body frame (None: built in place). `body_solids` places
    them; the sweeps (cad.checks) place them without copying, so the six coxa servos share one solid."""
    from cad.parts import (battery_latch, battery_rail, body_bottom, body_servo_pad,  # they import this module
                           body_spacer, body_top, deck, lidar_mast)
    out: list[tuple[str, Shape, Location | None, str]] = [
        ("body_bottom", body_bottom.build().solid, None, "printed:body_bottom"),
        ("body_top", body_top.build().solid, None, "printed:body_top")]
    spacer = body_spacer.build().solid
    for i, loc in enumerate(spacer_locations()):
        out.append((f"body_spacer_{i}", spacer, loc, "printed:body_spacer"))
    pad = body_servo_pad.build().solid
    servo = vendor_parts.load("sts3215").solid
    for n in LEG_NAMES:
        out.append((f"body_servo_pad_{n}", pad, hip_location(n), "printed:body_servo_pad"))
        out.append((f"coxa_servo_{n}", servo, coxa_servo_location(n), "vendor:sts3215"))
    batt = battery_location(battery_x)
    out += [("battery_rail", battery_rail.build().solid, batt, "printed:battery_rail"),
            ("battery_latch", battery_latch.build().solid, batt, "printed:battery_latch"),
            ("deck", deck.build().solid, None, "printed:deck"),
            ("lidar_mast", lidar_mast.build().solid, lidar_mast.location(), "printed:lidar_mast")]
    for name in P.COMPONENT_POS:
        loc = component_location(name, battery_x)
        solid = vendor_parts.load(name).solid
        if name == "xt60":
            out.append(("xt60_pack", solid, loc, "vendor:xt60"))
            out.append(("xt60_body", solid, Location((P.VENDOR["xt60"].size[0], 0, 0)) * loc, "vendor:xt60"))
        else:
            out.append((name, solid, loc, f"vendor:{name}"))
    return out


def body_solids(battery_x: float | None = None) -> list[tuple[str, Shape, str]]:
    """(label, solid, kind) in the body frame: the plates, the spacer walls, at each hip a coxa STS3215 and its
    pad; the pack on its rail with the latch closed and its XT60s (the pack's plug, the body's socket mated
    ahead of it) at battery_x (default BATT_X), the deck, the lidar mast and every other bought part at
    COMPONENT_POS."""
    return [(label, s if loc is None else s.moved(loc), kind) for label, s, loc, kind in body_parts(battery_x)]


# --- Task 12's checks (tests/cad/test_components.py and cad.checks.run_all call them) ---

def component_overlaps(battery_x: float | None = None) -> list[tuple[str, str, float]]:
    """(a, b, volume) for every two body solids or keep-outs overlapping by more than COLLISION_VOL, but mates (a
    plug on its servo, a lead on the lead it continues and the adapter it plugs into). Task 11's own keep-outs join
    each other by design (the coxa lead runs into its loop), so only pairs with a solid or a Task 12 keep-out count."""
    task11 = {k.name for k in keep_out_parts()}
    items = [(label, s, ()) for label, s, _ in body_solids(battery_x)]
    items += [(k.name, k.shape, k.mates) for k in keep_out_parts() + component_keep_outs()]
    out = []
    for i, (la, sa, ma) in enumerate(items):
        for lb, sb, mb in items[i + 1:]:
            if la in task11 and lb in task11 or lb in ma or la in mb:
                continue
            v = _overlap(sa, sb)
            if v > P.COLLISION_VOL:
                out.append((la, lb, round(v, 3)))
    return out


def battery_slide_hits(battery_x: float | None = None) -> list[tuple[float, str]]:
    """(distance, obstacle) wherever the pack or its XT60 (on its leads at the pack's front) touches something, by
    more than CLEAR_VOL, as they slide along -x with the latch open: from where the rail holds them, BATT_SLIDE_STEP
    at a time, until both are REACH_MARGIN past the body's rear edge. Everything else stays in place: the deck, the
    mast and the lidar, every keep-out, the open latch and the rail they ride on (never into)."""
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
    """(board, solid) for every body solid in the AIRFLOW_GAP of air over the Jetson's fan face (its top) or over a
    buck."""
    items = body_solids()
    out = []
    for name in ("jetson", "buck_servo", "buck_jetson"):
        bb = next(s for label, s, _ in items if label == name).bounding_box()
        air = _box(bb.min.X, bb.max.X, bb.min.Y, bb.max.Y, bb.max.Z, bb.max.Z + P.AIRFLOW_GAP)
        out += [(name, label) for label, o, _ in items if _overlap(air, o) > P.CLEAR_VOL]
    return out


def kill_switch_problems() -> list[str]:
    """Why the kill switch can't be reached, if it can't: its operating (-x) face further than KILL_FACE_TOL inside
    the body's outer bounding box, a solid in the KILL_REACH behind it, it below the pack's top (the battery's way
    out), or in the legs' swept footprint."""
    items = body_solids()
    by = {label: s for label, s, _ in items}
    ks = by["kill_switch"].bounding_box()
    out = []
    x_min = min(o.bounding_box().min.X for _, o, _ in items)
    if abs(ks.min.X - x_min) > P.KILL_FACE_TOL:
        out.append(f"face {ks.min.X - x_min:.2f} mm inside the body's outline")
    behind = _box(ks.min.X - P.KILL_REACH, ks.min.X, ks.min.Y, ks.max.Y, ks.min.Z, ks.max.Z)
    out += [f"behind: {label}" for label, o, _ in items if label != "kill_switch" and _overlap(behind, o) > P.CLEAR_VOL]
    if ks.min.Z < by["battery"].bounding_box().max.Z:
        out.append("below the pack's top")
    sweep = prism(leg_sweep(), ks.min.Z - P.REACH_MARGIN, ks.max.Z + P.REACH_MARGIN)
    if _overlap(sweep, by["kill_switch"]) > P.CLEAR_VOL:
        out.append("in the legs' sweep")
    return out


def arm_keepout_hits() -> list[str]:
    """Body solids and Task 12 keep-outs inside ARM_KEEPOUT standing on the arm pad's top face (only the pad, the top
    plate, may touch it)."""
    kx, ky, kz = P.ARM_KEEPOUT
    box = _box(P.ARM_PAD_X - kx / 2, P.ARM_PAD_X + kx / 2, -ky / 2, ky / 2, P.BODY_TOP_Z, P.BODY_TOP_Z + kz)
    out = [label for label, o, _ in body_solids() if _overlap(box, o) > P.CLEAR_VOL]
    return out + [k.name for k in component_keep_outs() if _overlap(box, k.shape) > P.CLEAR_VOL]


def scan_plane_hits() -> list[str]:
    """Body solids but the lidar reaching above its scan plane."""
    z = lidar_scan_z()
    return [label for label, s, kind in body_solids() if kind != "vendor:d500" and s.bounding_box().max.Z > z]


# --- renders ---

_ORANGE, _DARK = (0.9, 0.6, 0.25, 1.0), (0.15, 0.15, 0.18, 1.0)
_COLOURS = {"printed:body_bottom": (0.55, 0.65, 0.8, 1.0), "printed:body_top": (0.75, 0.78, 0.85, 1.0),
            "printed:body_spacer": _ORANGE, "printed:body_servo_pad": _ORANGE, "printed:battery_rail": _ORANGE,
            "printed:battery_latch": (0.85, 0.2, 0.2, 1.0), "printed:deck": (0.6, 0.75, 0.6, 1.0),
            "printed:lidar_mast": _ORANGE, "vendor:sts3215": _DARK, "vendor:battery": (0.3, 0.45, 0.85, 1.0),
            "vendor:jetson": (0.2, 0.5, 0.25, 1.0), "vendor:d500": (0.25, 0.25, 0.3, 1.0),
            "vendor:kill_switch": (0.9, 0.1, 0.1, 1.0), "vendor:xt60": (0.95, 0.85, 0.2, 1.0)}
_OTHER_RGBA = (0.4, 0.3, 0.6, 1.0)            # the other boards and modules
_KEEP_OUT_RGBA = (0.1, 0.8, 0.9, 0.6)


def colour(kind: str) -> tuple[float, float, float, float]:
    """A body solid's render colour by its kind (body_solids)."""
    return _COLOURS.get(kind, _OTHER_RGBA)


def render(out_dir: Path, views: Sequence[str] = ("iso", "top", "rear", "front")) -> list[Path]:
    """The body with every component per view, out_dir/body_<view>.png, and with its keep-outs (bus cables,
    the reserved adapter box, the air over the Jetson and the bucks) in cyan, out_dir/body_cables_<view>.png."""
    from cad.render import render_png                                  # mujoco only when rendering
    items = [(s, colour(kind)) for _, s, kind in body_solids()]
    cables = items + [(k.shape, _KEEP_OUT_RGBA) for k in keep_out_parts() + component_keep_outs()]
    out = []
    for v in views:
        out.append(render_png(items, Path(out_dir) / f"body_{v}.png", view=v, size=(1000, 800)))
        out.append(render_png(cables, Path(out_dir) / f"body_cables_{v}.png", view=v, size=(1000, 800)))
    return out


def main(argv: Sequence[str] | None = None) -> int:
    from cad.parts import (battery_latch, battery_rail, body_bottom, body_servo_pad, body_spacer, body_top, deck,
                           lidar_mast)
    from cad.render import summarize
    ap = argparse.ArgumentParser(prog="python -m cad.body")
    ap.add_argument("--out", type=Path, default=Path(__file__).parent / "out")
    args = ap.parse_args(argv)
    for p in render(args.out / "renders"):
        print(p)
    print(f"leg max z {leg_max_z():.2f}, lidar scan plane {lidar_scan_z():.2f}, mast {lidar_mast_h():.2f} mm; "
          "arm keep-out blocks azimuth {:.1f} .. {:.1f} deg".format(*arm_blocked_azimuth()))
    for part in (body_bottom.build(), body_top.build(), body_spacer.build(), body_servo_pad.build(),
                 battery_rail.build(), battery_latch.build(), deck.build(), lidar_mast.build()):
        s = summarize(part)
        print(f"{part.name}: bbox {s['bbox_mm'][0]:.1f} x {s['bbox_mm'][1]:.1f} x {s['bbox_mm'][2]:.1f} mm, "
              f"volume {s['volume_cm3']:.2f} cm^3, printed mass ~{s['mass_g']:.1f} g")
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
