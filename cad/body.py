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
  where it rises into the body (Task 12 routes it on).
"""
from __future__ import annotations

import argparse
import functools
import math
from pathlib import Path
from typing import Sequence

from build123d import Face, Kind, Location, Part, Shape, Vector, Wire, extrude, offset

from cad import params as P
from cad import vendor_parts
from cad.leg import KeepOut, _plug_boxes, _ribbon
from cad.leg import keep_out_parts as leg_keep_out_parts
from cad.parts import coxa_bracket
from cad.parts import femur as femur_mod
from cad.parts.femur import _at, _box, pitch_stack
from hexapod.config import LEG_NAMES, RobotConfig, leg_mounts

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
    """A plan face (or a list of them) extruded from z0 to z1."""
    out = None
    for f in ([face] if isinstance(face, Face) else face):
        p = extrude(f.moved(Location((0.0, 0.0, z0))), amount=z1 - z0)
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


# --- the assembled body ---

def body_solids(battery_x: float | None = None) -> list[tuple[str, Shape, str]]:
    """(label, solid, kind) in the body frame: the plates, the spacer walls, and at each hip a coxa
    STS3215 and its pad. battery_x is the battery's position (Task 12 adds the battery and the other
    components); this task places none."""
    from cad.parts import body_bottom, body_servo_pad, body_spacer, body_top      # they import this module
    out: list[tuple[str, Shape, str]] = [("body_bottom", body_bottom.build().solid, "printed:body_bottom"),
                                         ("body_top", body_top.build().solid, "printed:body_top")]
    spacer = body_spacer.build().solid
    for i, loc in enumerate(spacer_locations()):
        out.append((f"body_spacer_{i}", spacer.moved(loc), "printed:body_spacer"))
    pad = body_servo_pad.build().solid
    servo = vendor_parts.load("sts3215").solid
    for n in LEG_NAMES:
        out.append((f"body_servo_pad_{n}", pad.moved(hip_location(n)), "printed:body_servo_pad"))
        out.append((f"coxa_servo_{n}", servo.moved(coxa_servo_location(n)), "vendor:sts3215"))
    return out


# --- renders ---

_COLOURS = {"printed:body_bottom": (0.55, 0.65, 0.8, 1.0), "printed:body_top": (0.75, 0.78, 0.85, 1.0),
            "printed:body_spacer": (0.9, 0.6, 0.25, 1.0), "printed:body_servo_pad": (0.9, 0.6, 0.25, 1.0),
            "vendor:sts3215": (0.15, 0.15, 0.18, 1.0)}
_KEEP_OUT_RGBA = (0.1, 0.8, 0.9, 0.6)


def render(out_dir: Path, views: Sequence[str] = ("iso", "top", "front")) -> list[Path]:
    """The bare body per view, out_dir/body_<view>.png, and with its bus-cable keep-outs in cyan,
    out_dir/body_cables_<view>.png."""
    from cad.render import render_png                                  # mujoco only when rendering
    items = [(s, _COLOURS[kind]) for _, s, kind in body_solids()]
    cables = items + [(k.shape, _KEEP_OUT_RGBA) for k in keep_out_parts()]
    out = []
    for v in views:
        out.append(render_png(items, Path(out_dir) / f"body_{v}.png", view=v, size=(1000, 800)))
        out.append(render_png(cables, Path(out_dir) / f"body_cables_{v}.png", view=v, size=(1000, 800)))
    return out


def main(argv: Sequence[str] | None = None) -> int:
    from cad.parts import body_bottom, body_servo_pad, body_spacer, body_top
    from cad.render import summarize
    ap = argparse.ArgumentParser(prog="python -m cad.body")
    ap.add_argument("--out", type=Path, default=Path(__file__).parent / "out")
    args = ap.parse_args(argv)
    for p in render(args.out / "renders"):
        print(p)
    for part in (body_bottom.build(), body_top.build(), body_spacer.build(), body_servo_pad.build()):
        s = summarize(part)
        print(f"{part.name}: bbox {s['bbox_mm'][0]:.1f} x {s['bbox_mm'][1]:.1f} x {s['bbox_mm'][2]:.1f} mm, "
              f"volume {s['volume_cm3']:.2f} cm^3, printed mass ~{s['mass_g']:.1f} g")
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
