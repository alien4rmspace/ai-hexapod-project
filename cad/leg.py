"""One leg in the sim's joint frames: link solids, forward kinematics, bus-cable keep-outs and
its range of motion.

    python -m cad.leg [--out DIR]     writes DIR/rom.json and the leg renders (default cad/out)

Link frames are hexapod.kinematics' (each part is built in its link's zero-pose frame). Angles
are the sim's (coxa, femur, tibia) in degrees; the knee (brief convention) is 90 + tibia.
- coxa = Rz(coxa) about the bracket's yaw axis (it passes the leg frame's origin);
- femur = coxa * T(bracket femur_axis) * R(-y, femur), the femur's femur_axis datum on it;
- tibia = femur * T(femur knee_axis) * R(-y, tibia), the tibia's knee_axis datum on it.

Links: "coxa" = coxa bracket + STS3250, "femur" = femur + knee STS3215 + the belly plate (the leg redesign's Task
10: it rides in the fold and knee-range sweeps), "tibia" = the tibia's yoke + its lattice shank + the foot cap.
The coxa STS3215 is body-fixed (Task 11). Solid labels are part names (cad.parts) or VENDOR keys.

Bus cable (R25). The chain runs body -> coxa STS3215 -> STS3250 -> knee STS3215, so one lead
crosses the hip and none crosses the knee. Keep-outs, each built in the link it moves with:
- plugs: two BUS_PLUG bodies on every pitch servo's connector, proud of its pocket mouth along
  servo -z (estimate). They may touch only their own servo (they fit over its pins);
- leads (flat, BUS_LEAD): each leaves its plug's rear, turns at BUS_LEAD_BEND_R toward the
  servo's far end and runs along the holder arm, MIN_WALL inside the arm's outer face where the
  rider's idler cheek passes 1.15 mm outside it. Stock leads have plugs crimped on both ends, so
  no lead passes a closed hole (R28): it lies in slots open to an accessible face, where a plug
  laid in sideways fits too (`lay_in_stations`, `lay_in_plug`).
  * knee lead, coxa part: STS3250 plug 0 -> the bracket arm's lay-in slot (open on its -y face,
    outside the femur cheek's sweep), under its tie pair (COXA_KNEE_TIE_X, COXA_KNEE_TIE_Z) -> out
    at COXA_KNEE_EXIT_X to the slack-loop plane -> the hip axis;
  * knee lead, femur part: the hip axis -> along the femur in the loop plane -> in to the -y face
    past the hip box and up it -> along the top face, tied at FEMUR_TIE_SLOTS (the first just past
    the hip box: the hip loop's femur end) -> over the +y edge into the channel's last bay -> the
    far-end wall's slot (open to +y) -> the arm's groove (FEMUR_CABLE_GROOVE, under MIN_WALL of
    arm; laid from the servo cavity before the knee servo goes in) -> knee plug 0;
  * coxa lead: STS3250 plug 1 (stacked on the knee lead) -> the arm and spine slots -> along the
    spine's inner face to the tie line and up it between the clip points (the yaw-joint crossing
    is Task 11's).
  A lead's envelope is the box spanning each pair of consecutive stations' cross-sections, so
  its corners are square and cover the real bends and twists.
- slack loops: a CABLE_LOOP_D cylinder on each pitch joint's axis, CABLE_LOOP_GAP outboard of
  the rider's idler cheek on its idler side, BUS_LEAD[0] long. The hip's holds the knee lead's
  slack (its two parts meet there); the knee's is room reserved for a lead to the tibia (the
  tibia's cable clip would tie it).

Collision means intersection volume > COLLISION_VOL, solids of different links against each
other and keep-outs against every solid but their mates. Pair checks are cached on the joint
angles between the two links, and bounding boxes prefilter the booleans.
"""
from __future__ import annotations

import argparse
import functools
import json
import math
from pathlib import Path
from typing import NamedTuple, Sequence

import numpy as np
from build123d import Align, Axis, Box, Compound, Cylinder, Location, Part, Plane, Shape, Vector

from cad import params as P
from cad import vendor_parts
from cad.parts import belly_plate, coxa_bracket, foot_cap, tibia_shank
from cad.parts import femur as femur_mod
from cad.parts import tibia as tibia_mod
from cad.parts.femur import _at, _box, pitch_stack
from cad.paths import path_overlaps
from cad.stances import STANCES
from hexapod.config import RobotConfig
from hexapod.kinematics import leg_fk

_REACH = 100.0     # mm, a half-space box's reach past every leg point (not a part dimension)
LINKS = ("coxa", "femur", "tibia")    # in kinematic order: joint k sits between LINKS[k - 1] and LINKS[k]


# --- links and forward kinematics ---

@functools.cache
def _parts():
    return coxa_bracket.build(), femur_mod.build(), tibia_mod.build(), foot_cap.build()


@functools.cache
def _link_solids() -> dict[str, tuple[tuple[str, Shape], ...]]:
    bracket, femur, tibia, cap = _parts()
    return {
        "coxa": (("coxa_bracket", bracket.solid),
                 ("sts3250", vendor_parts.load("sts3250").solid.moved(bracket.datums["femur_servo"]))),
        "femur": (("femur", femur.solid),
                  ("sts3215", vendor_parts.load("sts3215").solid.moved(femur.datums["tibia_servo"])),
                  ("belly_plate", belly_plate.build().solid)),
        "tibia": (("tibia", tibia.solid), ("tibia_shank", tibia_shank.build().solid), ("foot_cap", cap.solid)),
    }


def link_solids() -> dict[str, list[tuple[str, Shape]]]:
    """(label, solid) per link, in the link frames."""
    return {link: list(items) for link, items in _link_solids().items()}


def _turn(direction: Vector, deg: float) -> Location:
    return Location((0, 0, 0), tuple(direction), deg)


def _joint(parent: Axis, child: Axis, deg: float, about_minus: bool) -> Location:
    """The child link's frame in the parent's: the child's axis datum on the parent's, turned by
    deg about the parent's axis direction (or its reverse, the sim's -y for the pitch joints)."""
    if abs(abs(parent.direction.dot(child.direction)) - 1.0) > 1e-9:
        raise ValueError("a joint's axis datums must be parallel")
    d = -parent.direction if about_minus else parent.direction
    return Location(tuple(parent.position)) * _turn(d, deg) * Location(tuple(-child.position))


def link_locations(angles_deg: Sequence[float]) -> dict[str, Location]:
    """Link frames in the leg frame, as hexapod.kinematics.leg_fk."""
    coxa_deg, femur_deg, tibia_deg = (float(a) for a in angles_deg)
    bracket, femur, tibia, _ = _parts()
    yaw = bracket.datums["yaw_axis"]
    coxa = _joint(yaw, yaw, coxa_deg, about_minus=False)
    femur_loc = coxa * _joint(bracket.datums["femur_axis"], femur.datums["femur_axis"], femur_deg, True)
    tibia_loc = femur_loc * _joint(femur.datums["knee_axis"], tibia.datums["knee_axis"], tibia_deg, True)
    return {"coxa": coxa, "femur": femur_loc, "tibia": tibia_loc}


def posed(angles_deg: Sequence[float]) -> list[tuple[str, Shape]]:
    locs = link_locations(angles_deg)
    return [(label, solid.moved(locs[link])) for link, items in _link_solids().items() for label, solid in items]


def foot_centre(angles_deg: Sequence[float]) -> Vector:
    return (link_locations(angles_deg)["tibia"] * Location(tuple(_parts()[2].datums["foot_centre"]))).position


def fk_error(angles_deg: Sequence[float]) -> float:
    """mm, the largest coordinate difference between the CAD foot centre and the sim's leg_fk at these angles."""
    sim = leg_fk(np.radians(angles_deg), RobotConfig(mass_props=None)) * 1000.0
    return float(max(abs(a - b) for a, b in zip(tuple(foot_centre(angles_deg)), sim)))


# --- bus-cable keep-outs (R25) ---

class KeepOut(NamedTuple):
    name: str
    link: str                   # the link it is built in and moves with
    shape: Part                 # in that link's frame
    mates: tuple[str, ...]      # solid labels it may touch: a plug fits over its own servo's pins


def _plug_boxes(servo: Location, g: P.ServoGeom) -> list[Part]:
    """The two plugs on a servo's connector, in the frame `servo` is given in: side by side along
    servo y from the cable exit (plug 0 on +y), proud of the pocket mouth along servo -z."""
    x, _, z = g.cable_exit
    px, py, pz = P.BUS_PLUG
    return [Part(_box(x - px / 2, x + px / 2, 0.0, s * py, z - pz, z).moved(servo).wrapped) for s in (1.0, -1.0)]


def _port_run(servo: Location, g: P.ServoGeom, port: int, lift: float = 0.0) -> list[Vector]:
    """Stations of a lead leaving plug `port`: the plug's rear, the bend's corner BUS_LEAD_BEND_R
    further out (lift moves it back toward the servo, for a lead stacked on another), and the
    plug window's far-end edge on the groove's centre line (servo y 0). Frame of `servo`."""
    x, _, z = g.cable_exit
    y = P.BUS_PLUG[1] / 2 * (1.0 if port == 0 else -1.0)
    z_rear = z - P.BUS_PLUG[2]
    z_run = z_rear - P.BUS_LEAD_BEND_R + lift
    x_edge = x + P.BUS_PLUG_WINDOW[0] / 2 - P.BUS_LEAD[1] / 2
    return [_at(servo, x, y, z_rear), _at(servo, x, y, z_run), _at(servo, x_edge, 0.0, z_run)]


def _ribbon(stations: Sequence[tuple[Vector, tuple[float, float, float]]]) -> Part:
    """A lead's envelope: for each pair of consecutive stations (point, half-sizes along x, y, z)
    the box spanning both cross-sections."""
    boxes = []
    for (p, h), (q, k) in zip(stations, stations[1:]):
        lo = [min(a - b, c - d) for a, b, c, d in zip(tuple(p), h, tuple(q), k)]
        hi = [max(a + b, c + d) for a, b, c, d in zip(tuple(p), h, tuple(q), k)]
        boxes.append(_box(lo[0], hi[0], lo[1], hi[1], lo[2], hi[2]))
    return Part(sum(boxes[1:], boxes[0]).wrapped)


def _loop(axis: Axis, y0: float, y1: float) -> Part:
    """A CABLE_LOOP_D cylinder on a pitch axis (along y), y0..y1."""
    if abs(abs(axis.direction.Y) - 1.0) > 1e-9:
        raise ValueError("pitch axes run along y")
    lo, hi = sorted((y0, y1))
    c = Cylinder(P.CABLE_LOOP_D / 2, hi - lo, align=(Align.CENTER, Align.CENTER, Align.MIN))
    p = axis.position
    return Part(c.moved(Location(Plane(origin=(p.X, lo, p.Z), x_dir=(1, 0, 0), z_dir=(0, 1, 0)))).wrapped)


def _loop_plane(servo: Location, s) -> tuple[float, float]:
    """The slack loop's inner face (CABLE_LOOP_GAP outboard of the rider's idler cheek) and the
    idler side's sign along the pitch axis (y): servo -z."""
    side = -servo.z_axis.direction.Y
    return _at(servo, 0, 0, s.idler_cheek_out).Y + side * P.CABLE_LOOP_GAP, side


class _FemurRoute(NamedTuple):
    """Where the knee lead runs on the femur (femur frame; the lead's centre line)."""
    axis: Vector        # the femur axis datum
    x_up: float         # leaves the loop plane, CABLE_LOOP_GAP past the hip box, and rises up the -y face
    y_web: float        # on the -y (web) face
    z_over: float       # on the top face
    y_top: float        # its line along the top face: the beam's centre, between the tie slot pairs
    x_drop: float       # drops over the +y edge into the last bay, between the last tie pair and the far-end wall
    y_open: float       # outside the channel's open (+y) side
    z_under: float      # under the top flange, inside the channel


@functools.cache
def _femur_route() -> _FemurRoute:
    femur = _parts()[1]
    g, s = P.STS3215_GEOM, pitch_stack(P.STS3215_GEOM)
    knee = femur.datums["tibia_servo"]
    w, t = P.BUS_LEAD
    faces = (_at(knee, 0, 0, s.plate_out).Y, _at(knee, 0, 0, s.arm_out).Y)     # the beam's -y and +y faces
    far_wall = _at(knee, g.body[0] - g.shaft_from_end + P.SERVO_CLEAR + P.FEMUR_END_WALL_T, 0, 0).X
    last_tie = max(P.FEMUR_TIE_SLOTS) + P.FEMUR_TIE_SLOT[0] / 2
    return _FemurRoute(axis=femur.datums["femur_axis"].position,
                       x_up=P.FEMUR_HIP_BOX_END + P.CABLE_LOOP_GAP + w / 2, y_web=min(faces) - t / 2,
                       z_over=P.FEMUR_HALF_H + t / 2, y_top=sum(faces) / 2, x_drop=(last_tie + far_wall) / 2,
                       y_open=max(faces) + t / 2, z_under=P.FEMUR_HALF_H - P.MIN_WALL - t / 2)


class LayIn(NamedTuple):
    """Where a lead is laid into its part from outside (R28), in the link frame."""
    name: str
    link: str
    point: Vector                       # on the lead's centre line
    along: tuple[float, float, float]   # the lead's direction there
    into: tuple[float, float, float]    # from the accessible face toward the lead, square to `along`


@functools.cache
def lay_in_stations() -> tuple[LayIn, ...]:
    """One station wherever a lead crosses, runs along or is tied to its part: on the bracket the
    arm's slot (knee lead), its tie by the slot's exit and the spine's slot (coxa lead), open on
    their -y face; on the femur the rise up its -y face, each tie pair along its top face, the drop
    into the channel's last bay and the far-end wall's slot, open on the +y side. The femur's arm
    groove is laid from the servo cavity before the knee servo goes in."""
    gh, gk = P.STS3250_GEOM, P.STS3215_GEOM
    hip, knee = _parts()[0].datums["femur_servo"], _parts()[1].datums["tibia_servo"]
    t = P.BUS_LEAD[1]
    _, _, a2 = _port_run(hip, gh, 0)                     # knee lead along the bracket's slot
    _, _, b2 = _port_run(hip, gh, 1, lift=t)             # coxa lead, stacked on it
    _, _, k2 = _port_run(knee, gk, 0)                    # knee lead along the femur's groove line
    r = _femur_route()
    x_exit = P.COXA_KNEE_EXIT_X
    x_window = a2.X - t / 2                              # the bracket window's edge toward the spine
    x_far_in = _at(knee, gk.body[0] - gk.shaft_from_end + P.SERVO_CLEAR, 0, 0).X   # far-end wall, servo side
    from_minus_y, from_plus_y, from_above = (0.0, 1.0, 0.0), (0.0, -1.0, 0.0), (0.0, 0.0, -1.0)
    along_x, down = (1.0, 0.0, 0.0), (0.0, 0.0, -1.0)
    ties = [LayIn(f"femur_tie_{i}", "femur", Vector(x, r.y_top, r.z_over), along_x, from_above)
            for i, x in enumerate(P.FEMUR_TIE_SLOTS)]
    return (
        LayIn("bracket_arm_slot", "coxa", Vector((x_exit + x_window) / 2, a2.Y, a2.Z), (-1.0, 0.0, 0.0),
              from_minus_y),
        LayIn("bracket_tie", "coxa", Vector(P.COXA_KNEE_TIE_X, a2.Y, a2.Z), (-1.0, 0.0, 0.0), from_minus_y),
        LayIn("bracket_spine_slot", "coxa", Vector(P.COXA_SPINE_X + P.COXA_SPINE_T / 2, b2.Y, b2.Z),
              (-1.0, 0.0, 0.0), from_minus_y),
        LayIn("femur_rise", "femur", Vector(r.x_up, r.y_web, r.z_over / 2), (0.0, 0.0, 1.0), from_minus_y),
        *ties,
        LayIn("femur_bay", "femur", Vector(r.x_drop, k2.Y, (r.z_under + k2.Z) / 2), down, from_plus_y),
        LayIn("femur_far_wall", "femur", Vector(x_far_in - P.BUS_PLUG[2] / 2, k2.Y, k2.Z), along_x, from_plus_y),
    )


def lay_in_plug(st: LayIn) -> Part:
    """A plug laid in sideways at a station, as carried on its lead: BUS_PLUG[2] (its depth) along
    the lead, its thin side BUS_PLUG[0] across, BUS_PLUG[1] along `into`, reaching the lead's far side."""
    into = Vector(*st.into)
    far = st.point + into * (P.BUS_LEAD[1] / 2)
    box = Box(P.BUS_PLUG[2], P.BUS_PLUG[0], P.BUS_PLUG[1], align=(Align.CENTER, Align.CENTER, Align.MAX))
    return Part(box.moved(Location(Plane(origin=tuple(far), x_dir=st.along, z_dir=st.into))).wrapped)


@functools.cache
def keep_out_parts() -> tuple[KeepOut, ...]:
    """Every bus-cable keep-out in its link frame (see the module docstring)."""
    bracket, femur, _, _ = _parts()
    gh, gk = P.STS3250_GEOM, P.STS3215_GEOM
    sh, sk = pitch_stack(gh), pitch_stack(gk)
    hip, knee = bracket.datums["femur_servo"], femur.datums["tibia_servo"]
    w, t = P.BUS_LEAD
    flat_z, flat_y, flat_x = (t / 2, t / 2, w / 2), (t / 2, w / 2, t / 2), (w / 2, t / 2, t / 2)  # wide side along

    # slack-loop planes: CABLE_LOOP_GAP outboard of each rider's idler cheek, on its idler side
    hip_face, hip_side = _loop_plane(hip, sh)
    knee_face, knee_side = _loop_plane(knee, sk)
    y_hip = hip_face + hip_side * w / 2                              # the lead's centre plane in the hip loop

    # the lead comes from the hip's idler side onto the femur's web, which is on its -y face
    if hip_side > 0:
        raise ValueError("the knee lead is laid out to come onto the femur's -y web from the hip's idler side")

    hip_axis = bracket.datums["femur_axis"].position
    out: list[KeepOut] = []
    for i, box in enumerate(_plug_boxes(hip, gh)):
        out.append(KeepOut(f"hip_plug_{i}", "coxa", box, ("sts3250",)))
    for i, box in enumerate(_plug_boxes(knee, gk)):
        out.append(KeepOut(f"knee_plug_{i}", "femur", box, ("sts3215",)))

    # knee lead, coxa part: plug 0 -> the arm's slot, under its tie -> out at COXA_KNEE_EXIT_X -> loop plane -> hip axis
    x_exit = P.COXA_KNEE_EXIT_X
    p0, p1, p2 = _port_run(hip, gh, 0)
    p3 = Vector(x_exit, p2.Y, p2.Z)
    p4, p5 = Vector(x_exit, y_hip, hip_axis.Z), Vector(hip_axis.X, y_hip, hip_axis.Z)
    out.append(KeepOut("knee_lead_hip", "coxa", _ribbon(
        [(p0, flat_z), (p1, flat_z), (p2, flat_z), (p3, flat_z), (p4, flat_y), (p5, flat_y)]), ()))

    # knee lead, femur part (R28, no closed holes): hip axis -> along the femur in the loop plane ->
    # in to the -y face past the hip box and up it -> along the top face's centre line, tied at
    # FEMUR_TIE_SLOTS -> over the +y edge and down into the channel's last bay (open to +y) -> along
    # the groove line through the far-end wall's slot and the arm's groove -> plug 0
    r = _femur_route()
    k0, k1, k2 = _port_run(knee, gk, 0)
    out.append(KeepOut("knee_lead_femur", "femur", _ribbon(
        [(Vector(r.axis.X, y_hip, r.axis.Z), flat_y), (Vector(r.x_up, y_hip, r.axis.Z), flat_y),
         (Vector(r.x_up, r.y_web, r.axis.Z), flat_x), (Vector(r.x_up, r.y_web, r.z_over), flat_x),
         (Vector(r.x_up, r.y_top, r.z_over), flat_x), (Vector(r.x_drop, r.y_top, r.z_over), flat_y),
         (Vector(r.x_drop, r.y_open, r.z_over), flat_x), (Vector(r.x_drop, r.y_open, r.z_under), flat_x),
         (Vector(r.x_drop, k2.Y, r.z_under), flat_x), (Vector(r.x_drop, k2.Y, k2.Z), flat_z),
         (k2, flat_z), (k1, flat_z), (k0, flat_z)]), ()))

    # coxa lead: plug 1, stacked one lead thickness nearer the servo -> arm and spine slots -> along the
    # spine's inner face to the tie line (COXA_TIE_Y) -> up it between the tie slot pairs
    r0, r1, r2 = _port_run(hip, gh, 1, lift=t)
    x_face = P.COXA_SPINE_X - t / 2
    r3, r4 = Vector(x_face, r2.Y, r2.Z), Vector(x_face, P.COXA_TIE_Y, r2.Z)
    r5 = Vector(x_face, P.COXA_TIE_Y, max(P.COXA_TIE_Z) + P.FEMUR_TIE_SLOT[0])
    out.append(KeepOut("coxa_lead", "coxa", _ribbon(
        [(r0, flat_z), (r1, flat_z), (r2, flat_z), (r3, flat_z), (r4, flat_z), (r5, flat_y)]), ()))

    # slack loops on both pitch axes
    hip_loop = _loop(bracket.datums["femur_axis"], hip_face, hip_face + hip_side * w)
    knee_loop = _loop(femur.datums["knee_axis"], knee_face, knee_face + knee_side * w)
    out += [KeepOut("hip_loop", "coxa", hip_loop, ()), KeepOut("knee_loop", "femur", knee_loop, ())]
    return tuple(out)


def keep_outs(angles_deg: Sequence[float]) -> list[Shape]:
    """The bus-cable keep-outs posed in the leg frame."""
    locs = link_locations(angles_deg)
    return [k.shape.moved(locs[k.link]) for k in keep_out_parts()]


# --- collisions ---

def _apart(a: Shape, b: Shape) -> bool:
    ba, bb = a.bounding_box(), b.bounding_box()
    return (ba.min.X > bb.max.X or bb.min.X > ba.max.X or ba.min.Y > bb.max.Y or bb.min.Y > ba.max.Y
            or ba.min.Z > bb.max.Z or bb.min.Z > ba.max.Z)


def _overlap(a: Shape, b: Shape) -> float:
    if _apart(a, b):
        return 0.0
    common = a & b                                   # a Solid's intersection is None when empty
    return 0.0 if common is None else common.volume


def _between(a: str, b: str, angles_deg: Sequence[float]) -> tuple[float, float, float]:
    """Only the joints between links a and b set their relative pose: zero the others."""
    i, j = sorted((LINKS.index(a), LINKS.index(b)))
    return tuple(round(float(angles_deg[k]), 6) if i < k <= j else 0.0 for k in range(3))


@functools.cache
def _solid_hits(a: str, b: str, rel: tuple[float, float, float]) -> tuple[tuple[str, str, float], ...]:
    locs = link_locations(rel)
    out = []
    for la, sa in _link_solids()[a]:
        pa = sa.moved(locs[a])
        for lb, sb in _link_solids()[b]:
            v = _overlap(pa, sb.moved(locs[b]))
            if v > P.COLLISION_VOL:
                out.append((la, lb, round(v, 3)))
    return tuple(out)


@functools.cache
def _keep_out_hits(k_link: str, s_link: str, rel: tuple[float, float, float]) -> tuple[tuple[str, str, float], ...]:
    locs = link_locations(rel)
    out = []
    for k in keep_out_parts():
        if k.link != k_link:
            continue
        shape = k.shape.moved(locs[k_link])
        for label, solid in _link_solids()[s_link]:
            if label in k.mates:
                continue
            v = _overlap(shape, solid.moved(locs[s_link]))
            if v > P.COLLISION_VOL:
                out.append((k.name, label, round(v, 3)))
    return tuple(out)


def keep_out_hits(angles_deg: Sequence[float]) -> list[tuple[str, str, float]]:
    """(keep-out, solid, volume) for every solid entering a keep-out other than its mates."""
    return [h for kl in LINKS for sl in LINKS for h in _keep_out_hits(kl, sl, _between(kl, sl, angles_deg))]


def collisions(angles_deg: Sequence[float]) -> list[tuple[str, str, float]]:
    """(a, b, volume) for every collision at this pose: solids of different links, then keep-outs."""
    pairs = [(a, b) for i, a in enumerate(LINKS) for b in LINKS[i + 1:]]
    solids = [h for a, b in pairs for h in _solid_hits(a, b, _between(a, b, angles_deg))]
    return solids + keep_out_hits(angles_deg)


# --- assembly and cable checks (the leg tests and cad.checks.run_all call them) ---

def _keep_out(name: str) -> KeepOut:
    return next(k for k in keep_out_parts() if k.name == name)


def lay_in_problems(name: str) -> list[str]:
    """R28, at one lay-in station: stock leads have plugs crimped on both ends, so no lead passes a closed hole. A plug
    (BUS_PLUG as carried on the lead: its depth along the lead, its thin side across the slot) laid in sideways along a
    straight line from the open face down to the lead clears the part and reaches the lead. What fails, if anything."""
    st = next(s for s in lay_in_stations() if s.name == name)
    part = dict(_link_solids()[st.link])[{"coxa": "coxa_bracket", "femur": "femur"}[st.link]]
    plug = lay_in_plug(st)
    out = [f"the plug meets the part {t} mm out" for t, _, _ in path_overlaps(plug, [part], tuple(st.into), step=1.0)]
    if not plug.is_inside(Vector(*st.point)):
        out.append("the laid-in plug doesn't reach the lead")
    return out


def knee_lead_lay_in_overlaps() -> list[tuple[float, int, float]]:
    """R28: the knee lead is laid into the femur's groove from the servo cavity before the knee STS3215 goes in (its
    plug end out through the window); the servo then slides in, far end first, past the laid lead: path_overlaps of
    the servo against the lead's keep-out."""
    femur = _parts()[1]
    servo = vendor_parts.load("sts3215").solid.moved(femur.datums["tibia_servo"])
    lead = _keep_out("knee_lead_femur").shape
    return path_overlaps(servo, [lead], tuple(femur.datums["tibia_servo"].x_axis.direction), step=2.0)


def _plug_joint(joint: str) -> tuple:
    bracket, femur = _parts()[:2]
    return {"hip": (bracket, "femur_servo"), "knee": (femur, "tibia_servo")}[joint]


def plug_on_overlaps(joint: str) -> list[tuple[float, int, float]]:
    """With the servo seated in its holder ("hip": the STS3250 in the bracket, "knee": the STS3215 in the femur), each
    plug goes on straight along its pins (servo +z) through the arm's window, clear of the holder: path_overlaps of
    both plugs, step 1 mm."""
    part, datum = _plug_joint(joint)
    servo = part.datums[datum]
    out = []
    for i in (0, 1):
        plug = _keep_out(f"{joint}_plug_{i}").shape
        out += path_overlaps(plug, [part.solid], tuple(servo.z_axis.direction), step=1.0)
    return out


def plugs_before_servo_overlap(joint: str) -> float:
    """mm^3, the most the plugs (fitted before the servo goes in) would cut into the holder as the servo slides in far
    end first: why the plugs go on after the servo is seated (the leg tests pin it above COLLISION_VOL)."""
    part, datum = _plug_joint(joint)
    plugs = _keep_out(f"{joint}_plug_0").shape + _keep_out(f"{joint}_plug_1").shape
    slide = path_overlaps(plugs, [part.solid], tuple(part.datums[datum].x_axis.direction))
    return max((v for _, _, v in slide), default=0.0)


def rider_overlaps(joint: str, shift: float) -> list[tuple[float, int, float]]:
    """Assembly order (R25): servos seated, plugs on and leads laid in their grooves, then each rider slides on (R19:
    "hip", the femur along HIP_INSERT_DIR; "knee", the tibia link, its shank bolted on and its cap pressed on, along
    KNEE_INSERT_DIR), shifted `shift` along its axis, without touching its holder's plugs or leads: path_overlaps
    against the holder's keep-outs."""
    if joint == "hip":
        a, link, holder, direction = (0.0, P.HIP_INSERT_FEMUR_DEG, 0.0), "femur", "coxa", P.HIP_INSERT_DIR
    else:
        a, link, holder, direction = (0.0, 0.0, P.KNEE_INSERT_DEG - 90.0), "tibia", "femur", P.KNEE_INSERT_DIR
    loc = Location((0, shift, 0)) * link_locations(a)[link]
    solids = [s for _, s in _link_solids()[link]]
    rider = (solids[0] if joint == "hip" else Part(Compound(solids).wrapped)).moved(loc)
    obstacles = [s for k, s in zip(keep_out_parts(), keep_outs(a)) if k.link == holder]
    return path_overlaps(rider, obstacles, direction)


@functools.cache
def keep_out_sweep_hits(joint: str) -> dict[tuple[float, float, float], list]:
    """Pose -> keep_out_hits wherever a solid enters a plug, lead or loop keep-out over a joint's range ("femur":
    every CABLE_SWEEP_STEP_DEG[0], "knee": every CABLE_SWEEP_STEP_DEG[1]), the other joints at the walk stance."""
    base = list(STANCES["walk"].sim_angles_deg())
    if joint == "femur":
        poses = [(0.0, f, base[2]) for f in _even(*P.FEMUR_RANGE_DEG, P.CABLE_SWEEP_STEP_DEG[0])]
    else:
        poses = [(0.0, base[1], k - 90.0) for k in _even(*P.KNEE_RANGE_DEG, P.CABLE_SWEEP_STEP_DEG[1])]
    return {a: h for a in poses if (h := keep_out_hits(a))}


def _even(lo: float, hi: float, step: float) -> list[float]:
    """lo..hi in equal steps of at most `step`, both ends included."""
    n = math.ceil((hi - lo) / step)
    return [lo + (hi - lo) * i / n for i in range(n + 1)]


def coxa_sweep() -> list[float]:
    """The coxa sweeps' angles: COXA_RANGE_DEG in equal steps of at most COXA_SWEEP_STEP_DEG, both ends included
    (at +-42: -42, -28, -14, 0, 14, 28, 42)."""
    return _even(*P.COXA_RANGE_DEG, P.COXA_SWEEP_STEP_DEG)


def knee_lead_arm_problems() -> list[str]:
    """R25: in the knee box (from the far-end wall on) the knee plugs and the lead stay MIN_WALL inside the femur arm's
    outer face, which the tibia's idler cheek passes PITCH_AXIAL_GAP + PITCH_ASSY_CLEAR / 2 (1.15 mm) outside, so
    nothing of the lead sits where the cheek could pinch it. What fails, if anything."""
    g, s = P.STS3215_GEOM, pitch_stack(P.STS3215_GEOM)
    knee = _parts()[1].datums["tibia_servo"]
    arm_face = _at(knee, 0, 0, s.arm_out).Y
    x_box = _at(knee, g.body[0] - g.shaft_from_end + P.SERVO_CLEAR, 0, 0).X     # far-end wall, servo side
    box = _box(x_box, x_box + 2 * _REACH, -_REACH, _REACH, -_REACH, _REACH)
    out = [name for name in ("knee_plug_0", "knee_plug_1", "knee_lead_femur")
           if (_keep_out(name).shape & box).bounding_box().max.Y + P.MIN_WALL > arm_face + 1e-9]
    gap = _at(knee, 0, 0, s.idler_cheek_in).Y - arm_face
    if abs(gap - (P.PITCH_AXIAL_GAP + P.PITCH_ASSY_CLEAR / 2)) > 1e-6:
        out.append(f"the idler cheek passes {gap:.2f} mm off the arm")
    return out


def _tie_band(pair, s0: float, s1: float, between: bool = False) -> Part:
    """A box over a tie pair's footprint (from one slot's outer edge to the other's, the slots' width along), from s0
    to s1 along the pair's `out` (measured as point . out). between: only the span between the slots' facing edges."""
    a, b = (c.bounding_box() for c in pair.slots)
    amin, amax, bmin, bmax = (tuple(v) for v in (a.min, a.max, b.min, b.max))
    k = max(range(3), key=lambda i: abs(pair.out[i]))
    lo = [min(amin[i], bmin[i]) for i in range(3)]
    hi = [max(amax[i], bmax[i]) for i in range(3)]
    if between:
        j = max((i for i in range(3) if i != k), key=lambda i: abs(amin[i] + amax[i] - bmin[i] - bmax[i]))
        lo[j], hi[j] = min(amax[j], bmax[j]), max(amin[j], bmin[j])
    lo[k], hi[k] = sorted((s0 * pair.out[k], s1 * pair.out[k]))
    return _box(lo[0], hi[0], lo[1], hi[1], lo[2], hi[2])


def tie_problems(link: str) -> list[str]:
    """Each zip-tie slot pair on a link's part ("coxa": the bracket, "femur": the femur) can tie its lead: no lead
    keep-out lies over a slot's mouth; the tie's band over the open face (1 mm deep, beyond a lead lying on that face)
    and its run behind the wall (1 mm past the back face) are free of leads; and a lead passes under the band, between
    the two slots. What fails, if anything."""
    pairs = {"coxa": coxa_bracket, "femur": femur_mod}[link].tie_slot_pairs()
    leads = [k.shape for k in keep_out_parts() if k.link == link and "lead" in k.name]
    t = P.BUS_LEAD[1]
    out = []
    for pair in pairs:
        where = tuple(round(v, 1) for v in pair.slots[0].center())
        if any(_overlap(cut, lead) >= P.CLEAR_VOL for cut in pair.slots for lead in leads):
            out.append(f"a lead over a slot's mouth at {where}")
        over = _tie_band(pair, pair.face + t, pair.face + t + 1.0)
        behind = _tie_band(pair, pair.back - 1.0, pair.back)
        under = _tie_band(pair, pair.back, pair.face + t, between=True)
        if any(_overlap(over, lead) >= P.CLEAR_VOL for lead in leads):
            out.append(f"a lead crosses the band over the face at {where}")
        if any(_overlap(behind, lead) >= P.CLEAR_VOL for lead in leads):
            out.append(f"a lead crosses the run behind the wall at {where}")
        if not any(_overlap(under, lead) > P.COLLISION_VOL for lead in leads):
            out.append(f"no lead to tie at {where}")
    return out


def knee_lead_tie_problems() -> list[str]:
    """The knee lead's slack loop has a tie at each end: a pair through the bracket arm in COXA_KNEE_CABLE_X, where the
    lead leaves the arm's slot (its slots either side of the lead), and the femur's first pair in the first bay past
    the hip box (before FEMUR_RIBS[0]). What fails, if anything."""
    x0, x1 = P.COXA_KNEE_CABLE_X
    out = []
    if not any(x0 <= a.center().X <= x1 and a.center().Z * b.center().Z < 0
               for a, b in (pair.slots for pair in coxa_bracket.tie_slot_pairs())):
        out.append("no tie where the knee lead leaves the bracket arm")
    first = min(pair.slots[0].center().X for pair in femur_mod.tie_slot_pairs())
    if not P.FEMUR_HIP_BOX_END < first < P.FEMUR_RIBS[0]:
        out.append(f"the femur's first tie at x {first:.1f} is not in the first bay")
    return out


# --- range of motion ---

def _grid(lo: float, hi: float, step: float) -> list[float]:
    n = int(math.floor((hi - lo) / step + 1e-9))
    return [lo + k * step for k in range(n + 1)] + ([hi] if lo + n * step < hi - 1e-9 else [])


def _knee_floor(femur_deg: float, step_deg: float) -> float:
    """The smallest clear knee angle at this femur angle (coxa 0): stepped up from the bottom of
    KNEE_RANGE_DEG every step_deg, then refined to ROM_RESOLUTION_DEG."""
    lo, hi = P.KNEE_RANGE_DEG

    def clear(k: float) -> bool:
        return not collisions((0.0, femur_deg, k - 90.0))
    if clear(lo):
        return lo
    coarse = _grid(lo, hi, step_deg)
    for prev, k in zip(coarse, coarse[1:]):
        if clear(k):
            return next(v for v in _grid(prev, k, P.ROM_RESOLUTION_DEG) if clear(v))
    raise ValueError(f"no clear knee angle at femur {femur_deg}")


def rom_report(step_deg: float = 10) -> dict[str, float]:
    """Reachable joint limits without collision, capped at the parameter ranges (brief
    convention: femur from level, knee included angle). Each joint steps over its range from the
    low end (every step_deg, and the high end) with the other joints at a stance; its reach is the
    run of clear samples holding the stance's own angle, and the limits are its ends, the most
    restrictive over the walk, low and tall stances.

    "knee_min_at_femur_min" is the coupled limit (R27): with the femur at the bottom of its range
    the foot reaches under the yaw axis, so the knee folds only to this (to ROM_RESOLUTION_DEG)."""
    out: dict[str, float] = {}
    for name, rng, idx, offset in (("femur", P.FEMUR_RANGE_DEG, 1, 0.0), ("knee", P.KNEE_RANGE_DEG, 2, 90.0)):
        grid = _grid(*rng, step_deg)
        lows, highs = [], []
        for st in STANCES.values():
            base = list(st.sim_angles_deg())
            here = base[idx] + offset

            def clear(v: float) -> bool:
                a = list(base)
                a[idx] = v - offset
                return not collisions(a)
            if not clear(here):
                raise ValueError(f"the {st.name} stance itself collides: {collisions(base)}")
            below = [v for v in grid if v < here][::-1]
            above = [v for v in grid if v > here]
            lo = hi = here
            for v in below:
                if not clear(v):
                    break
                lo = v
            for v in above:
                if not clear(v):
                    break
                hi = v
            lows.append(lo)
            highs.append(hi)
        out[f"{name}_min"], out[f"{name}_max"] = max(lows), min(highs)
    out["knee_min_at_femur_min"] = _knee_floor(P.FEMUR_RANGE_DEG[0], step_deg)
    return out


# --- renders and rom.json ---

_COLOURS = {"coxa_bracket": (0.55, 0.65, 0.8, 1.0), "sts3250": (0.15, 0.15, 0.18, 1.0),
            "femur": (0.9, 0.6, 0.25, 1.0), "belly_plate": (0.9, 0.6, 0.25, 1.0), "sts3215": (0.15, 0.15, 0.18, 1.0),
            "tibia": (0.8, 0.3, 0.3, 1.0), "tibia_shank": (0.8, 0.3, 0.3, 1.0), "foot_cap": (0.2, 0.2, 0.2, 1.0)}
_KEEP_OUT_RGBA = (0.1, 0.8, 0.9, 0.7)


def colour(label: str) -> tuple[float, float, float, float]:
    """A leg solid's render colour by its label (link_solids)."""
    return _COLOURS[label]


def render(out_dir: Path, stances: Sequence[str] = ("walk", "low", "tall"),
           views: Sequence[str] = ("iso", "side", "front")) -> list[Path]:
    """The posed leg (keep-outs in cyan) per stance and view: out_dir/leg_<stance>_<view>.png.
    The front view looks along +y, at the leg plane."""
    from cad.render import render_png                                  # mujoco only when rendering
    paths = []
    for name in stances:
        a = STANCES[name].sim_angles_deg()
        items = [(s, colour(label)) for label, s in posed(a)] + [(k, _KEEP_OUT_RGBA) for k in keep_outs(a)]
        for view in views:
            paths.append(render_png(items, Path(out_dir) / f"leg_{name}_{view}.png", view=view))
    return paths


def main(argv: Sequence[str] | None = None) -> int:
    ap = argparse.ArgumentParser(prog="python -m cad.leg")
    ap.add_argument("--out", type=Path, default=Path(__file__).parent / "out")
    args = ap.parse_args(argv)
    args.out.mkdir(parents=True, exist_ok=True)
    rom = rom_report()
    (args.out / "rom.json").write_text(json.dumps(rom, indent=2) + "\n", encoding="utf-8")
    print(json.dumps(rom))
    for p in render(args.out / "renders"):
        print(p)
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
