"""Body top plate: the six coxa STS3215s' top, their yaw holder plate, and the arm pad.

Body frame (cad.body). One flat PETG sheet on `cad.body.plate_outline`, z 33.15 .. 37.15, lying on the
coxa housings' tops; its top face stays flat (the brackets' horn arms sweep 1 mm above it).
- At each hip it is the yaw stack's holder plate: the stack's plate_hole_d round the hip axis, slotted
  out along the leg to the plate's edge (R19, `hub_slot` against COXA_INSERT_DIR), so the one-piece
  bracket slides on from outside with both plates and the coxa servo in place.
- The coxa servo's top case screws (the far-end pair, supplied) pass it, counterbored flush with
  SERVO_SCREW_GRIP of plate under their heads; small pads under it fill the housing's recess round
  their mouths, trimmed to the servo.
- Arm pad (brief section 6) at the front centre: ARM_MOUNT_HOLES x M3_CLEAR on the ARM_MOUNT_PITCH square
  round (ARM_PAD_X, 0), the plate thickened to ARM_PAD_T under it, an M3 nut pocket from the underside
  under each hole (the arm's screws come with the arm), ARM_PASS_D cable pass-through at its centre
  into the body. Its local ribs are the two spacer walls either side (ARM_PAD_RIB_Y), bolted into both
  plates.
- Cut away over the battery bay (BATT_W + 2 BATT_CLEAR wide, from BATT_BAY_FRONT_X back): the 56 mm
  pack stands taller than the 38 mm between the plates.
- Spacer walls bolt to it from above: over each wall the plate is thickened down to BODY_TOP_SPACER_T,
  so the M3 heads sit counterbored flush with MIN_WALL under them. Nothing stands on its top face.
- Lightening windows inside BODY_TOP_WEB webs, clear of the hips, the spacer walls and the pad, split
  by webs along y = 0 and across the middle.
- Task 12: the deck's posts stand on it at DECK_POSTS; under each a boss (DECK_NUT_BOSS, DECK_NUT_BOSS_T below
  the plate) holds the post's M3 nut in a NutSlot, its channel out of the boss's outer face. The corner legs'
  bus leads rise through openings their far plugs pass (`lead_openings`); the middle legs' use the windows.
- The leg redesign's Task 9 (spec s7.4, R48): at each hip a cradle round the coxa servo's output end, so its four case
  screws no longer carry its sideways load alone: a cheek hanging from the plate's underside beside each of the
  housing's flat side faces, a crush rib on each (`cradle_ribs`, cad.parts.crush_rib) running along the plate's way
  down onto the servo, its lead-in at the lower end. The ribs are fused on after every cut (`build`, `without_ribs`).
  Open toward the output end, where the hub slot runs out; inside the coxa lead's slack loop (COXA_LOOP_R[0]).
Print pose: on its top face, without supports: the pads, the thickenings and the pad's nut pockets
open upward; the counterbores' steps are short bridges. The cradles' cheeks stand up, their ribs upright with their
lead-ins on top and their lower ends CRUSH_RIB_H ledges, short bridges (G1).
"""
from __future__ import annotations

import dataclasses
import functools

from build123d import Location, Part, Plane

from cad import body
from cad import params as P
from cad import vendor_parts
from cad.fasteners import NutSlot, clearance_hole, counterbore, nut_pocket, nut_slot
from cad.part import BuiltPart
from cad.parts import body_spacer, coxa_bracket, crush_rib
from cad.parts.coxa_bracket import _zcyl
from cad.parts.femur import _EPS, _OVER, _at, _box, _frame, case_screw_holes, hub_slot, pitch_stack


def _top_holes() -> list[tuple[float, float, float]]:
    """The coxa servo's top case holes in use (the far-end pair), servo frame."""
    g = P.STS3215_GEOM
    return [h for h in case_screw_holes(g) if h[2] > -g.body[2] / 2]


def arm_holes() -> list[tuple[float, float]]:
    """The arm pad's bolt holes (x, y), body frame."""
    h = P.ARM_MOUNT_PITCH / 2
    if P.ARM_MOUNT_HOLES != 4:
        raise ValueError("the arm pad is laid out for four bolts on a square")
    return [(P.ARM_PAD_X + sx * h, sy * h) for sx in (-1, 1) for sy in (-1, 1)]


@functools.cache
def _hip_pads() -> Part:
    """The pads filling the housing's recess round the top case screws' mouths, leg frame."""
    zi = body.top_z()[0]
    servo = coxa_bracket.build().datums["coxa_servo"]
    r_pad = P.SERVO_SCREW_CBORE_D / 2 + P.MIN_WALL
    pads = [_box(p.X - r_pad, p.X + r_pad, p.Y - r_pad, p.Y + r_pad, p.Z, zi + _EPS)
            for p in (_at(servo, *h) for h in _top_holes())]
    return Part((pads[0] + pads[1] - vendor_parts.load("sts3215").solid.moved(servo)).wrapped)


@functools.cache
def _hip_cuts() -> Part:
    """Everything cut at a hip, leg frame: the hub slot and the top case screws."""
    s = pitch_stack(P.STS3215_GEOM)
    zo = body.top_z()[1]
    servo = coxa_bracket.build().datums["coxa_servo"]
    out = hub_slot(s, servo, P.COXA_INSERT_DIR, reach=P.COXA_SPINE_X + _OVER)
    for h in _top_holes():
        p = _at(servo, *h)
        out += _zcyl(P.SERVO_SCREW_CLEAR / 2, p.Z - _EPS, zo + _OVER, p.X, p.Y)
        out += _zcyl(P.SERVO_SCREW_CBORE_D / 2, p.Z + P.SERVO_SCREW_GRIP, zo + _OVER, p.X, p.Y)
    return Part(out.wrapped)


def _sheet():
    """The plate's plan: the outline less the battery bay."""
    half_bay = P.BATT_W / 2 + P.BATT_CLEAR
    bay = body._rect(P.BODY_REAR_X - _OVER, P.BATT_BAY_FRONT_X, -half_bay, half_bay)
    return body._one(body.plate_outline().cut(bay))


def deck_nut_slot(x: float, y: float) -> NutSlot:
    """The nut for the deck post at (x, y) (Task 12): in the boss under the plate, +z up toward the screw's
    head on the deck, its channel out of the boss's outer face (away from the body's centre line)."""
    z_face = body.top_z()[0] - P.DECK_NUT_BOSS_T + P.M3_NUT_WALL
    return NutSlot(_frame((x, y, z_face), (0, 0, 1), (0, 1 if y > 0 else -1, 0)))


def lead_openings():
    """Where the corner legs' bus leads rise through the plate (plan, Task 12): the far plug (BUS_PLUG, its long
    side along x) passes with 0.5 round it (BUS_CABLE_W across); the middle legs' leads use the window by the
    centre."""
    w, ln = P.BUS_CABLE_W, P.BUS_PLUG[1] + 1.0
    return [body._rect(sx * P.BODY_LEAD_RISE_X - ln / 2, sx * P.BODY_LEAD_RISE_X + ln / 2,
                       sy * P.BODY_LEAD_RISE_Y - w / 2, sy * P.BODY_LEAD_RISE_Y + w / 2)
            for sx in (-1, 1) for sy in (-1, 1)]


def _windows():
    """Lightening windows (plan) inside BODY_TOP_WEB of the edges, clear of the hips, the spacer walls,
    the arm pad, the deck's nut bosses and the lead openings, split by webs along y = 0 and across the middle
    of the free span."""
    web = P.BODY_TOP_WEB
    keep = [body.hip_keep(P.BODY_HIP_MARGIN, leads=False).moved(body.hip_location(n)) for n in body.LEG_NAMES]
    bx, by = P.BODY_SPACER_BOSS
    x0, x1 = body_spacer.columns()
    keep += [body._rect(x0 - bx / 2 - web, x1 + bx / 2 + web, -by / 2 - web, by / 2 + web).moved(loc)
             for loc in body.spacer_locations()]
    a = P.ARM_PAD_HALF + web
    keep.append(body._rect(P.ARM_PAD_X - a, P.ARM_PAD_X + a, -a, a))
    b = P.DECK_NUT_BOSS / 2 + web
    keep += [body._rect(x - b, x + b, y - b, y + b) for x, y in P.DECK_POSTS]
    for f in lead_openings():
        bb = f.bounding_box()
        w = P.MIN_WALL
        keep.append(body._rect(bb.min.X - w, bb.max.X + w, bb.min.Y - w, bb.max.Y + w))
    return body.windows(_sheet(), web, keep + body.cross_webs(web))


# --- the leg redesign's Task 9 (spec s7.4, R48): the coxa servo's cradle ---

def cradle_ribs(leg_name: str) -> list[crush_rib.Rib]:
    """The coxa STS3215's crush ribs at the hip `leg_name` (spec s7.4, R48; cad.parts.crush_rib), body frame: one on
    each of the housing's flat side faces (servo +-y) at CRADLE_RIB_X along it (its output end), placed from the frame
    the plate's pads and cuts at the hip take (body.coxa_servo_location). Each plane lies SERVO_CLEAR off the housing's
    face as the STS3215 STEP measures it (ARM_PAN_HOUSING[1]), so each crushes FIT_CRUSH. Each runs up the servo
    (servo +z), CRADLE_RIB_L long to CRADLE_RIB_Z, from its lead-in at the lower end, where the housing enters as the
    plate is lowered on. In the print pose (on the plate's top face) that stands it upright: no skew."""
    servo = body.coxa_servo_location(leg_name)
    s, y = Plane(servo), P.ARM_PAN_HOUSING[1] + P.SERVO_CLEAR
    out = []
    for side, label in ((1.0, "+y"), (-1.0, "-y")):
        origin = _at(servo, P.CRADLE_RIB_X, side * y, P.CRADLE_RIB_Z - P.CRADLE_RIB_L)
        plane = Plane(origin=origin, x_dir=s.z_dir, z_dir=-side * s.y_dir)
        out.append(crush_rib.Rib(f"{leg_name} cradle servo {label}", plane, P.CRADLE_RIB_L))
    return out


def _cheek(r: crush_rib.Rib) -> Part:
    """The cheek a cradle rib stands on (body frame): CRADLE_WALL thick behind the rib's plane, CRADLE_CHEEK_W along the
    servo centred on the rib, from the rib's lower end up _EPS into the plate's underside."""
    w, h = P.CRADLE_CHEEK_W / 2, body.top_z()[0] - r.plane.origin.Z + _EPS
    return _box(0.0, h, -w, w, -P.CRADLE_WALL, 0.0).moved(r.plane.location)


@functools.cache
def build() -> BuiltPart:
    """The plate: every cut made and the cradles' cheeks on (`_bare`), then the coxa servos' crush ribs
    (`cradle_ribs`) fused on."""
    bare = _bare()
    ribs = [crush_rib.solid(r) for n in body.LEG_NAMES for r in cradle_ribs(n)]
    return dataclasses.replace(bare, solid=Part((bare.solid + ribs).wrapped))


def without_ribs() -> Part:
    """The plate's solid before its crush ribs are fused on: what body.body_solid_overlaps takes (the ribs stand into
    the coxa servos by design, and `cradle_problems` checks them)."""
    return _bare().solid


def cradle_problems() -> list[str]:
    """R48: at every hip the coxa servo's cradle ribs against its STEP, seated (crush_rib.crush_problems): each crushes
    as designed, and the plate less its ribs clears the servo. What fails, if anything."""
    top, servo = build().solid, vendor_parts.load("sts3215").solid
    out = []
    for n in body.LEG_NAMES:
        out += crush_rib.crush_problems(cradle_ribs(n), servo.moved(body.coxa_servo_location(n)), top)
    return out


@functools.cache
def _bare() -> BuiltPart:
    """The plate with every cut made and the cradles' cheeks on, before its crush ribs are fused on (`build`)."""
    zi, zo = body.top_z()
    solid = body.prism(_sheet(), zi, zo)
    a = P.ARM_PAD_HALF
    solid += _box(P.ARM_PAD_X - a, P.ARM_PAD_X + a, -a, a, zo - P.ARM_PAD_T, zi + _EPS)
    solid -= body.prism(_windows(), zi - _OVER, zo + _OVER)
    pads, cuts = _hip_pads(), _hip_cuts()
    for n in body.LEG_NAMES:
        solid += pads.moved(body.hip_location(n))
    for n in body.LEG_NAMES:
        solid -= cuts.moved(body.hip_location(n))

    # arm pad: bolt holes, a nut pocket from the underside under each, the cable pass-through
    z_pad = zo - P.ARM_PAD_T
    pockets = []
    for x, y in arm_holes():
        solid -= clearance_hole(P.ARM_PAD_T + 2 * _OVER).moved(Location((x, y, z_pad - _OVER)))
        loc = Location((x, y, z_pad))                       # pocket opening on the underside, +z into it
        solid -= nut_pocket().moved(Location((x, y, z_pad - _EPS)))
        pockets.append(loc)
    solid -= _zcyl(P.ARM_PASS_D / 2, z_pad - _OVER, zo + _OVER, P.ARM_PAD_X, 0.0)

    # spacer walls: the plate thickened down over each, an M3 from above into each column, its head
    # counterbored flush
    bx, by = P.BODY_SPACER_BOSS
    x0, x1 = body_spacer.columns()
    z_under = zo - P.BODY_TOP_SPACER_T
    for loc in body.spacer_locations():
        solid += _box(x0 - bx / 2, x1 + bx / 2, -by / 2, by / 2, z_under, zi + _EPS).moved(loc)
        for x in (x0, x1):
            solid -= clearance_hole(P.BODY_TOP_SPACER_T + 2 * _OVER).moved(loc * Location((x, 0, z_under - _OVER)))
            solid -= counterbore(P.M3_HEAD_H + _OVER).moved(loc * Location((x, 0, zo - P.M3_HEAD_H)))

    # deck posts (Task 12): a boss under the plate at each, the post's M3 into a NutSlot in it
    b = P.DECK_NUT_BOSS / 2
    for x, y in P.DECK_POSTS:
        solid += _box(x - b, x + b, y - b, y + b, zi - P.DECK_NUT_BOSS_T, zi + _EPS)
    for x, y in P.DECK_POSTS:
        slot = deck_nut_slot(x, y)
        solid -= clearance_hole(P.PITCH_PLATE_T + P.DECK_NUT_BOSS_T + 2 * _OVER).moved(
            Location((x, y, zi - P.DECK_NUT_BOSS_T - _OVER)))
        solid -= nut_slot(b + _OVER).moved(slot)
        pockets.append(slot)
    # the corner legs' bus leads rise through openings their plugs pass (Task 12)
    solid -= body.prism(lead_openings(), zi - _OVER, zo + _OVER)
    # the coxa servos' cradles (the leg redesign's Task 9): the cheek behind each crush rib, after every cut
    solid += [_cheek(r) for n in body.LEG_NAMES for r in cradle_ribs(n)]
    solid = Part(solid.wrapped)

    turn = Location((0, 0, 0), (180, 0, 0))                 # print pose: on its top face
    bb = solid.moved(turn).bounding_box()
    print_location = Location((-bb.min.X, -bb.min.Y, -bb.min.Z)) * turn
    datums = {"arm_pad": Location((P.ARM_PAD_X, 0, zo))}    # the pad's top face centre, +z up
    return BuiltPart(
        name="body_top", solid=solid, material="PETG", print_class="frame",
        print_location=print_location, datums=datums,
        screws=[], nuts=len(pockets), nut_pockets=pockets,
    )

