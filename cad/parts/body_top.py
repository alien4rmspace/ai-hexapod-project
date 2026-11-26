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
Print pose: on its top face, without supports: the pads, the thickenings and the pad's nut pockets
open upward; the counterbores' steps are short bridges.
"""
from __future__ import annotations

import functools

from build123d import Location, Part

from cad import body
from cad import params as P
from cad import vendor_parts
from cad.fasteners import clearance_hole, counterbore, nut_pocket
from cad.part import BuiltPart
from cad.parts import body_spacer, coxa_bracket
from cad.parts.coxa_bracket import _zcyl
from cad.parts.femur import _EPS, _OVER, _at, _box, case_screw_holes, hub_slot, pitch_stack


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


def _windows():
    """Lightening windows (plan) inside BODY_TOP_WEB of the edges, clear of the hips, the spacer walls
    and the arm pad, split by webs along y = 0 and across the middle of the free span."""
    web = P.BODY_TOP_WEB
    keep = [body.hip_keep(P.BODY_HIP_MARGIN, leads=False).moved(body.hip_location(n)) for n in body.LEG_NAMES]
    bx, by = P.BODY_SPACER_BOSS
    x0, x1 = body_spacer.columns()
    keep += [body._rect(x0 - bx / 2 - web, x1 + bx / 2 + web, -by / 2 - web, by / 2 + web).moved(loc)
             for loc in body.spacer_locations()]
    a = P.ARM_PAD_HALF + web
    keep.append(body._rect(P.ARM_PAD_X - a, P.ARM_PAD_X + a, -a, a))
    return body.windows(_sheet(), web, keep + body.cross_webs(web))


@functools.cache
def build() -> BuiltPart:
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

