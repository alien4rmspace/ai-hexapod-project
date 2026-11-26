"""Body bottom plate: the floor of the body, the six coxa STS3215s' footing and their yaw holder arm.

Body frame (cad.body). One flat PETG sheet on `cad.body.plate_outline`, z -11.85 .. -4.85.
- At each hip it is the yaw stack's holder arm (pitch_stack(STS3215_GEOM) on end): a closed M3 hole
  for the coxa idler axle on the hip axis through the stack's spacer boss (PITCH_SPACER_D standing
  PITCH_AXIAL_GAP under the plate, the 623's inner race clamped on it), and the axle's nut in a
  side-loaded slot inside the plate (`axle_nut_slot`, R21: captured on both faces by the stack's
  2.1 mm, its channel running out along the leg to the plate's edge, so the nut goes in with the coxa
  servo fitted and before the bracket goes on). The plate owns the six M3 x 10 axles and their nuts
  (grip 7.1, head on the bracket's clamped 623 inner race).
- Each coxa servo's far end stands on a pad (body_servo_pad) round its bottom case screws, which come
  up from below through clearance for their heads in the plate.
- Bus cable (cad.body.lead_routes): under the servo's connector a window through the plate, where both
  plugs go on from below with the servo seated. Plug 0's lead (the coxa lead) turns in the window, out
  past the servo's -y flank, and lies on the plate's top along that flank to a zip-tie slot pair
  through the plate past the servo's near end; the strap runs flush in a TIE_STRAP_RECESS channel in
  the underside (the bracket's idler arm passes 1.15 mm below). Plug 1's lead (the body's bus) runs
  inward in a groove (FEMUR_CABLE_GROOVE x BUS_CABLE_W) under the servo and its pad to BODY_LEAD_EXIT_X.
- Spacer walls stand on it, each column bolted from below (M3 head counterbored flush).
- The battery bay (BATT_W + 2 BATT_CLEAR wide, from BATT_BAY_FRONT_X back to the rear edge) is plain
  floor; lightening windows inside a BODY_BOTTOM_RIM rim keep clear of the hips (`cad.body.hip_keep`),
  the spacer walls, the arm pad's footprint, webs along y = 0 and across the middle, the bay and the
  BNO085's place at the centre. The plate is full thickness only at the hips, under the spacer walls
  and the arm pad, along its rim and webs; elsewhere its underside steps up to leave
  BODY_BOTTOM_THIN. Nothing but the bosses stands
  below the underside, and nothing stands on the top face.
Print pose: on its flat top face, without supports: the bosses, the counterbores, the strap channels
and the thinned areas open upward; the nut slots, the lead groove and the counterbore steps are short
bridges.
"""
from __future__ import annotations

import functools

from build123d import Face, Location, Part

from cad import body
from cad import params as P
from cad.fasteners import NutSlot, clearance_hole, counterbore, nut_slot, screw_length
from cad.part import BuiltPart
from cad.parts import body_servo_pad, body_spacer, coxa_bracket
from cad.parts.coxa_bracket import _zcyl
from cad.parts.femur import _EPS, _OVER, _at, _box, _frame, pitch_stack


def _local_nut_slot() -> NutSlot:
    """The coxa axle's nut slot in the leg frame: on the hip axis, +z toward the screw head (down), its
    channel along the leg's +x (against COXA_INSERT_DIR) out to the plate's edge."""
    s = pitch_stack(P.STS3215_GEOM)
    out = tuple(-c for c in P.COXA_INSERT_DIR)
    return NutSlot(_frame((0, 0, P.COXA_SERVO_Z + s.nut_slot_in), (0, 0, -1), out))


def axle_nut_slot(leg: str) -> NutSlot:
    """The coxa axle's nut slot at that hip, body frame."""
    return NutSlot(body.hip_location(leg) * _local_nut_slot())


@functools.cache
def _hip_cuts() -> Part:
    """Everything cut at a hip, leg frame: the axle hole and nut slot, the plug window, the two lead
    paths, the coxa lead's tie and its strap channel, the case screws' holes and counterbores."""
    g, s = P.STS3215_GEOM, pitch_stack(P.STS3215_GEOM)
    z0, z1 = body.bottom_z()
    servo = coxa_bracket.build().datums["coxa_servo"]
    z_boss = P.COXA_SERVO_Z + s.boss_end
    cuts = [_zcyl(P.M3_CLEAR / 2, z_boss - _OVER, z1 + _OVER),
            nut_slot(P.COXA_SPINE_X + _OVER).moved(_local_nut_slot())]

    # plug window round the connector (BUS_PLUG_WINDOW), through, run out past the servo's -y flank to
    # the coxa lead's line; the body lead's groove from it inward under the servo
    xc = _at(servo, *g.cable_exit).X
    wx, wy = P.BUS_PLUG_WINDOW[0] / 2, P.BUS_PLUG_WINDOW[1] / 2
    c = P.BUS_CABLE_W / 2
    cuts.append(_box(xc - wx, xc + wx, P.COXA_LEAD_Y - c, wy, z0 - _OVER, z1 + _OVER))
    cuts.append(_box(P.BODY_LEAD_EXIT_X - P.BUS_LEAD[1], xc - wx + _EPS, -c, c, z1 - P.FEMUR_CABLE_GROOVE, z1 + _OVER))

    # the coxa lead's tie: a slot pair through the plate either side of its line, the strap's channel
    # between them in the underside
    slot_w, slot_h, off = P.FEMUR_TIE_SLOT
    x, y = P.COXA_LEAD_TIE_X, P.COXA_LEAD_Y
    for sy in (-1, 1):
        cuts.append(_box(x - slot_w / 2, x + slot_w / 2, y + sy * off - slot_h / 2, y + sy * off + slot_h / 2,
                         z0 - _OVER, z1 + _OVER))
    cuts.append(_box(x - slot_w / 2, x + slot_w / 2, y - off, y + off, z0 - _OVER, z0 + P.TIE_STRAP_RECESS))

    # bottom case screws: up through the plate (clearance for their heads) into the servo pad
    for h in body_servo_pad.screw_holes():
        p = _at(servo, *h)
        cuts.append(_zcyl(P.SERVO_SCREW_CBORE_D / 2, z0 - _OVER, z1 + _OVER, p.X, p.Y))
    out = cuts[0]
    for cut in cuts[1:]:
        out += cut
    return Part(out.wrapped)


def _solid_zones() -> list[Face]:
    """Where the plate keeps its full thickness inside its rim (plan): the hips, the spacer walls and
    the arm pad's footprint (the arm's loads reach it through the pad's walls)."""
    rim = P.BODY_BOTTOM_RIM
    keep = [body.hip_keep(P.BODY_HIP_MARGIN, leads=True).moved(body.hip_location(n)) for n in body.LEG_NAMES]
    bx, by = P.BODY_SPACER_BOSS
    x0, x1 = body_spacer.columns()
    keep += [body._rect(x0 - bx / 2 - rim, x1 + bx / 2 + rim, -by / 2 - rim, by / 2 + rim).moved(loc)
             for loc in body.spacer_locations()]
    a = P.ARM_PAD_HALF + rim
    return keep + [body._rect(P.ARM_PAD_X - a, P.ARM_PAD_X + a, -a, a)]


def _windows() -> list[Face]:
    """Lightening windows (plan) inside the rim, clear of the hips, the spacer walls, the webs, the
    battery bay and the BNO085's place at the centre (Task 12 mounts it)."""
    rim = P.BODY_BOTTOM_RIM
    half_bay = P.BATT_W / 2 + P.BATT_CLEAR + rim
    ix, iy, _ = P.VENDOR["bno085"].size
    keep = _solid_zones() + body.cross_webs(rim)
    keep += [body._rect(P.BODY_REAR_X - _OVER, P.BATT_BAY_FRONT_X + rim, -half_bay, half_bay),
             body._rect(-ix / 2 - rim, ix / 2 + rim, -iy / 2 - rim, iy / 2 + rim)]
    return body.windows(body.plate_outline(), rim, keep)


def _thin() -> list[Face]:
    """Where the plate's underside steps up to leave BODY_BOTTOM_THIN (plan): inside the rim, off the
    hips, the spacer walls and the webs (the windows are cut anyway)."""
    return body.windows(body.plate_outline(), P.BODY_BOTTOM_RIM, _solid_zones() + body.cross_webs(P.BODY_BOTTOM_RIM))


@functools.cache
def build() -> BuiltPart:
    z0, z1 = body.bottom_z()
    s = pitch_stack(P.STS3215_GEOM)
    solid = body.prism(body.plate_outline(), z0, z1)
    solid -= body.prism(_windows(), z0 - _OVER, z1 + _OVER)
    solid -= body.prism(_thin(), z0 - _OVER, z1 - P.BODY_BOTTOM_THIN)
    boss = _zcyl(P.PITCH_SPACER_D / 2, P.COXA_SERVO_Z + s.boss_end, z0 + _EPS)   # the yaw stack's spacer boss
    cuts = _hip_cuts()
    for n in body.LEG_NAMES:
        solid += boss.moved(body.hip_location(n))
    for n in body.LEG_NAMES:
        solid -= cuts.moved(body.hip_location(n))
    # spacer walls: an M3 from below into each column, head counterbored flush
    for loc in body.spacer_locations():
        for x in body_spacer.columns():
            solid -= clearance_hole(z1 - z0 + 2 * _OVER).moved(loc * Location((x, 0, z0 - _OVER)))
            solid -= counterbore(P.M3_HEAD_H + _OVER).moved(loc * Location((x, 0, z0 - _OVER)))
    solid = Part(solid.wrapped)

    turn = Location((0, 0, 0), (180, 0, 0))                 # print pose: on its top face
    bb = solid.moved(turn).bounding_box()
    print_location = Location((-bb.min.X, -bb.min.Y, -bb.min.Z)) * turn
    bracket = coxa_bracket.build()
    datums = {f"coxa_axle_{n}": body.hip_location(n) * bracket.datums["coxa_axle"] for n in body.LEG_NAMES}
    n_legs = len(body.LEG_NAMES)
    return BuiltPart(
        name="body_bottom", solid=solid, material="PETG", print_class="frame",
        print_location=print_location, datums=datums,
        screws=[screw_length(s.axle_grip)] * n_legs, nuts=n_legs,
        nut_pockets=[axle_nut_slot(n) for n in body.LEG_NAMES],
    )
