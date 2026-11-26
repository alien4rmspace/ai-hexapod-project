"""Coxa bracket: a C round the body plates' edge at the hip, carrying the femur STS3250.

Coxa frame (the sim's coxa link frame at zero yaw): origin on the yaw axis at the femur-axis
height, x out along the leg to the femur axis at (COXA_LEN, 0, 0), z up. The bracket turns
about +z.

- Yaw joint: the pitch stack on end (`pitch_stack(STS3215_GEOM)`, servo z = coxa z). The coxa
  STS3215 stands horn up with its housing top at COXA_SERVO_Z. The body is the holder (Task 11):
  top plate on the housing top with the stack's plate hole, bottom plate across the back
  anchoring the M3 idler axle (Task 11 owns that screw and nut). The bracket is the rider: a horn
  arm above the top plate whose hub passes the plate hole onto the horn (supplied horn screws),
  and an idler arm below the bottom plate holding a 623 on that axle, the axle head sitting in
  its lip. The idler arm's underside is the bracket's lowest point, on BODY_FLOOR.
- The spine joins the arms outside the plates (inner face at COXA_SPINE_X) and is the far-end
  wall of a box round the STS3250: plate on the housing top (stack plate, hole round the femur's
  hub), arm across the back (femur idler axle with its nut in a side-loaded slot inside the arm, plug
  window), roof, and floor (the idler arm running on). Open at the near end: the servo slides in
  from +x before its horn goes on. Four supplied case screws, the far-end pair on each face. The
  STS3250 interface is provisional: STS3250_GEOM is a placeholder, every value unverified.
- A full-width buttress braces the spine above the roof. Wherever the femur sweeps, the bracket
  stays inside PITCH_CLEVIS_R - PITCH_CLEVIS_CLEAR of the femur axis (`_clevis_keepout`).
- Assembly (R19): the plate's hub hole is a slot open toward the near end, so the femur slides
  on along HIP_INSERT_DIR; the near end stops square where the prongs beside the slot would drop
  below MIN_WALL. The yaw hub has the centre_hole_d hole through it, so the coxa horn's centre
  screw goes in last; the bracket itself slides onto the body along COXA_INSERT_DIR (the body's
  top plate has its own hub slot, open outward).
- Bus cable: the plugs go on through the arm's window once the STS3250 is seated, and both
  leads turn off them inside the window, MIN_WALL inside the arm's outer face that the femur's
  idler cheek passes (R25). Stock leads have plugs crimped on both ends, so they pass no closed
  hole (R28): from the window a lay-in slot runs right through the arm and the spine, open on
  their -y face and outside the femur cheek's sweep. The knee lead runs in it under a tie slot
  pair through the arm (COXA_KNEE_TIE_X, COXA_KNEE_TIE_Z: the hip slack loop's coxa end) and
  leaves it just past, at COXA_KNEE_EXIT_X; the coxa lead passes the spine and is tied to its inner face (zip-tie slot
  pairs above the roof, where the spine's outer face is free). `tie_slot_cutters` has them all.

Print pose: on the plate's outer face (+y). Every wall is a prism across y except the yaw
joint's arms: their holes along z get teardrop roofs toward -y (print up) from
PRINT_TEARDROP_MIN_D, and their round ends rise from the bed through PRINT_OVERHANG_DEG
chamfers. Left to bridging and short overhangs: the arm spans the STS3250 cavity floor to roof
(about 26 mm), and the hub and the bearing boss stand 3.15 and 3 mm off their arms.
"""
from __future__ import annotations

import functools
import math

from build123d import Align, Axis, Cylinder, Location, Part, Polygon, extrude

from cad import params as P
from cad import vendor_parts
from cad.fasteners import NutSlot, bearing_seat, clearance_hole, counterbore, nut_slot, screw_length
from cad.part import BuiltPart, Probe, ring
from cad.parts import femur as femur_mod
from cad.parts.femur import (_EPS, _OVER, _PROBE_FACE, _PROBE_IN, TiePair, _at, _box, _frame, _hole, _teardrop_roof,
                             _xz_prism, _y_dir, _ycyl, case_screw_holes, hub_slot, pitch_stack)

_FAR = 2 * P.COXA_LEN   # keep-out reach, past every bracket point (not a part dimension)


def _zcyl(r: float, z0: float, z1: float, x: float = 0.0, y: float = 0.0) -> Part:
    """Cylinder along z between z0 and z1 (either order) through (x, y)."""
    lo, hi = sorted((z0, z1))
    c = Cylinder(r, hi - lo, align=(Align.CENTER, Align.CENTER, Align.MIN))
    return Part(c.moved(Location((x, y, lo))).wrapped)


def _plan_prism(pts: list[tuple[float, float]], z0: float, z1: float) -> Part:
    """Polygon of (x, y) points extruded along z between z0 and z1."""
    lo, hi = sorted((z0, z1))
    area2 = sum(a[0] * b[1] - b[0] * a[1] for a, b in zip(pts, pts[1:] + pts[:1]))
    face = Polygon(*(pts if area2 > 0 else pts[::-1]), align=None)
    return Part(extrude(face, amount=hi - lo).moved(Location((0, 0, lo))).wrapped)


def _zframe(x: float, y: float, up: float) -> Location:
    """Lays the femur's y-axis hole helpers along coxa z at (x, y): their local y runs along +z
    and their teardrop side (local -z) points along coxa y = up (print up)."""
    return _frame((x, y, 0.0), (0.0, -up, 0.0), (up, 0.0, 0.0))


def _zhole(r: float, z0: float, z1: float, up: float, x: float = 0.0, y: float = 0.0) -> Part:
    """Round hole along z, teardrop roof toward print-up from PRINT_TEARDROP_MIN_D."""
    return _hole(r, z0, z1).moved(_zframe(x, y, up))


def _arm(x_end: float, half_w: float, z0: float, z1: float, bed: float) -> Part:
    """Horn or idler arm, z0..z1: full width (+-half_w) from x_end in to where PRINT_OVERHANG_DEG
    chamfers (mirrored about y = 0) run to the COXA_ARM_END_R round end on the yaw axis. bed is
    the sign of y on the print bed."""
    r, a = P.COXA_ARM_END_R, math.radians(P.PRINT_OVERHANG_DEG)
    tx, ty = -r * math.cos(a), r * math.sin(a)                  # chamfer's tangent point on the round end
    x_foot = tx + (half_w - ty) * math.tan(a)                   # where it meets the bed
    if not x_foot < x_end:
        raise ValueError("the arm is too short for its chamfers")
    pts = [(x_foot, bed * half_w), (x_end, bed * half_w), (x_end, -bed * half_w),
           (x_foot, -bed * half_w), (tx, -bed * ty), (tx, bed * ty)]
    return _plan_prism(pts, z0, z1) + _zcyl(r, z0, z1)


def _clevis_keepout(y0: float, y1: float) -> Part:
    """What the femur sweeps between its cheeks (from PITCH_CLEVIS_R out, within FEMUR_HALF_H of
    its centre line) over FEMUR_RANGE_DEG, grown by PITCH_CLEVIS_CLEAR: an annular sector plus a
    flank strip at each end of the range. Coxa frame, y0..y1 across."""
    x0, r_in = P.COXA_LEN, P.PITCH_CLEVIS_R - P.PITCH_CLEVIS_CLEAR
    half = P.FEMUR_HALF_H + P.PITCH_CLEVIS_CLEAR
    lo, hi = P.FEMUR_RANGE_DEG
    steps = max(2, math.ceil((hi - lo) / 15.0))
    fan = [(x0, 0.0)] + [(x0 + 2 * _FAR * math.cos(math.radians(lo + (hi - lo) * k / steps)),
                          2 * _FAR * math.sin(math.radians(lo + (hi - lo) * k / steps))) for k in range(steps + 1)]
    keep = (_ycyl(_FAR, y0, y1, x=x0) - _ycyl(r_in, y0, y1, x=x0)) & _xz_prism(fan, y0, y1)
    for deg in (lo, hi):   # the femur at a range end: rotated about -y by deg
        strip = _box(r_in, _FAR, y0, y1, -half, half)
        keep += strip.moved(Location((x0, 0, 0)) * Location((0, 0, 0), (0, -deg, 0)))
    return keep


def tie_slot_pairs() -> list[TiePair]:
    """The zip-tie slot pairs, the bus leads' clip points (coxa frame): through the spine and its
    buttress above the roof (coxa lead, on the spine's inner face; COXA_TIE_Y / COXA_TIE_Z, size and
    spread from FEMUR_TIE_SLOT), and through the arm at COXA_KNEE_TIE_X, COXA_KNEE_TIE_Z either side
    of the lead line (the knee lead, which runs under it in the arm's slot before it leaves the arm
    at COXA_KNEE_EXIT_X for the hip loop)."""
    gf, sf = P.STS3250_GEOM, pitch_stack(P.STS3250_GEOM)
    hip = Location((P.COXA_LEN, 0, 0)) * femur_mod.build().datums["femur_servo"]
    x_far = P.COXA_LEN - (gf.body[0] - gf.shaft_from_end) - P.SERVO_CLEAR   # the spine's outer face
    slot_w, slot_h, slot_off = P.FEMUR_TIE_SLOT
    pairs = [TiePair(tuple(_box(P.COXA_SPINE_X - _OVER, x_far + P.COXA_SPINE_BRACE + _OVER,
                                P.COXA_TIE_Y + s * slot_off - slot_h / 2, P.COXA_TIE_Y + s * slot_off + slot_h / 2,
                                zt - slot_w / 2, zt + slot_w / 2) for s in (-1, 1)),
                     (-1.0, 0.0, 0.0), -P.COXA_SPINE_X, -(x_far + P.COXA_SPINE_BRACE))
             for zt in P.COXA_TIE_Z]
    y_in, y_out = _at(hip, 0, 0, sf.arm_in).Y, _at(hip, 0, 0, sf.arm_out).Y
    x = P.COXA_KNEE_TIE_X
    pairs.append(TiePair(tuple(_box(x - slot_w / 2, x + slot_w / 2, y_in + _OVER, y_out - _OVER,
                                    s * P.COXA_KNEE_TIE_Z - slot_h / 2, s * P.COXA_KNEE_TIE_Z + slot_h / 2)
                               for s in (-1, 1)),
                         (0.0, -1.0, 0.0), -y_out, -y_in))
    return pairs


def tie_slot_cutters() -> list[Part]:
    """Every tie slot's cutter (`tie_slot_pairs`)."""
    return [cut for pair in tie_slot_pairs() for cut in pair.slots]


@functools.cache
def build() -> BuiltPart:
    if P.COXA_SERVO_Z_DIR != (0.0, 0.0, 1.0):
        raise ValueError("the bracket is laid out for a coxa servo standing horn up")
    if P.FEMUR_SERVO_X_DIR != (-1.0, 0.0, 0.0):
        raise ValueError("the bracket is laid out for an STS3250 whose far end points at the yaw axis")
    if P.HIP_INSERT_DIR != (-1.0, 0.0, 0.0):
        raise ValueError("the bracket's hub slot opens at its open near end: the femur slides on along -x")
    gc, gf = P.STS3215_GEOM, P.STS3250_GEOM
    sc, sf = pitch_stack(gc), pitch_stack(gf)
    x0, zh = P.COXA_LEN, _y_dir(P.FEMUR_SERVO_Z_DIR)
    up = -zh                                     # print-up along coxa y: the plate's outer face is on the bed
    coxa = _frame((0, 0, P.COXA_SERVO_Z), P.COXA_SERVO_Z_DIR, P.COXA_SERVO_X_DIR)   # coxa STS3215 servo frame
    hip = Location((x0, 0, 0)) * femur_mod.build().datums["femur_servo"]           # STS3250 servo frame
    zc = lambda s: P.COXA_SERVO_Z + s            # noqa: E731  yaw stack position -> coxa z
    yh = lambda s: _at(hip, 0, 0, s).Y           # noqa: E731  hip stack position -> coxa y

    # Extents. Across y the bracket is the hip holder (plate outer face to arm outer face).
    y_lo, y_hi = sorted((yh(sf.plate_out), yh(sf.arm_out)))
    half_w = y_hi
    if abs(y_lo + y_hi) > 1e-6:
        raise ValueError("the hip holder must be centred on the leg plane")
    x_far = x0 - (gf.body[0] - gf.shaft_from_end) - P.SERVO_CLEAR   # STS3250 pocket's far end = spine outer face
    x_spine = P.COXA_SPINE_X
    w = gf.body[1] / 2 + P.SERVO_CLEAR                               # pocket half-height (z)
    z_horn_in, z_horn_out = zc(sc.horn_cheek_in), zc(sc.horn_cheek_out)
    z_idler_in, z_idler_out = zc(sc.idler_cheek_in), zc(sc.idler_cheek_out)
    z_floor = z_idler_in - P.COXA_FLOOR_T
    z_roof = w + P.COXA_ROOF_T
    if z_idler_in > -w:
        raise ValueError("the floor (idler arm top) would cut into the STS3250 pocket")
    r_in = P.PITCH_CLEVIS_R - P.PITCH_CLEVIS_CLEAR                  # the near end stops square where the prongs
    x_end = x0 + math.sqrt(r_in ** 2 - (sf.plate_hole_d / 2 + P.MIN_WALL) ** 2)   # beside the hub slot reach MIN_WALL

    # --- the C: horn arm, idler arm running on as the floor, spine and its buttress; bearing boss, hub ---
    body = _arm(x_far, half_w, z_horn_in, z_horn_out, bed=zh)
    body += _arm(x0 + P.PITCH_CLEVIS_R, half_w, z_floor, z_idler_in, bed=zh)
    body += _zcyl((P.BRG_OD + P.FIT_PRESS) / 2 + P.MIN_WALL, z_idler_out, z_idler_in)
    body += _zcyl(sc.hub_d / 2, zc(sc.hub_face), z_horn_in)
    body += _box(x_spine, x_far, y_lo, y_hi, z_floor, z_horn_out)
    body += _xz_prism([(x_far, z_roof), (x_far + P.COXA_SPINE_BRACE, z_roof), (x_far, z_horn_out)], y_lo, y_hi)

    # --- box round the STS3250: roof, plate, arm ---
    body += _box(x_far, x0 + P.PITCH_CLEVIS_R, y_lo, y_hi, w, z_roof)
    body += _box(x_far, x0 + P.PITCH_CLEVIS_R, yh(0), yh(sf.plate_out), z_floor, z_roof)
    body += _box(x_far, x0 + P.PITCH_CLEVIS_R, yh(sf.arm_in), yh(sf.arm_out), z_floor, z_roof)

    # case screws. The head seats SERVO_SCREW_GRIP outside the housing face (not the hole mouth: the
    # placeholder housing models no recess there), counterbored to the holder's outer face. Where
    # the housing stands off the holder (the back gap) a pad fills the gap round the screw, MIN_WALL
    # round the counterbore, running on into the roof or floor so it prints off them.
    servo = vendor_parts.load("sts3250").solid.moved(hip)
    holes, pads = [], []
    r_pad = P.SERVO_SCREW_CBORE_D / 2 + P.MIN_WALL
    for x_s, y_s, z_s in case_screw_holes(gf):
        top = z_s > -gf.body[2] / 2
        out = 1.0 if top else -1.0                             # servo z away from the housing
        face = 0.0 if top else -gf.body[2]                     # housing face the screw passes
        face_in, face_out = (0.0, sf.plate_out) if top else (sf.arm_in, sf.arm_out)
        p = _at(hip, x_s, y_s, z_s)
        if face != face_in:
            side = math.copysign(1.0, p.Z)                     # toward the roof (+) or floor (-)
            z_wall = w if side > 0 else z_idler_in             # roof underside or floor top
            pads.append(_box(p.X - r_pad, p.X + r_pad, yh(face), yh(face_in), p.Z - side * r_pad, z_wall))
        holes.append(_ycyl(P.SERVO_SCREW_CLEAR / 2, yh(z_s - out * _EPS), yh(face_out + out * _OVER), p.X, p.Z))
        holes.append(_ycyl(P.SERVO_SCREW_CBORE_D / 2, yh(face + out * P.SERVO_SCREW_GRIP),
                           yh(face_out + out * _OVER), p.X, p.Z))
    pocket = _box(x_far, x0, yh(0), yh(sf.arm_in), z_idler_in, w)   # cavity between floor and roof
    body += (Part(sum(pads[1:], pads[0]).wrapped) & pocket) - servo

    # hub slot round the femur's hub, open toward the near end for the femur sliding on (R19);
    # femur idler axle (spacer boss under the bearing's inner race, bolt hole, nut slot captured
    # on both faces)
    body -= hub_slot(sf, hip, P.HIP_INSERT_DIR)
    body += _ycyl(P.PITCH_SPACER_D / 2, yh(sf.arm_out), yh(sf.boss_end), x=x0)
    toward_servo, away = (0.0, float(zh), 0.0), (0.0, -float(zh), 0.0)
    depth = sf.arm_in - sf.idler_cheek_in
    body -= clearance_hole(depth + 2 * _EPS).moved(_frame(_at(hip, 0, 0, sf.idler_cheek_in - _EPS), toward_servo))
    # side-loaded nut slot (R21), its channel running out of the near end, where the femur comes from
    nut_loc = NutSlot(_frame(_at(hip, 0, 0, sf.nut_slot_in), away, tuple(-c for c in P.HIP_INSERT_DIR)))
    body -= nut_slot(x_end - x0 + _OVER).moved(nut_loc)

    # bus cable: plug window in the arm; from it a lay-in slot (R28: stock leads have plugs crimped
    # on both ends) runs right through the arm and the spine, open on their -y face: the leads lay
    # in sideways, the knee lead leaving it at COXA_KNEE_CABLE_X, all of it outside the femur
    # cheek's sweep. Zip-tie slot pairs through the spine above the roof
    xc = _at(hip, *gf.cable_exit).X
    wx, wz = P.BUS_PLUG_WINDOW[0] / 2, P.BUS_PLUG_WINDOW[1] / 2
    body -= _box(xc - wx, xc + wx, yh(sf.arm_in + _OVER), yh(sf.arm_out - _OVER), -wz, wz)
    groove_floor, c = sf.arm_in - P.FEMUR_CABLE_GROOVE, P.BUS_CABLE_W / 2
    body -= _box(x_spine - _OVER, xc - wx + _EPS, yh(groove_floor + P.BUS_CABLE_W), yh(sf.arm_out - _OVER), -c, c)
    slot_w = P.FEMUR_TIE_SLOT[0]
    for zt in P.COXA_TIE_Z:
        if not z_roof + slot_w / 2 < zt < z_horn_in - slot_w / 2:
            raise ValueError(f"clip slots at z {zt} must sit above the roof, below the horn arm")
    for cut in tie_slot_cutters():
        body -= cut
    for h in holes:
        body -= h

    # --- yaw joint: horn screw holes and counterbores, centre-screw recess, bearing seat and lip ---
    r_bolt = gc.horn_bolt_circle / 2
    for k in range(gc.horn_bolts):
        a = math.radians(gc.horn_bolt_angle + 360 / gc.horn_bolts * k)
        p = _at(coxa, r_bolt * math.cos(a), r_bolt * math.sin(a), 0)
        body -= _zhole(P.HORN_SCREW_CLEAR / 2, zc(gc.horn_h - _EPS), zc(sc.horn_cheek_out + _OVER), up, p.X, p.Y)
        body -= counterbore(sc.horn_cheek_out - sc.horn_cheek_in + _OVER).moved(Location((p.X, p.Y, z_horn_in)))
    body -= _zhole(sc.centre_hole_d / 2, zc(gc.horn_h - _EPS), zc(sc.horn_cheek_out + _OVER), up)  # R19: through
    seat_z0, seat_z1 = zc(sc.idler_cheek_in + _EPS), zc(sc.lip_in)
    body -= bearing_seat(P.BRG_W + _EPS).moved(_frame((0, 0, seat_z0), (0, 0, -1)))
    body -= _teardrop_roof((P.BRG_OD + P.FIT_PRESS) / 2, seat_z0, seat_z1).moved(_zframe(0, 0, up))
    body -= _zhole(P.PITCH_LIP_D / 2, zc(sc.lip_in + _EPS), zc(sc.idler_cheek_out - _OVER), up)

    # --- stay out of the femur's clevis sweep; end the near end square where the prongs beside
    # the hub slot would drop below MIN_WALL inside that sweep ---
    body -= _clevis_keepout(y_lo - _OVER, y_hi + _OVER)
    body -= _box(x_end, x0 + _FAR, y_lo - _OVER, y_hi + _OVER, -_FAR, _FAR)
    solid = Part(body.wrapped)

    # print pose: the plate's outer face down on the bed (turn a quarter about x)
    turn = Location((0, 0, 0), (-90.0 * zh, 0, 0))
    bb = solid.moved(turn).bounding_box()
    print_location = Location((-bb.min.X, -bb.min.Y, -bb.min.Z)) * turn

    datums = {
        "yaw_axis": Axis((0, 0, 0), (0, 0, 1)),
        "femur_axis": Axis((x0, 0, 0), (0, 1, 0)),
        "femur_servo": hip,                                              # STS3250 servo frame
        "femur_axle": _frame(_at(hip, 0, 0, sf.axle_head), hip.z_axis.direction),  # femur axle head seat
        "femur_cable": _at(hip, *gf.cable_exit),                         # STS3250 connector
        "coxa_servo": coxa,                                              # coxa STS3215 servo frame (body-fixed)
        "coxa_horn": coxa * Location((0, 0, gc.horn_h)),                 # coxa horn face the hub mates on
        "coxa_idler": coxa * Location((0, 0, sc.bearing_centre)),        # coxa 623 centre, +z head -> nut
        "coxa_axle": coxa * Location((0, 0, sc.axle_head)),              # head seat of Task 11's axle screw
    }
    return BuiltPart(
        name="coxa_bracket", solid=solid, material="PETG", print_class="link",
        print_location=print_location, datums=datums,
        screws=[screw_length(sf.axle_grip)], nuts=1, nut_pockets=[nut_loc],
    )


def counterbore_probes() -> list[Probe]:
    """MIN_WALL round the STS3250's case-screw counterbores: each open half-way up and at the face, MIN_WALL of print
    round it there, and SERVO_SCREW_GRIP of print under the head, measured from the housing face (the placeholder
    housing models no recess at the hole mouths). The bracket tests and cad.checks.run_all check them."""
    g, loc = P.STS3250_GEOM, build().datums["femur_servo"]
    s = pitch_stack(g)
    out = []
    for n, (x, y, z) in enumerate(case_screw_holes(g)):
        top = z > -g.body[2] / 2
        up, face_out = (1.0, s.plate_out) if top else (-1.0, s.arm_out)
        face = 0.0 if top else -g.body[2]                  # housing face the screw passes
        mid = loc * Location((x, y, (face + up * P.SERVO_SCREW_GRIP + face_out) / 2))
        out += [Probe(f"counterbore {n}", mid.position, False),
                Probe(f"counterbore {n} mouth", _at(loc, x, y, face_out - up * _PROBE_FACE), False)]
        out += ring(f"counterbore {n} wall", mid, P.SERVO_SCREW_CBORE_D / 2 + P.MIN_WALL - _PROBE_IN)
        r_under = (P.SERVO_SCREW_CLEAR + P.SERVO_SCREW_CBORE_D) / 4
        out += [Probe(f"counterbore {n} seat {depth:.1f}", _at(loc, x + r_under, y, face + up * depth), True)
                for depth in (_PROBE_FACE, P.SERVO_SCREW_GRIP - _PROBE_FACE)]
    return out


def wall_probes() -> list[Probe]:
    """Every MIN_WALL probe of the bracket."""
    return counterbore_probes()
