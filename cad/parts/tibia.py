"""Tibia: knee clevis on the femur's knee holder, a ribbed channel, and the foot cap's spigot.

Tibia frame (the sim's tibia link frame at zero angle): origin on the knee axis, y along it, the
tibia hanging along -z (perpendicular to the femur), x the way the foot swings at positive sim
tibia angles (out along the leg at knee 90). The tibia turns about -y. The foot sphere's centre
is at (0, 0, -(TIBIA_LEN - FOOT_R)).

- Knee: the tibia is the rider of the knee pitch stack (`pitch_stack(STS3215_GEOM)`, the femur's
  datums; at knee 90 the tibia frame is the femur frame moved to the knee axis). Its horn
  cheek's hub (PITCH_HUB_D) passes the femur's knee plate onto the knee STS3215's horn (supplied
  horn screws on the horn bolt circle, counterbored), with the centre_hole_d hole through hub and
  cheek so the horn's centre screw goes in last (R19). The idler cheek (PITCH_IDLER_CHEEK_T)
  seats a 623 flush with its inner face behind a MIN_WALL lip (R17) and runs on the femur's M3
  knee axle (the femur owns that screw and its captive nut, R21). Modelled mid-way through its
  PITCH_ASSY_CLEAR of axial play (R22). It slides on along KNEE_INSERT_DIR at KNEE_INSERT_DEG.
- Beam: the cheeks run on as side walls (the flanges, TIBIA_WALL_T), joined by a web on the
  front face and ribs: a channel open at the back. Between the cheeks the tibia keeps out of what
  the femur sweeps over TIBIA_FOLD_DEG .. KNEE_RANGE_DEG[1] (`_femur_keepout`), so the web starts
  PITCH_CLEVIS_R below the knee and the upper ribs are cut back. The walls stay on the cheek
  planes, outside the femur, until that sweep clears the back face (`wall_taper_z`), then taper
  in to the foot block.
- Foot: a solid block closes the channel at the shoulder; below it the spigot the TPU cap
  (cad.parts.foot_cap) presses onto (FIT_PRESS), retained by one M3 cross-bolt along y. The head
  bears on a counterbore floor in the spigot and sits in the cap's hole; the nut sits in a
  side-loaded slot in the spigot, captured on both faces, its channel opening on the spigot's
  back where the cap closes it. The tibia owns the screw and nut.
- Cable clip: a zip-tie tunnel through a boss on the idler wall's outer face below the knee. No
  lead runs down the tibia in this layout (the knee STS3215 sits in the femur and its lead stays
  inside the femur); the clip is a tie point beside the knee for anything that does.

Print pose: on the front face, a plane tangent to the hub (TIBIA_HALF_D off the knee axis) that
runs to the spigot's flat at the shoulder, so the tibia lies about 2 deg off the bed's plane
(`bed_angle`). Support-free: the cheek round ends meet the bed at PRINT_OVERHANG_DEG
(TIBIA_KNEE_R), the bearing seat and lip hole get teardrop roofs toward print-up, the spigot's
flat edges rise at PRINT_OVERHANG_DEG and its end cone is chamfered to that angle on its bed
side, and the nut slot's channel opens upward. Left as on the femur: the horn hub (3.15 long,
resting on the bed along a line), the bridged flats of the teardrop roofs, and the round roofs
of the horizontal holes under PRINT_TEARDROP_MIN_D (horn screws, counterbores, centre hole, cap
bolt).
"""
from __future__ import annotations

import functools
import math

from build123d import Align, Axis, Cylinder, Location, Part, Plane, Polygon, Vector, extrude, revolve

from cad import params as P
from cad import vendor_parts
from cad.fasteners import NutSlot, bearing_seat, clearance_hole, counterbore, nut_slot, screw_length
from cad.part import BuiltPart, Probe
from cad.paths import hits, path_overlaps, servo_without_centre_screw
from cad.parts import femur as femur_mod
from cad.parts.femur import (_EPS, _OVER, _PROBE_FACE, _at, _box, _frame, _teardrop_roof, _xz_prism, _y_dir, _ycyl,
                             pitch_stack)

_FAR = 2 * P.TIBIA_LEN       # keep-out and half-space reach, past every tibia point (not a part dimension)
_FAN_STEP_DEG = 15.0         # keep-out fan polygon step (not a part dimension)


# --- layout shared with the foot cap ---

def foot_centre_z() -> float:
    return -(P.TIBIA_LEN - P.FOOT_R)


def shoulder_z() -> float:
    """Where the beam ends and the spigot starts; the cap's rim butts on it."""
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


def flat_edge_x() -> float:
    """x of the spigot's front flat at the shoulder: its edges rise at PRINT_OVERHANG_DEG."""
    return P.TIBIA_SPIGOT_R * math.cos(math.radians(P.PRINT_OVERHANG_DEG))


@functools.cache
def bed_angle() -> float:
    """The front face (print bed): outward normal (cos a, 0, sin a), a in rad from +x toward +z.
    The plane stands TIBIA_HALF_D off the knee axis (tangent to the hub) and passes the spigot's
    flat at the shoulder (flat_edge_x)."""
    qx, qz = flat_edge_x(), shoulder_z()
    return math.atan2(qz, qx) + math.acos(P.TIBIA_HALF_D / math.hypot(qx, qz))


def front_x(z: float, dist: float = P.TIBIA_HALF_D) -> float:
    """x at height z of the plane parallel to the front face, `dist` off the knee axis."""
    a = bed_angle()
    return (dist - math.sin(a) * z) / math.cos(a)


def wall_taper_z() -> float:
    """Where the femur's flank, at TIBIA_FOLD_DEG and PITCH_CLEVIS_CLEAR off, leaves the back face
    (x = -TIBIA_HALF_D): above it the walls stay on the cheek planes, outside the femur."""
    a = math.radians(P.TIBIA_FOLD_DEG)
    half = P.FEMUR_HALF_H + P.PITCH_CLEVIS_CLEAR
    return -(half + P.TIBIA_HALF_D * math.cos(a)) / math.sin(a)


def _cheek_faces() -> tuple[float, float, float, float]:
    """Tibia y of the horn cheek's outer and inner faces and the idler cheek's inner and outer faces."""
    s = pitch_stack(P.STS3215_GEOM)
    y = lambda v: _at(_knee_servo(), 0, 0, v).Y                          # noqa: E731
    return y(s.horn_cheek_out), y(s.horn_cheek_in), y(s.idler_cheek_in), y(s.idler_cheek_out)


def wall_inner_y(z: float) -> tuple[float, float]:
    """Inner faces of the horn-side and idler-side walls at height z: on the cheeks' inner faces
    down to wall_taper_z, then tapering to TIBIA_FOOT_HALF_W - TIBIA_WALL_T at the foot block."""
    _, h_in, i_in, _ = _cheek_faces()
    z1, z2 = wall_taper_z(), shoulder_z() + P.TIBIA_FOOT_BLOCK
    w = P.TIBIA_FOOT_HALF_W - P.TIBIA_WALL_T
    t = min(1.0, max(0.0, (z1 - z) / (z1 - z2)))
    return h_in + (-w - h_in) * t, i_in + (w - i_in) * t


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


def _yz_prism(pts: list[tuple[float, float]], x0: float, x1: float) -> Part:
    """Polygon of (y, z) points extruded along x between x0 and x1."""
    lo, hi = sorted((x0, x1))
    area2 = sum(a[0] * b[1] - b[0] * a[1] for a, b in zip(pts, pts[1:] + pts[:1]))
    face = Polygon(*(pts if area2 > 0 else pts[::-1]), align=None).moved(_frame((lo, 0, 0), (1, 0, 0), (0, 1, 0)))
    return Part(extrude(face, amount=hi - lo, dir=(1, 0, 0)).wrapped)


def _zcyl(r: float, z0: float, z1: float) -> Part:
    lo, hi = sorted((z0, z1))
    c = Cylinder(r, hi - lo, align=(Align.CENTER, Align.CENTER, Align.MIN))
    return Part(c.moved(Location((0, 0, lo))).wrapped)


def _revolve_xz(pts: list[tuple[float, float]]) -> Part:
    """Revolve an (x, z) profile (x >= 0) about the z axis."""
    face = Polygon(*pts, align=None).moved(Location(Plane.XZ))
    return Part(revolve(face, Axis.Z, 360).wrapped)


def _hole_roof(r: float, y0: float, y1: float) -> Part:
    """Teardrop roof toward print-up for a hole of radius r along y on the knee axis."""
    a = bed_angle()
    ux, uz = -math.cos(a), -math.sin(a)                                  # print-up, tibia (x, z)
    return Part(_teardrop_roof(r, y0, y1).moved(
        Location((0, 0, 0), (0, math.degrees(math.atan2(-ux, -uz)), 0))).wrapped)


def spigot_solid(grow: float = 0.0, above: float = 0.0) -> Part:
    """The spigot (grow 0) or the cap's socket (grow = FIT_PRESS / 2): round TIBIA_SPIGOT_R + grow
    from the shoulder (+ above) to the foot centre, then a 45 deg end cone (offset by grow along its
    normal), cut by the front face's plane moved out by grow."""
    r, zc, zs = P.TIBIA_SPIGOT_R + grow, foot_centre_z(), shoulder_z()
    z_join = zc - grow * (math.sqrt(2) - 1)                              # offset cone meets the offset round
    body = _zcyl(r, z_join, zs + above) + _revolve_xz([(0.0, z_join + _EPS), (r, z_join + _EPS), (r, z_join),
                                                       (0.0, z_join - r)])
    return Part((body & _behind(bed_angle(), P.TIBIA_HALF_D + grow)).wrapped)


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
    zc, z_sh = foot_centre_z(), shoulder_z()
    z_bl = z_sh + P.TIBIA_FOOT_BLOCK                                     # foot block top
    z1 = wall_taper_z()
    T, fw = P.TIBIA_WALL_T, P.TIBIA_FOOT_HALF_W
    if not z_bl < z1 < -P.PITCH_CLEVIS_R:
        raise ValueError("the walls must leave the cheek planes between the knee and the foot block")
    if not all(z_bl + P.TIBIA_RIB_T < zr < -P.PITCH_CLEVIS_R for zr in P.TIBIA_RIBS):
        raise ValueError("ribs must sit between the knee and the foot block")
    if P.TIBIA_HALF_D * math.sqrt(2) > P.TIBIA_KNEE_R + 1e-9:
        raise ValueError("TIBIA_KNEE_R too small: the cheek round ends would overhang the bed")

    # depth slab: front face (the print bed) to the back face, the whole height
    z_top = P.TIBIA_KNEE_R + _OVER
    slab = _behind(a, h) & _box(-h, _FAR, -_FAR, _FAR, z_sh, z_top)

    # --- cheeks: round ends about the knee axis ---
    body = (_ycyl(P.TIBIA_KNEE_R, h_out, h_in) + _ycyl(P.TIBIA_KNEE_R, i_in, i_out)) & slab

    # --- walls, web, ribs and foot block: front-view outline less the channel behind the web ---
    outline = [(h_in - T, 0.0), (h_in - T, z1), (-fw, z_bl), (-fw, z_sh), (fw, z_sh), (fw, z_bl),
               (i_in + T, z1), (i_in + T, 0.0)]
    inner = [(h_in, _OVER), (h_in, z1), (-(fw - T), z_bl), (fw - T, z_bl), (i_in, z1), (i_in, _OVER)]
    beam = _yz_prism(outline, -h - _OVER, h + _OVER) & slab
    channel = _yz_prism(inner, -h - _OVER, h + _OVER) & _behind(a, h - P.TIBIA_WEB_T)
    for zr in P.TIBIA_RIBS:
        channel -= _box(-_FAR, _FAR, -_FAR, _FAR, zr - P.TIBIA_RIB_T / 2, zr + P.TIBIA_RIB_T / 2)
    body += beam - channel

    # --- spigot (front chamfered at PRINT_OVERHANG_DEG below the round, for the print) ---
    m = a - math.radians(P.PRINT_OVERHANG_DEG)                           # chamfer's outward normal angle
    p0 = Vector(front_x(zc), 0, zc)                                      # where the flat meets the end cone
    body += spigot_solid(above=_EPS) & _behind(m, p0.X * math.cos(m) + p0.Z * math.sin(m))

    # --- cable clip: boss on the idler wall's outer face with a zip-tie tunnel front to back ---
    slot_w, slot_h, _ = P.FEMUR_TIE_SLOT
    zt, y_wall = P.TIBIA_CLIP_Z, i_in + T
    if not z1 < zt - slot_h / 2 - P.MIN_WALL < zt + slot_h / 2 + P.MIN_WALL < -P.TIBIA_KNEE_R:
        raise ValueError("the cable clip must sit on the straight idler wall below the cheek")
    body += _box(-h, _FAR, y_wall - _EPS, y_wall + slot_w + P.MIN_WALL,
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

    # --- cap cross-bolt along +y (head at -y): head counterbore into the spigot, clearance hole,
    # side-loaded nut slot (R21 form) centred on the foot axis, its channel out through the spigot's
    # back (print-up, so the slot has no roof; the hex's lower corner rises at 60 deg) ---
    zb = bolt_z()
    head = _frame((0, -P.TIBIA_CAP_BOLT_SEAT, zb), (0, 1, 0))            # head seat, +z head -> nut
    nut_face = P.M3_NUT_DEPTH / 2                                        # slot spans y -1.4 .. 1.4
    grip = -nut_face + P.TIBIA_CAP_BOLT_SEAT                             # head seat to the nut's seat
    screw = screw_length(grip)
    body -= counterbore(P.TIBIA_SPIGOT_R).moved(_frame((0, -P.TIBIA_CAP_BOLT_SEAT, zb), (0, -1, 0)))
    body -= clearance_hole(screw + _OVER).moved(head)
    nut_loc = NutSlot(_frame((0, nut_face, zb), (0, -1, 0), (-1, 0, 0)))
    body -= nut_slot(P.TIBIA_SPIGOT_R + _OVER).moved(nut_loc)

    # --- cable clip tunnel ---
    body -= _box(-h - _OVER, _FAR, y_wall, y_wall + slot_w, zt - slot_h / 2, zt + slot_h / 2)

    solid = Part(body.wrapped)

    # print pose: the front face down on the bed (turn its normal onto -z about y)
    turn = Location((0, 0, 0), (0, math.degrees(a) + 90.0, 0))
    bb = solid.moved(turn).bounding_box()
    print_location = Location((-bb.min.X, -bb.min.Y, -bb.min.Z)) * turn

    datums = {
        "knee_axis": Axis((0, 0, 0), (0, 1, 0)),
        "foot_centre": Vector(0, 0, zc),
        "cap_bolt": head,                                                # cross-bolt head seat, +z head -> nut
        "knee_servo": servo,                                             # knee STS3215 servo frame at knee 90
        "knee_bearing": _frame(_at(servo, 0, 0, s.bearing_centre), tuple(servo.z_axis.direction)),
    }
    return BuiltPart(
        name="tibia", solid=solid, material="PETG", print_class="link",
        print_location=print_location, datums=datums,
        screws=[screw], nuts=1, nut_pockets=[nut_loc],
    )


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
    """R19 (b), R22: the tibia, at KNEE_INSERT_DEG, slides along KNEE_INSERT_DIR from clear of the femur to seated,
    shifted `shift` along the knee axis (within half of PITCH_ASSY_CLEAR either way): path_overlaps against the femur
    and the knee STS3215 (horn on; its centre screw goes in last). The tibia tests and cad.checks.run_all call it."""
    femur = femur_mod.build()
    sim = P.KNEE_INSERT_DEG - 90.0
    rider = build().solid.moved(Location((P.FEMUR_LEN, shift, 0)) * Location((0, 0, 0), (0, -sim, 0)))
    servo = servo_without_centre_screw(vendor_parts.load("sts3215").solid, P.STS3215_GEOM)
    return path_overlaps(rider, [femur.solid, servo.moved(femur.datums["tibia_servo"])], P.KNEE_INSERT_DIR)


def knee_posed(solid, knee_deg: float, shift: float = 0.0):
    """A tibia-frame solid in the femur frame at knee angle knee_deg (brief convention): the tibia turns about -y by
    the sim angle knee_deg - 90 (zero hangs along -z), shifted `shift` along the knee axis."""
    return solid.moved(Location((P.FEMUR_LEN, shift, 0)) * Location((0, 0, 0), (0, -(knee_deg - 90.0), 0)))


def femur_end_overlaps(knee_deg: float) -> list[tuple[str, str, float]]:
    """(part, solid, volume) where the tibia or its cap, posed at knee_deg, overlaps the femur or the knee STS3215 by
    more than COLLISION_VOL (R26: both ends of KNEE_RANGE_DEG among the poses; the tibia tests sweep 30..160 every
    10 deg and the gait's deepest fold, run_all KNEE_RANGE_DEG every JOINT_SWEEP_STEP_DEG[1])."""
    from cad.parts import foot_cap                       # it imports this module
    femur = femur_mod.build()
    servo = vendor_parts.load("sts3215").solid.moved(femur.datums["tibia_servo"])
    out = []
    for part in (build(), foot_cap.build()):
        posed = knee_posed(part.solid, knee_deg)
        out += [(part.name, name, round(v, 3)) for name, s in (("femur", femur.solid), ("sts3215", servo))
                if (v := hits(posed, s)) > P.COLLISION_VOL]
    return out


def flank_probes() -> list[Probe]:
    """Between its cheeks the tibia stays PITCH_CLEVIS_CLEAR off the femur's flank (FEMUR_HALF_H either side of its
    centre line) at TIBIA_FOLD_DEG, all along the femur: points of that zone, in the tibia frame, hold no tibia."""
    to_tibia = Location((0, 0, 0), (0, P.TIBIA_FOLD_DEG - 90.0, 0))   # femur frame at the knee -> tibia
    flank = P.FEMUR_HALF_H + P.PITCH_CLEVIS_CLEAR - 0.2
    return [Probe(f"off the femur's flank at x {x}, y {y:g}, z {z:.2f}", (to_tibia * Location((x, y, z))).position,
                  False)
            for x in range(-int(P.FEMUR_LEN), 0, 5) for y in (-20.0, 0.0, 20.0) for z in (-flank, 0.0)]
