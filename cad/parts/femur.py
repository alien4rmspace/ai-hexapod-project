"""Femur link: clevis on the STS3250 at the hip, holder for the tibia STS3215 at the knee.

Femur frame (the sim's femur link frame at zero angle): origin on the femur axis, y along it,
x along the link to the knee axis at (FEMUR_LEN, 0, 0), z up. The femur turns about -y.

Both pitch joints share one axial stack (`pitch_stack`, servo-frame z; see the params comment).
- Hip, femur = rider: a horn cheek whose hub passes the coxa bracket's plate onto the STS3250
  horn (supplied screws on the horn bolt circle), and an idler cheek holding a 623 bearing on
  the bracket's M3 axle. The STS3250 interface is provisional: STS3250_GEOM is a placeholder
  seeded from the STS3215, every value unverified.
- Knee, femur = holder: a box around the STS3215 (plate on the horn side, arm across the back,
  top plate, far-end wall), open below and at the near end so the servo slides in from +x
  before its horn goes on. The arm carries the knee idler axle: the femur's M3 screw, head on
  the tibia bearing's inner race, nut captive in a pocket on the arm's servo side.
- Between them a U channel (top and bottom flanges, web on the -y face, two ribs) carries the
  bus cable from a web hole near the hip to the knee servo's connector, through the far-end
  wall and a groove in the arm. Zip-tie slot pairs in the web are the clip points.

The -y face is flat from end to end; the part prints on it.
"""
from __future__ import annotations

import functools
import math
from typing import NamedTuple

from build123d import Align, Axis, Box, Cylinder, Location, Part, Plane, Polygon, Vector, extrude

from cad import params as P
from cad import vendor_parts
from cad.fasteners import bearing_seat, clearance_hole, counterbore, nut_pocket, screw_length
from cad.part import BuiltPart

_EPS = 0.01
_BRIDGE_T = 4.0                     # wall joining the hip cheeks, from x = PITCH_CLEVIS_R
_HIP_BOX_END = 40.0                 # the horn cheek and the full-width flanges run to here
_RIBS = (57.0, 69.0)                # rib start x, MIN_WALL thick
_RIB_NOTCH = (7.0, 4.5)             # cable notch at the web: height above the web, half-width
_CABLE_ENTRY = (44.0, 52.0, 4.0)    # web hole for the bus cable: x0, x1, half-height
_TIE_SLOTS = (64.5, 76.0)           # zip-tie slot pairs through the web (clip points), centre x
_TIE_SLOT = (2.0, 4.0, 6.5)         # slot width (x), height (z), centre offset from the axis (z)
_CABLE_W, _CABLE_GROOVE = 6.0, 2.0  # bus-cable passage at the knee: width, groove depth in the arm
_BOSS_WALL = 1.25                   # around a case-screw counterbore


class PitchStack(NamedTuple):
    """Axial positions of a pitch joint in the servo frame (z, mm; +z out of the shaft)."""
    horn_face: float        # horn top: the rider's hub sits on it
    plate_out: float        # holder plate spans 0 .. plate_out on the housing top
    horn_cheek_in: float    # rider horn cheek
    horn_cheek_out: float
    back: float             # housing back face
    arm_in: float           # holder arm across the back; its nut pocket opens here, toward the servo
    arm_out: float          # the holder's spacer boss stands from here to idler_cheek_in
    idler_cheek_in: float   # rider idler cheek; the bearing's inner face is flush with it
    bearing_centre: float
    axle_head: float        # bearing outer face: the axle screw's head seat
    idler_cheek_out: float
    nut_seat: float         # bottom of the holder's nut pocket

    @property
    def axle_grip(self) -> float:
        """Head seat to nut seat: what the axle screw clamps (bearing race, spacer, arm)."""
        return self.nut_seat - self.axle_head

    @property
    def mid(self) -> float:
        """Middle of the holder and of the rider (they share it)."""
        return (self.plate_out + self.arm_out) / 2


def pitch_stack(g: P.ServoGeom) -> PitchStack:
    horn_in = P.PITCH_PLATE_T + P.PITCH_AXIAL_GAP
    back = -g.body[2]
    arm_in = back - P.PITCH_BACK_GAP
    arm_out = arm_in - P.PITCH_ARM_T
    idler_in = arm_out - P.PITCH_AXIAL_GAP
    return PitchStack(
        horn_face=g.horn_h, plate_out=P.PITCH_PLATE_T,
        horn_cheek_in=horn_in, horn_cheek_out=horn_in + P.PITCH_CHEEK_T,
        back=back, arm_in=arm_in, arm_out=arm_out,
        idler_cheek_in=idler_in, bearing_centre=idler_in - P.BRG_W / 2, axle_head=idler_in - P.BRG_W,
        idler_cheek_out=idler_in - P.PITCH_CHEEK_T, nut_seat=arm_in - P.M3_NUT_DEPTH,
    )


def _frame(origin, z_dir, x_dir=(1.0, 0.0, 0.0)) -> Location:
    return Location(Plane(origin=origin, x_dir=x_dir, z_dir=z_dir))


def _at(loc: Location, x: float, y: float, z: float) -> Vector:
    """A point given in loc's frame, in the femur frame."""
    return (loc * Location((x, y, z))).position


def _box(x0, x1, y0, y1, z0, z1) -> Part:
    (x0, x1), (y0, y1), (z0, z1) = sorted((x0, x1)), sorted((y0, y1)), sorted((z0, z1))
    b = Box(x1 - x0, y1 - y0, z1 - z0, align=(Align.MIN, Align.MIN, Align.MIN))
    return Part(b.moved(Location((x0, y0, z0))).wrapped)


def _ycyl(r: float, y0: float, y1: float, x: float = 0.0, z: float = 0.0) -> Part:
    """Cylinder along y between y0 and y1 (either order) through (x, z)."""
    lo, hi = sorted((y0, y1))
    c = Cylinder(r, hi - lo, align=(Align.CENTER, Align.CENTER, Align.MIN))
    return Part(c.moved(_frame((x, lo, z), (0, 1, 0))).wrapped)


def _xz_prism(pts: list[tuple[float, float]], y0: float, y1: float) -> Part:
    """Polygon of (x, z) points extruded along y between y0 and y1."""
    lo, hi = sorted((y0, y1))
    face = Polygon(*[(x, -z) for x, z in pts], align=None)   # the frame's local y is world -z
    face = face.moved(_frame((0, lo, 0), (0, 1, 0)))
    return Part(extrude(face, amount=hi - lo, dir=(0, 1, 0)).wrapped)


def _y_dir(d: tuple[float, float, float]) -> float:
    if abs(d[1]) != 1.0:
        raise ValueError(f"servo z must lie along the femur axis (+-y), got {d}")
    return d[1]


@functools.cache
def build() -> BuiltPart:
    if P.FEMUR_SERVO_X_DIR != (-1.0, 0.0, 0.0) or P.KNEE_SERVO_X_DIR != (-1.0, 0.0, 0.0):
        raise ValueError("the femur is laid out for servos whose far ends point -x")
    gh, gk = P.STS3250_GEOM, P.STS3215_GEOM
    sh, sk = pitch_stack(gh), pitch_stack(gk)
    zh, zk = _y_dir(P.FEMUR_SERVO_Z_DIR), _y_dir(P.KNEE_SERVO_Z_DIR)
    L, H, T, R = P.FEMUR_LEN, P.FEMUR_HALF_H, P.MIN_WALL, P.PITCH_CLEVIS_R

    # Axial layout: knee holder centred on the leg plane; the hip rider's outer face flush with
    # the knee holder's on the bed side.
    y0k = -sk.mid * zk
    yk = lambda s: y0k + s * zk                                          # noqa: E731
    bed, y_top = sorted((yk(sk.plate_out), yk(sk.arm_out)))
    y0h = bed - min(sh.idler_cheek_out * zh, sh.horn_cheek_out * zh)
    yh = lambda s: y0h + s * zh                                          # noqa: E731
    y_hip_top = max(yh(sh.idler_cheek_out), yh(sh.horn_cheek_out))
    hip = _frame((0, y0h, 0), P.FEMUR_SERVO_Z_DIR, P.FEMUR_SERVO_X_DIR)  # STS3250 servo frame
    knee = _frame((L, y0k, 0), P.KNEE_SERVO_Z_DIR, P.KNEE_SERVO_X_DIR)   # tibia STS3215 servo frame

    # Knee box extents along x and z.
    x_far_in = L - (gk.body[0] - gk.shaft_from_end + P.SERVO_CLEAR)      # far-end wall, servo side
    x_far_out = x_far_in - P.PITCH_PLATE_T
    z_under, z_top_in = -P.FEMUR_KNEE_UNDER, gk.body[1] / 2 + P.SERVO_CLEAR
    slope = (H - P.FEMUR_KNEE_UNDER) / (x_far_in - _HIP_BOX_END)
    z_bot = lambda x: -H + max(0.0, x - _HIP_BOX_END) * slope            # noqa: E731

    # --- hip: two cheeks, the bridge wall, the hub ---
    def cheek(y0, y1, x_end):
        return _ycyl(H, y0, y1) + _box(0, x_end, y0, y1, -H, H)

    body = cheek(yh(sh.idler_cheek_out), yh(sh.idler_cheek_in), R + _BRIDGE_T)
    body += cheek(yh(sh.horn_cheek_in), yh(sh.horn_cheek_out), _HIP_BOX_END)
    body += _ycyl(gh.horn_d / 2, yh(gh.horn_h), yh(sh.horn_cheek_in))

    # --- beam: U channel open toward +y, full height to the knee box ---
    outer = [(R, H), (x_far_in, H), (x_far_in, z_under), (_HIP_BOX_END, -H), (R, -H)]
    body += _xz_prism(outer, bed, y_top)
    body += _box(R, _HIP_BOX_END, y_top, y_hip_top, -H, H)
    xi = R + _BRIDGE_T
    inner = [(xi, H - T), (x_far_out, H - T), (x_far_out, z_bot(x_far_out) + T),
             (_HIP_BOX_END, -H + T), (xi, -H + T)]
    body -= _xz_prism(inner, bed + T, y_hip_top - P.PITCH_CHEEK_T)

    # --- knee box around the tibia STS3215 ---
    body += _box(x_far_out, L, bed, y_top, z_under, H) + _ycyl(H, bed, y_top, x=L)
    body -= _box(x_far_in, L + H + 5, yk(0), yk(sk.arm_in), z_under - 10, z_top_in)

    # case-screw bosses at the far-end holes (top: on the plate; bottom: on the arm), trimmed
    # to the servo; through-holes and counterbores come after the union
    servo = vendor_parts.load("sts3215").solid.moved(knee)
    holes, bosses = [], []
    for top in (True, False):
        side = [h for h in gk.case_holes if (h[2] > -gk.body[2] / 2) == top]
        x_far = max(h[0] for h in side)
        for x_s, y_s, z_s in (h for h in side if h[0] == x_far):
            out = 1.0 if top else -1.0                         # servo z away from the housing
            face_in, face_out = (0.0, sk.plate_out) if top else (sk.arm_in, sk.arm_out)
            p = _at(knee, x_s, y_s, z_s)
            r_boss = P.SERVO_SCREW_CBORE_D / 2 + _BOSS_WALL
            bosses.append(_ycyl(r_boss, yk(z_s), yk(face_in), p.X, p.Z))
            holes.append(_ycyl(P.SERVO_SCREW_CLEAR / 2, yk(z_s - out * _EPS), yk(face_out + out), p.X, p.Z))
            holes.append(_ycyl(P.SERVO_SCREW_CBORE_D / 2, yk(z_s + out * P.SERVO_SCREW_GRIP),
                               yk(face_out + out), p.X, p.Z))
    keep = _box(x_far_out, L + H, bed, y_top, z_under, H)
    body += (Part(sum(bosses[1:], bosses[0]).wrapped) & keep) - servo

    # horn hole in the plate; bus-plug window (open below) and cable groove in the arm, and the
    # cable's way through the far-end wall
    body -= _ycyl(gk.horn_d / 2 + P.PITCH_HORN_CLEAR, yk(-_EPS), yk(sk.plate_out + 1), x=L)
    xc = L - gk.cable_exit[0]
    wx, wy = P.BUS_PLUG_WINDOW[0] / 2, P.BUS_PLUG_WINDOW[1] / 2
    body -= _box(xc - wx, xc + wx, yk(sk.arm_in + 1), yk(sk.arm_out - 1), z_under - 10, wy)
    body -= _box(x_far_in - _EPS, xc - wx + _EPS, yk(sk.arm_in + 1), yk(sk.arm_in - _CABLE_GROOVE),
                 -_CABLE_W / 2, _CABLE_W / 2)
    body -= _box(x_far_out - 1, x_far_in + 1, yk(sk.back + 1), yk(sk.arm_in - _CABLE_GROOVE),
                 -_CABLE_W / 2, _CABLE_W / 2)
    for h in holes:
        body -= h

    # knee idler axle: spacer boss under the tibia bearing's inner race, bolt hole, nut pocket
    body += _ycyl(P.PITCH_SPACER_D / 2, yk(sk.arm_out), yk(sk.idler_cheek_in), x=L)
    toward_servo = (0.0, float(zk), 0.0)
    away = (0.0, -float(zk), 0.0)
    depth = sk.arm_in - sk.idler_cheek_in
    body -= clearance_hole(depth + 2 * _EPS).moved(_frame(_at(knee, 0, 0, sk.idler_cheek_in - _EPS), toward_servo))
    nut_loc = _frame(_at(knee, 0, 0, sk.arm_in), away)
    body -= nut_pocket().moved(nut_loc)

    # --- hip: horn screw holes and counterbores, centre-screw recess, bearing seat and lip ---
    up = (0.0, float(zh), 0.0)
    for k in range(gh.horn_bolts):
        a = math.radians(45 + 360 / gh.horn_bolts * k)    # the horn's holes sit at 45 deg to x
        p = _at(hip, gh.horn_bolt_circle / 2 * math.cos(a), gh.horn_bolt_circle / 2 * math.sin(a), 0)
        body -= _ycyl(P.HORN_SCREW_CLEAR / 2, yh(gh.horn_h - _EPS), yh(sh.horn_cheek_out + 1), p.X, p.Z)
        cb_depth = sh.horn_cheek_out - sh.horn_cheek_in + 1
        body -= counterbore(cb_depth).moved(_frame((p.X, yh(sh.horn_cheek_in), p.Z), up))
    body -= _ycyl(P.HORN_HUB_RECESS_D / 2, yh(gh.horn_h - _EPS), yh(gh.horn_h + P.HORN_HUB_RECESS_H))
    down = (0.0, -float(zh), 0.0)
    body -= bearing_seat(P.BRG_W + _EPS).moved(_frame((0, yh(sh.idler_cheek_in + _EPS), 0), down))
    body -= _ycyl(P.PITCH_LIP_D / 2, yh(sh.axle_head + _EPS), yh(sh.idler_cheek_out - 1))

    # --- channel: ribs with cable notches, cable entry hole, zip-tie slots ---
    for x_r in _RIBS:
        rib = _box(x_r, x_r + T, bed + T - _EPS, y_top, z_bot(x_r + T) + T - _EPS, H - T + _EPS)
        notch = _box(x_r - 1, x_r + T + 1, bed + T - 1, bed + T + _RIB_NOTCH[0], -_RIB_NOTCH[1], _RIB_NOTCH[1])
        body += rib - notch
    x0, x1, ez = _CABLE_ENTRY
    body -= _box(x0, x1, bed - 1, bed + T + 1, -ez, ez)
    slot_w, slot_h, slot_z = _TIE_SLOT
    for xs in _TIE_SLOTS:
        for s in (-1, 1):
            body -= _box(xs - slot_w / 2, xs + slot_w / 2, bed - 1, bed + T + 1,
                         s * slot_z - slot_h / 2, s * slot_z + slot_h / 2)

    solid = Part(body.wrapped)

    # print pose: the -y face down on the bed
    turn = Location((0, 0, 0), (90, 0, 0))
    bb = solid.moved(turn).bounding_box()
    print_location = Location((-bb.min.X, -bb.min.Y, -bb.min.Z)) * turn

    hz_dir, kz_dir = hip.z_axis.direction, knee.z_axis.direction   # screws run head -> nut along these
    datums = {
        "femur_axis": Axis((0, 0, 0), (0, 1, 0)),
        "knee_axis": Axis((L, 0, 0), (0, 1, 0)),
        "femur_servo": hip,                                              # STS3250 servo frame
        "femur_bearing": _frame(_at(hip, 0, 0, sh.bearing_centre), hz_dir),
        "femur_axle": _frame(_at(hip, 0, 0, sh.axle_head), hz_dir),     # bracket's screw head seat
        "tibia_servo": knee,                                             # knee STS3215 servo frame
        "knee_bearing": _frame(_at(knee, 0, 0, sk.bearing_centre), kz_dir),  # tibia's 623 centre
        "knee_axle": _frame(_at(knee, 0, 0, sk.axle_head), kz_dir),     # femur's screw head seat
        "knee_cable": _at(knee, *gk.cable_exit),
    }
    return BuiltPart(
        name="femur", solid=solid, material="PETG", print_class="link",
        print_location=print_location, datums=datums,
        screws=[screw_length(sk.axle_grip)], nuts=1, nut_pockets=[nut_loc],
    )
