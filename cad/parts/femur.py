"""Femur link: clevis on the STS3250 at the hip, holder for the tibia STS3215 at the knee.

Femur frame (the sim's femur link frame at zero angle): origin on the femur axis, y along it,
x along the link to the knee axis at (FEMUR_LEN, 0, 0), z up. The femur turns about -y.

Both pitch joints share one axial stack (`pitch_stack`, servo-frame z; see the params comment).
- Hip, femur = rider: a horn cheek whose hub (PITCH_HUB_D) passes the coxa bracket's plate onto
  the STS3250 horn (supplied screws on the horn bolt circle), and an idler cheek holding a 623
  bearing on the bracket's M3 axle. The STS3250 interface is provisional: STS3250_GEOM is a
  placeholder seeded from the STS3215, every value unverified.
- Knee, femur = holder: a box around the STS3215 (plate on the horn side, arm across the back,
  top plate, far-end wall), open below and at the near end so the servo slides in from +x
  before its horn goes on. The arm carries the knee idler axle: the femur's M3 screw, head on
  the tibia bearing's inner race, nut in a side-loaded slot inside the arm (R21, captured on
  both faces, its channel open downward so it goes in with the servo fitted). Four
  supplied case screws (the far-end pair on each face) sit in pads that grow from the top plate.
- At both joints the holder is centred on the leg plane (y = 0), so the femur is symmetric at
  the knee and the hip clevis straddles the STS3250 and its bracket. A closed box joins the two
  hip cheeks (bridge wall at PITCH_CLEVIS_R, flanges, end wall at FEMUR_HIP_BOX_END).
- Assembly (R19): a rider slides onto its holder at its seated axial position, its hub entering
  the holder plate through a slot (`hub_slot`) open toward where it comes from; the horn's
  centre screw goes in last through the rider's hub. The femur slides onto the bracket along
  HIP_INSERT_DIR; its hip hub has the centre_hole_d hole through it. The knee plate's slot opens
  downward (KNEE_INSERT_DIR: the tibia slides on from below).
- From there a U channel (top and bottom flanges, web on the -y face, ribs) runs to the knee.
  Bus cable (R25, R28; cad.leg models and sweeps it): stock leads have plugs crimped on both
  ends, so the lead passes no closed hole. Past the hip box it rises up the -y face and runs
  along the top face, tied through zip-tie slot pairs in the top flange (`tie_slot_cutters`, the
  clip points; the first is the hip slack loop's femur end), drops over the +y edge into the
  channel's last bay, and lays into a slot through the far-end wall, open to +y. At the knee
  (R25) it lies in a groove FEMUR_CABLE_GROOVE deep in the arm, under MIN_WALL of arm, laid from
  the servo cavity before the knee servo goes in, and turns off its plug inside the arm's window,
  so nothing of it reaches the arm's outer face that the tibia's idler cheek passes 1.15 mm
  outside. The plug goes on through the window once the servo is seated: fitted
  first, it would ride into the arm.

Print pose (R14): on the flat top face (z = +17), without supports. Horizontal holes of
PRINT_TEARDROP_MIN_D and up get a teardrop roof toward -z (up in the print), bridged flat at
their radius; the round ends of the hip cheeks and the knee box meet the bed through
PRINT_OVERHANG_DEG fills. The horn hub, standing 3.15 mm off its cheek, is the one short
overhang left. The knee plate's hub slot opens upward in the print.
"""
from __future__ import annotations

import functools
import math
from typing import NamedTuple

from build123d import Align, Axis, Box, Cylinder, Location, Part, Plane, Polygon, Vector, extrude

from cad import params as P
from cad import vendor_parts
from cad.fasteners import NutSlot, bearing_seat, clearance_hole, counterbore, nut_slot, screw_length
from cad.part import BuiltPart, Probe, probe_misses, ring
from cad.paths import hits

_EPS = 0.01    # cutter overlap for clean booleans (not a part dimension)
_OVER = 1.0    # cutters run this far past the faces they open (not a part dimension)
_UP = -1.0     # femur z of "up" in the print pose: the femur prints on its +z face
_PROBE_IN = 0.25  # wall probes sit this far inside the wall they check (not a part dimension)
_PROBE_FACE = 0.2  # probes this far off the face they check (not a part dimension)


class PitchStack(NamedTuple):
    """Axial positions of a pitch joint in the servo frame (z, mm; +z out of the shaft). The rider
    is modelled mid-way through its PITCH_ASSY_CLEAR of axial play (R22)."""
    horn_face: float        # horn top: the rider's hub closes onto it when the horn screws are tightened
    hub_face: float         # rider's hub face, PITCH_ASSY_CLEAR / 2 off the horn face
    plate_out: float        # holder plate spans 0 .. plate_out on the housing top
    horn_cheek_in: float    # rider horn cheek
    horn_cheek_out: float
    back: float             # housing back face
    arm_in: float           # holder arm across the back, its face toward the servo
    nut_slot_in: float      # the arm's side-loaded nut slot (R21): its face toward the servo ...
    nut_seat: float         # ... to its face toward the rider, which the nut bears on
    arm_out: float          # the holder's spacer boss stands from here to boss_end
    boss_end: float         # spacer boss end: the 623's inner race is clamped on it
    idler_cheek_in: float   # rider idler cheek, PITCH_ASSY_CLEAR / 2 off boss_end; the bearing's inner face is flush
    bearing_centre: float
    lip_in: float           # bearing's outer face: the cheek's MIN_WALL lip starts here
    axle_head: float        # the axle screw's head seat once clamped (inner race on the boss)
    idler_cheek_out: float
    hub_d: float            # rider hub, hub_face .. horn_cheek_in
    plate_hole_d: float     # hub hole in the holder plate that the hub (and the horn) pass; slotted
                            # at that width toward where the rider comes from (`hub_slot`, R19)
    centre_hole_d: float    # through the rider's hub and horn cheek: the horn's centre screw goes in last

    @property
    def axle_grip(self) -> float:
        """Head seat to nut seat: what the axle screw clamps (bearing race, spacer, arm)."""
        return self.nut_seat - self.axle_head

    @property
    def mid(self) -> float:
        """Middle of the holder: it sits on the leg plane at both joints."""
        return (self.plate_out + self.arm_out) / 2


def pitch_stack(g: P.ServoGeom) -> PitchStack:
    need = g.horn_bolt_circle + P.HORN_SCREW_CLEAR + 2 * P.MIN_WALL
    if P.PITCH_HUB_D < need:
        raise ValueError(f"PITCH_HUB_D {P.PITCH_HUB_D} leaves under MIN_WALL round the horn screws (need {need})")
    slot_wall = (P.PITCH_ARM_T - P.M3_NUT_DEPTH) / 2          # nut slot centred in the arm
    if slot_wall < P.M3_NUT_WALL:
        raise ValueError(f"PITCH_ARM_T {P.PITCH_ARM_T} leaves under M3_NUT_WALL on the nut slot's faces")
    half = P.PITCH_ASSY_CLEAR / 2
    horn_in = P.PITCH_PLATE_T + P.PITCH_AXIAL_GAP
    back = -g.body[2]
    arm_in = back - P.PITCH_BACK_GAP
    arm_out = arm_in - P.PITCH_ARM_T
    boss_end = arm_out - P.PITCH_AXIAL_GAP
    idler_in = boss_end - half
    return PitchStack(
        horn_face=g.horn_h, hub_face=g.horn_h + half, plate_out=P.PITCH_PLATE_T,
        horn_cheek_in=horn_in, horn_cheek_out=horn_in + P.PITCH_CHEEK_T,
        back=back, arm_in=arm_in, nut_slot_in=arm_in - slot_wall,
        nut_seat=arm_in - slot_wall - P.M3_NUT_DEPTH, arm_out=arm_out, boss_end=boss_end,
        idler_cheek_in=idler_in, bearing_centre=idler_in - P.BRG_W / 2, lip_in=idler_in - P.BRG_W,
        axle_head=boss_end - P.BRG_W, idler_cheek_out=idler_in - P.PITCH_IDLER_CHEEK_T,
        hub_d=P.PITCH_HUB_D, plate_hole_d=max(P.PITCH_HUB_D, g.horn_d) + 2 * P.PITCH_HORN_CLEAR,
        centre_hole_d=P.HORN_CENTRE_HOLE_D,
    )


def hub_slot(s: PitchStack, servo: Location, insert_dir: tuple[float, float, float],
             reach: float = P.PITCH_CLEVIS_R + _OVER) -> Part:
    """Cutter for a holder plate's hub hole (R19): plate_hole_d round the servo axis, run out at
    that width for `reach` toward where the rider comes from (against insert_dir), through the
    plate (servo z 0 .. plate_out). insert_dir and the result are in the frame `servo` is given in.
    The default reach clears a holder kept inside PITCH_CLEVIS_R of the axis."""
    inv = servo.inverse()
    d = (inv * Location(tuple(insert_dir))).position - inv.position     # insert_dir in the servo frame
    if abs(d.Z) > 1e-6 or d.length < 1e-6:
        raise ValueError(f"insertion {insert_dir} must be square to the joint axis")
    h = s.plate_out + _OVER + _EPS
    hole = Cylinder(s.plate_hole_d / 2, h, align=(Align.CENTER, Align.CENTER, Align.MIN))
    run = Box(reach, s.plate_hole_d, h, align=(Align.MIN, Align.CENTER, Align.MIN))
    run = run.moved(Location((0, 0, 0), (0, 0, math.degrees(math.atan2(-d.Y, -d.X)))))
    return Part((hole + run).moved(servo * Location((0, 0, -_EPS))).wrapped)


def case_screw_holes(g: P.ServoGeom) -> list[tuple[float, float, float]]:
    """The case holes a holder uses: the far-end pair on each face. The near ones sit inside
    the plate hole's counterbore reach, by the bus plugs and by the STEP's rear horn."""
    used = []
    for top in (True, False):
        side = [h for h in g.case_holes if (h[2] > -g.body[2] / 2) == top]
        x_far = max(h[0] for h in side)
        used += [h for h in side if h[0] == x_far]
    return used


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
    local = [(x, -z) for x, z in pts]                         # the frame's local y is world -z
    area2 = sum(a[0] * b[1] - b[0] * a[1] for a, b in zip(local, local[1:] + local[:1]))
    if area2 < 0:
        local.reverse()                                       # keep the face counter-clockwise
    face = Polygon(*local, align=None).moved(_frame((0, lo, 0), (0, 1, 0)))
    return Part(extrude(face, amount=hi - lo, dir=(0, 1, 0)).wrapped)


def _yz_prism(pts: list[tuple[float, float]], x0: float, x1: float) -> Part:
    """Polygon of (y, z) points extruded along x between x0 and x1."""
    lo, hi = sorted((x0, x1))
    area2 = sum(a[0] * b[1] - b[0] * a[1] for a, b in zip(pts, pts[1:] + pts[:1]))
    face = Polygon(*(pts if area2 > 0 else pts[::-1]), align=None).moved(_frame((lo, 0, 0), (1, 0, 0), (0, 1, 0)))
    return Part(extrude(face, amount=hi - lo, dir=(1, 0, 0)).wrapped)


def _overhang(r: float) -> tuple[tuple[float, float], tuple[float, float]]:
    """For a round edge of radius r: (sideways, along) offsets of the tangent point where the
    surface reaches PRINT_OVERHANG_DEG from vertical, and of the corner where that tangent meets
    a flat at distance r (the bed, or a teardrop's bridged roof)."""
    a = math.radians(90.0 - P.PRINT_OVERHANG_DEG)
    t = r * (1 - math.cos(a)) / math.sin(a)
    return (r * math.sin(a), r * math.cos(a)), (r * math.sin(a) - t * math.cos(a), r)


def _hole(r: float, y0: float, y1: float, x: float = 0.0, z: float = 0.0) -> Part:
    """Horizontal round hole along y; teardrop roof (toward print-up) from PRINT_TEARDROP_MIN_D."""
    cut = _ycyl(r, y0, y1, x, z)
    if 2 * r >= P.PRINT_TEARDROP_MIN_D:
        cut += _teardrop_roof(r, y0, y1, x, z)
    return cut


def _teardrop_roof(r: float, y0: float, y1: float, x: float = 0.0, z: float = 0.0) -> Part:
    (ts, ta), (fs, fa) = _overhang(r)
    pts = [(x, z), (x + ts, z + _UP * ta), (x + fs, z + _UP * fa), (x - fs, z + _UP * fa), (x - ts, z + _UP * ta)]
    return _xz_prism(pts, y0, y1)


def _bed_fill(r: float, y0: float, y1: float, x: float, side: float) -> Part:
    """Fill where a round end of radius r about (x, 0) meets the bed at z = -_UP * r, on the
    +x (side 1) or -x (side -1) side, so it rises from the bed at PRINT_OVERHANG_DEG."""
    (ts, ta), (fs, fa) = _overhang(r)
    d = -_UP
    return _xz_prism([(x, 0), (x + side * ts, d * ta), (x + side * fs, d * fa), (x, d * fa)], y0, y1)


def _y_dir(d: tuple[float, float, float]) -> float:
    if abs(d[1]) != 1.0:
        raise ValueError(f"servo z must lie along the femur axis (+-y), got {d}")
    return d[1]


def _beam_faces() -> tuple[float, float]:
    """The beam's -y and +y faces: the knee holder's plate and arm outer faces."""
    sk, zk = pitch_stack(P.STS3215_GEOM), _y_dir(P.KNEE_SERVO_Z_DIR)
    y0k = -sk.mid * zk
    return tuple(sorted((y0k + sk.plate_out * zk, y0k + sk.arm_out * zk)))


def _far_wall() -> tuple[float, float]:
    """x of the knee box's far-end wall: its servo-side face and its outer face, toward the hip."""
    gk = P.STS3215_GEOM
    x_in = P.FEMUR_LEN - (gk.body[0] - gk.shaft_from_end + P.SERVO_CLEAR)
    return x_in, x_in - P.FEMUR_END_WALL_T


def _underside_z(x: float) -> float:
    """z of the beam's underside at x: -FEMUR_HALF_H to the hip box's end, rising from there to -FEMUR_KNEE_UNDER at
    the far-end wall's servo-side face."""
    x_in, _ = _far_wall()
    slope = (P.FEMUR_HALF_H - P.FEMUR_KNEE_UNDER) / (x_in - P.FEMUR_HIP_BOX_END)
    return -P.FEMUR_HALF_H + max(0.0, x - P.FEMUR_HIP_BOX_END) * slope


def torsion_couples() -> list[torsion.Couple]:
    """Where the femur carries torsion as a plate couple (spec s5, s9): two plates fixed between stiff boxes, bending
    in their own planes. Each couple's J replaces the cut sections' between its s0 and s1 (cad.stiffness.link_tables).
    - The hip clevis, s 0 to PITCH_CLEVIS_R: the horn and idler cheeks, PITCH_CHEEK_T and PITCH_IDLER_CHEEK_T thick by
      2 x FEMUR_HALF_H tall, h their centres apart in the hip's pitch stack; free at the axis end (a cantilever).
    - The beam, FEMUR_HIP_BOX_END to the knee box's far-end wall (its outer face): the top and bottom flanges, MIN_WALL
      thick by the beam's width, h their centres apart at mid-span, between the hip box and the knee box."""
    from cad import torsion          # not at the top: cad.torsion imports cad.stiffness, which imports this module
    sh, tall, t = pitch_stack(P.STS3250_GEOM), 2 * P.FEMUR_HALF_H, P.MIN_WALL
    h_cheeks = abs(sh.horn_cheek_in + sh.horn_cheek_out - sh.idler_cheek_in - sh.idler_cheek_out) / 2
    clevis = torsion.couple_j(P.PITCH_CLEVIS_R, h_cheeks, P.PITCH_CHEEK_T * tall ** 3 / 12,
                              P.PITCH_IDLER_CHEEK_T * tall ** 3 / 12, cantilever=True)
    x0, (_, x1) = P.FEMUR_HIP_BOX_END, _far_wall()
    y_lo, y_hi = _beam_faces()
    flange = t * (y_hi - y_lo) ** 3 / 12
    h_flanges = (P.FEMUR_HALF_H - t / 2) - (_underside_z((x0 + x1) / 2) + t / 2)
    return [torsion.Couple(0.0, P.PITCH_CLEVIS_R, clevis),
            torsion.Couple(x0, x1, torsion.couple_j(x1 - x0, h_flanges, flange, flange))]


class TiePair(NamedTuple):
    """A zip-tie slot pair through a wall (a lead's clip point): the tie comes out of one slot, over
    the lead on the wall's open side, back through the other, and closes behind the wall."""
    slots: tuple[Part, Part]            # cutters, running _OVER past both faces
    out: tuple[float, float, float]     # unit normal of the open face, toward the lead's side
    face: float                         # the open face's position along `out` (point . out)
    back: float                         # the wall's other face, the same measure


def tie_slot_pairs() -> list[TiePair]:
    """The zip-tie slot pairs (FEMUR_TIE_SLOT at FEMUR_TIE_SLOTS), the bus lead's clip points: through
    the top flange (MIN_WALL) into the channel, either side of the lead's line along the top face
    (the beam's centre, y mid-way between its faces). Femur frame."""
    y_mid = sum(_beam_faces()) / 2
    slot_w, slot_h, off = P.FEMUR_TIE_SLOT
    H = P.FEMUR_HALF_H
    return [TiePair(tuple(_box(xs - slot_w / 2, xs + slot_w / 2, y_mid + s * off - slot_h / 2,
                               y_mid + s * off + slot_h / 2, H - P.MIN_WALL - _OVER, H + _OVER) for s in (-1, 1)),
                    (0.0, 0.0, 1.0), H, H - P.MIN_WALL)
            for xs in P.FEMUR_TIE_SLOTS]


def tie_slot_cutters() -> list[Part]:
    """Every tie slot's cutter (`tie_slot_pairs`)."""
    return [cut for pair in tie_slot_pairs() for cut in pair.slots]


@functools.cache
def build() -> BuiltPart:
    if P.FEMUR_SERVO_X_DIR != (-1.0, 0.0, 0.0) or P.KNEE_SERVO_X_DIR != (-1.0, 0.0, 0.0):
        raise ValueError("the femur is laid out for servos whose far ends point -x")
    if P.KNEE_INSERT_DIR != (0.0, 0.0, 1.0):
        raise ValueError("the femur's knee plate is slotted for a tibia sliding on from below")
    gh, gk = P.STS3250_GEOM, P.STS3215_GEOM
    sh, sk = pitch_stack(gh), pitch_stack(gk)
    zh, zk = _y_dir(P.FEMUR_SERVO_Z_DIR), _y_dir(P.KNEE_SERVO_Z_DIR)
    L, H, T, R = P.FEMUR_LEN, P.FEMUR_HALF_H, P.MIN_WALL, P.PITCH_CLEVIS_R
    hip_end = P.FEMUR_HIP_BOX_END

    # Axial layout: at both joints the holder is centred on the leg plane (y = 0).
    y0k, y0h = -sk.mid * zk, -sh.mid * zh
    yk = lambda s: y0k + s * zk                                          # noqa: E731
    yh = lambda s: y0h + s * zh                                          # noqa: E731
    y_lo, y_hi = sorted((yk(sk.plate_out), yk(sk.arm_out)))              # knee holder = beam width
    hip_lo, hip_hi = sorted((yh(sh.idler_cheek_out), yh(sh.horn_cheek_out)))   # hip rider span
    hip_in_lo, hip_in_hi = sorted((yh(sh.idler_cheek_in), yh(sh.horn_cheek_in)))  # cheek inner faces
    hip = _frame((0, y0h, 0), P.FEMUR_SERVO_Z_DIR, P.FEMUR_SERVO_X_DIR)  # STS3250 servo frame
    knee = _frame((L, y0k, 0), P.KNEE_SERVO_Z_DIR, P.KNEE_SERVO_X_DIR)   # tibia STS3215 servo frame

    # Knee box extents along x and z.
    x_far_in, x_far_out = _far_wall()                                    # far-end wall, servo side and outer face
    z_under, z_top_in = -P.FEMUR_KNEE_UNDER, gk.body[1] / 2 + P.SERVO_CLEAR
    z_bot = _underside_z

    # --- hip: two cheeks (round ends filled to the bed), the hub, and a closed box joining the
    # cheeks: bridge wall at x = PITCH_CLEVIS_R, flanges, an end wall where the beam starts ---
    def cheek(y0, y1):
        return _ycyl(H, y0, y1) + _box(0, R, y0, y1, -H, H) + _bed_fill(H, y0, y1, 0.0, -1.0)

    body = cheek(yh(sh.idler_cheek_out), yh(sh.idler_cheek_in))
    body += cheek(yh(sh.horn_cheek_in), yh(sh.horn_cheek_out))
    body += _ycyl(sh.hub_d / 2, yh(sh.hub_face), yh(sh.horn_cheek_in))
    body += _box(R, hip_end, hip_lo, hip_hi, -H, H)
    body -= _box(R + P.FEMUR_BRIDGE_T, hip_end - T, hip_in_lo, hip_in_hi, -H + T, H - T)

    # --- beam: U channel open toward +y, full height to the knee box ---
    outer = [(hip_end - T, H), (x_far_in, H), (x_far_in, z_under), (hip_end, -H), (hip_end - T, -H)]
    body += _xz_prism(outer, y_lo, y_hi)
    inner = [(hip_end, H - T), (x_far_out, H - T), (x_far_out, z_bot(x_far_out) + T), (hip_end, -H + T)]
    body -= _xz_prism(inner, y_lo + T, y_hi + _OVER)

    # --- knee box around the tibia STS3215 ---
    body += _box(x_far_out, L, y_lo, y_hi, z_under, H) + _ycyl(H, y_lo, y_hi, x=L)
    body += _bed_fill(H, y_lo, y_hi, L, 1.0)
    body -= _box(x_far_in, L + H + _OVER, yk(0), yk(sk.arm_in), -H - _OVER, z_top_in)

    # case-screw pads: from the hole down (print: up) to the top plate, MIN_WALL round the
    # counterbore, trimmed to the servo; through-holes and counterbores come after the union
    servo = vendor_parts.load("sts3215").solid.moved(knee)
    holes, pads = [], []
    r_pad = P.SERVO_SCREW_CBORE_D / 2 + P.MIN_WALL
    for x_s, y_s, z_s in case_screw_holes(gk):
        top = z_s > -gk.body[2] / 2
        out = 1.0 if top else -1.0                             # servo z away from the housing
        face_in, face_out = (0.0, sk.plate_out) if top else (sk.arm_in, sk.arm_out)
        p = _at(knee, x_s, y_s, z_s)
        pads.append(_box(p.X - r_pad, p.X + r_pad, yk(z_s), yk(face_in), p.Z - r_pad, z_top_in))
        holes.append(_ycyl(P.SERVO_SCREW_CLEAR / 2, yk(z_s - out * _EPS), yk(face_out + out * _OVER), p.X, p.Z))
        holes.append(_ycyl(P.SERVO_SCREW_CBORE_D / 2, yk(z_s + out * P.SERVO_SCREW_GRIP),
                           yk(face_out + out * _OVER), p.X, p.Z))
    keep = _box(x_far_out, L + H, y_lo, y_hi, z_under, H)
    body += (Part(sum(pads[1:], pads[0]).wrapped) & keep) - servo

    # hub slot in the plate, open downward for the tibia (R19; in print it opens upward). Past
    # the point where the round end's prong beside it would drop below MIN_WALL, the prong ends
    # square. Bus-plug window in the arm (open below), where the plug goes on with the servo
    # seated; the lead turns off it into a groove FEMUR_CABLE_GROOVE deep in the arm's servo-side
    # face (R25: under MIN_WALL of arm, away from the tibia's idler cheek), which runs open to
    # the housing back, so no sliver of the case-screw pads is left beside it, and on through the
    # far-end wall. There it is a slot open to the +y side (R28: the lead, plugs crimped on both
    # ends, lays in from the channel; the groove from the servo cavity, before the servo goes in)
    body -= hub_slot(sk, knee, P.KNEE_INSERT_DIR)
    r_slot = sk.plate_hole_d / 2
    t_end = math.sqrt(H ** 2 - (r_slot + T) ** 2)
    body -= _box(L + r_slot, L + H + _OVER, yk(-_EPS), yk(sk.plate_out + _OVER), -H - _OVER, -t_end)
    xc = L - gk.cable_exit[0]
    wx, wy = P.BUS_PLUG_WINDOW[0] / 2, P.BUS_PLUG_WINDOW[1] / 2
    body -= _box(xc - wx, xc + wx, yk(sk.arm_in + _OVER), yk(sk.arm_out - _OVER), -H - _OVER, wy)
    # groove and slot section (y, z): BUS_CABLE_W tall at the floor, its print-up side (-z) rising
    # at PRINT_OVERHANG_DEG by FEMUR_GROOVE_CHAMFER, so its flat ceiling overhangs only from there
    groove_floor = sk.arm_in - P.FEMUR_CABLE_GROOVE
    groove_top = max(groove_floor + P.BUS_CABLE_W, sk.back + _OVER)
    c, d = P.BUS_CABLE_W / 2, P.FEMUR_GROOVE_CHAMFER
    y_fl, y_tp = yk(groove_floor), yk(groove_top)
    step = math.copysign(d, y_tp - y_fl)                         # from the floor toward the servo
    ceiling = [(y_tp, c), (y_tp, -c - d), (y_fl + step, -c - d)]
    body -= _yz_prism(ceiling + [(y_fl, -c), (y_fl, c)], x_far_out - _OVER, xc - wx + _EPS)
    y_open = y_hi + _OVER if y_fl > 0 else y_lo - _OVER          # the slot through the far-end wall opens to +y
    body -= _yz_prism(ceiling + [(y_fl, -c), (y_open, -c), (y_open, c)], x_far_out - _OVER, x_far_in)
    for h in holes:
        body -= h

    # knee idler axle: spacer boss under the tibia bearing's inner race, bolt hole, nut slot
    body += _ycyl(P.PITCH_SPACER_D / 2, yk(sk.arm_out), yk(sk.boss_end), x=L)
    toward_servo, away = (0.0, float(zk), 0.0), (0.0, -float(zk), 0.0)
    depth = sk.arm_in - sk.idler_cheek_in
    body -= clearance_hole(depth + 2 * _EPS).moved(_frame(_at(knee, 0, 0, sk.idler_cheek_in - _EPS), toward_servo))
    # side-loaded nut slot (R21), its channel opening downward where the tibia comes from
    nut_loc = NutSlot(_frame(_at(knee, 0, 0, sk.nut_slot_in), away, tuple(-c for c in P.KNEE_INSERT_DIR)))
    body -= nut_slot(H + _OVER).moved(nut_loc)

    # --- hip: horn screw holes and counterbores, centre-screw hole, bearing seat and lip ---
    up = (0.0, float(zh), 0.0)
    r_bolt = gh.horn_bolt_circle / 2
    for k in range(gh.horn_bolts):
        a = math.radians(gh.horn_bolt_angle + 360 / gh.horn_bolts * k)
        p = _at(hip, r_bolt * math.cos(a), r_bolt * math.sin(a), 0)
        body -= _ycyl(P.HORN_SCREW_CLEAR / 2, yh(gh.horn_h - _EPS), yh(sh.horn_cheek_out + _OVER), p.X, p.Z)
        cb_depth = sh.horn_cheek_out - sh.horn_cheek_in + _OVER
        body -= counterbore(cb_depth).moved(_frame((p.X, yh(sh.horn_cheek_in), p.Z), up))
    body -= _hole(sh.centre_hole_d / 2, yh(gh.horn_h - _EPS), yh(sh.horn_cheek_out + _OVER))  # R19: through
    down = (0.0, -float(zh), 0.0)
    seat_y0, seat_y1 = yh(sh.idler_cheek_in + _EPS), yh(sh.lip_in)
    body -= bearing_seat(P.BRG_W + _EPS).moved(_frame((0, seat_y0, 0), down))
    body -= _teardrop_roof((P.BRG_OD + P.FIT_PRESS) / 2, seat_y0, seat_y1)
    body -= _hole(P.PITCH_LIP_D / 2, yh(sh.lip_in + _EPS), yh(sh.idler_cheek_out - _OVER))

    # --- channel: ribs; zip-tie slot pairs, the clip points of the bus lead (R28: it passes no
    # closed hole, so the ribs and the web are whole) ---
    for x_r in P.FEMUR_RIBS:
        body += _box(x_r, x_r + T, y_lo + T - _EPS, y_hi, z_bot(x_r + T) + T - _EPS, H - T + _EPS)
    for cut in tie_slot_cutters():
        body -= cut

    solid = Part(body.wrapped)

    # print pose: the +z face down on the bed (turn half a revolution about x)
    turn = Location((0, 0, 0), (180, 0, 0))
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


def counterbore_probes() -> list[Probe]:
    """MIN_WALL round the knee servo's case-screw counterbores: each open half-way up, MIN_WALL of print round it
    there (the femur tests and cad.checks.run_all check them)."""
    g, loc = P.STS3215_GEOM, build().datums["tibia_servo"]
    s = pitch_stack(g)
    out = []
    for n, (x, y, z) in enumerate(case_screw_holes(g)):
        top = z > -g.body[2] / 2
        up, face_out = (1.0, s.plate_out) if top else (-1.0, s.arm_out)
        mid = loc * Location((x, y, (z + up * P.SERVO_SCREW_GRIP + face_out) / 2))
        out.append(Probe(f"counterbore {n}", mid.position, False))
        out += ring(f"counterbore {n} wall", mid, P.SERVO_SCREW_CBORE_D / 2 + P.MIN_WALL - _PROBE_IN)
    return out


def lip_probes() -> list[Probe]:
    """R17: the hip idler cheek keeps a MIN_WALL lip outboard of its bearing seat: material in the lip ring (servo +y
    = femur +z, below the roof), the lip's hole and the seat open."""
    s, loc = pitch_stack(P.STS3250_GEOM), build().datums["femur_servo"]
    r = (P.PITCH_LIP_D / 2 + (P.BRG_OD + P.FIT_PRESS) / 2) / 2
    out = []
    for z in (s.lip_in - _PROBE_FACE, s.idler_cheek_out + _PROBE_FACE):
        out += [Probe(f"lip at {z:.2f}", _at(loc, 0, r, z), True),
                Probe(f"lip hole at {z:.2f}", _at(loc, 0, 0, z), False)]
    return out + [Probe("bearing seat", _at(loc, 0, r, s.lip_in + _PROBE_FACE), False)]


def wall_probes() -> list[Probe]:
    """Every MIN_WALL probe of the femur."""
    return counterbore_probes() + lip_probes()


# --- fits and assembly checks (the femur tests and cad.checks.run_all call them) ---

def servo_fit_overlaps() -> list[tuple[str, float]]:
    """(servo, volume) for each servo overlapping the femur by more than COLLISION_VOL in its seat: the knee STS3215
    in its holder, and the STS3215 STEP (horn, centre screw) standing in for the STS3250 at the hip, whose hub and
    recess must clear it."""
    femur = build()
    out = []
    for name, datum in (("knee sts3215", "tibia_servo"), ("hip sts3215 stand-in", "femur_servo")):
        v = hits(femur.solid, vendor_parts.load("sts3215").solid.moved(femur.datums[datum]))
        if v > P.COLLISION_VOL:
            out.append((name, round(v, 3)))
    return out


def nut_slot_problems() -> list[str]:
    """R21: the knee-axle nut sits in a slot captured on both faces; its channel runs out of the arm clear of the knee
    servo, so the nut goes in with the servo fitted and can't be pushed out. What fails, if anything."""
    femur = build()
    nut = femur.nut_pockets[0]
    if not isinstance(nut, NutSlot):
        return ["the knee nut has no side-loaded slot"]
    d, w = P.M3_NUT_DEPTH, P.M3_NUT_WALL
    r = (P.M3_CLEAR / 2 + P.M3_NUT_AF / 2) / 2                           # between bolt hole and flats
    probes = [Probe(f"face at {z:.1f}, {y:+.1f}", _at(nut, 0, y, z), True)
              for z in (-w / 2, d + w / 2) for y in (-r, r)]                 # both faces
    probes.append(Probe("the slot", _at(nut, 0, r, d / 2), False))
    probes += [Probe(f"channel at {x:.1f}", _at(nut, x, 0, d / 2), False)       # open to the arm's edge
               for x in (4.0, 8.0, 12.0, P.FEMUR_HALF_H - 0.5)]
    out = probe_misses(femur, probes)
    path = Box(3 * P.FEMUR_HALF_H, P.M3_NUT_AF, d, align=(Align.MIN, Align.CENTER, Align.MIN)).moved(nut)
    if hits(path, vendor_parts.load("sts3215").solid.moved(femur.datums["tibia_servo"])) >= P.CLEAR_VOL:
        out.append("the nut's way in meets the knee servo")
    return out


def knee_groove_problems() -> list[str]:
    """R25, R28: the knee bus lead turns off its plug (BUS_PLUG proud, BUS_LEAD_BEND_R) into a groove FEMUR_CABLE_GROOVE
    deep in the arm's servo-side face from the plug window to the far-end wall. The lead lies inside its floor, MIN_WALL
    of arm stays outside it (where the tibia's idler cheek passes), it is open to the housing back (no sliver of pad);
    through the far-end wall it is a slot open to +y, BUS_CABLE_W wide, so the lead lays in from the channel; its
    print-up side rises at PRINT_OVERHANG_DEG by FEMUR_GROOVE_CHAMFER, then flat, the flat overhanging no more than
    PRINT_TEARDROP_MIN_D. What fails, if anything."""
    femur = build()
    g, s, loc = P.STS3215_GEOM, pitch_stack(P.STS3215_GEOM), femur.datums["tibia_servo"]

    def y(z):
        return _at(loc, 0, 0, z).Y
    floor = s.arm_in - P.FEMUR_CABLE_GROOVE
    lead_out = g.cable_exit[2] - P.BUS_PLUG[2] - P.BUS_LEAD_BEND_R - P.BUS_LEAD[1] / 2
    out = []
    if not floor < lead_out:
        out.append("the bent lead doesn't fit inside the groove's floor")
    if floor - s.arm_out < P.MIN_WALL:
        out.append("under MIN_WALL of arm outside the groove")
    if not P.BUS_CABLE_W > P.BUS_PLUG[0]:
        out.append("a plug can't lay in sideways")
    x_window = femur.datums["knee_cable"].X - P.BUS_PLUG_WINDOW[0] / 2
    x_wall = _at(loc, g.body[0] - g.shaft_from_end + P.SERVO_CLEAR + P.FEMUR_END_WALL_T / 2, 0, 0).X
    probes = []
    for x in (x_wall, 90.0, x_window - 0.5):
        probes += [Probe(f"groove at x {x:.1f}", Vector(x, y(floor + 0.2), 0), False),
                   Probe(f"open to the housing back at x {x:.1f}", Vector(x, y(s.back - 0.5), 0), False)]
    for x in (90.0, x_window - 0.5):                                     # the arm keeps its skin
        probes += [Probe(f"skin over the groove at x {x:.1f}", Vector(x, y(floor - 0.2), 0), True),
                   Probe(f"arm at x {x:.1f}", Vector(x, y(s.arm_out + 0.2), 0), True)]
    c = P.BUS_CABLE_W / 2
    for yy in (y(floor - 0.2), y(s.arm_out + 0.2)):                      # the far-end wall's slot, open to +y
        probes += [Probe(f"wall slot at y {yy:.1f}", Vector(x_wall, yy, 0), False),
                   Probe(f"wall slot open to +y at y {yy:.1f}", Vector(x_wall, yy, c - 0.2), False),
                   Probe(f"wall beside the slot at y {yy:.1f}", Vector(x_wall, yy, c + 0.2), True)]
    d, toward = P.FEMUR_GROOVE_CHAMFER, y(floor + 1.0) - y(floor)        # unit step from the floor toward the servo
    for x in (x_wall, 90.0):
        for k in (0.5, d - 0.5):
            at = y(floor) + toward * k
            probes += [Probe(f"chamfer at x {x:.1f}, {k}", Vector(x, at, -c - k + 0.2), False),
                       Probe(f"under the chamfer at x {x:.1f}, {k}", Vector(x, at, -c - k - 0.2), True)]
        probes += [Probe(f"ceiling at x {x:.1f}", Vector(x, y(s.back - 0.5), -c - d + 0.2), False),
                   Probe(f"over the ceiling at x {x:.1f}", Vector(x, y(s.back - 0.5), -c - d - 0.2), True)]
    if abs(y(s.back) - (y(floor) + toward * d)) > P.PRINT_TEARDROP_MIN_D:
        out.append("the groove's flat ceiling overhangs more than PRINT_TEARDROP_MIN_D")
    return out + probe_misses(femur, probes)


def axle_screw_overlap() -> float:
    """mm^3 the knee axle's M3 (M3_D, full length from its head seat) shares with the knee STS3215: under CLEAR_VOL."""
    femur = build()
    screw = Cylinder(P.M3_D / 2, femur.screws[0], align=(Align.CENTER, Align.CENTER, Align.MIN))
    servo = vendor_parts.load("sts3215").solid.moved(femur.datums["tibia_servo"])
    return hits(screw.moved(femur.datums["knee_axle"]), servo)


def knee_cavity_probes() -> list[Probe]:
    """Nothing spans between the knee plates under the knee servo (it slides in from +x, the tibia folds there)."""
    return [Probe(f"knee cavity open below at y {y:g}, z {z:.2f}", Vector(P.FEMUR_LEN, y, z), False)
            for y in (-15.0, 0.0, 10.0) for z in (-P.FEMUR_KNEE_UNDER - 1.0, -P.FEMUR_HALF_H + 0.25)]
