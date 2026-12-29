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
  hip cheeks (bridge wall at PITCH_CLEVIS_R, flanges, end wall at FEMUR_HIP_BOX_END); its cross
  walls are ring frames and each cheek has a window in its middle third (the leg redesign's Task 4).
  These windows take their y extents from the hip's pitch_stack, so they are provisional too:
  STS3250_GEOM is a placeholder seeded from the STS3215, every value unverified.
- Assembly (R19): a rider slides onto its holder at its seated axial position, its hub entering
  the holder plate through a slot (`hub_slot`) open toward where it comes from; the horn's
  centre screw goes in last through the rider's hub. The femur slides onto the bracket along
  HIP_INSERT_DIR; its hip hub has the centre_hole_d hole through it. The knee plate's slot opens
  downward (KNEE_INSERT_DIR: the tibia slides on from below).
- From there a U channel (top and bottom flanges, web on the -y face, ribs) runs to the knee. The
  leg redesign's Task 4 (spec s7.1): the web is a Warren truss (`web_diagonals`, its shear in
  cad.stiffness through `web_ga`), the ribs are rings, the bottom flange's long edges are rounded
  and the top's chamfered, and the knee box's lower front corner is rounded (`_windows`, the edge
  cutters). The lead rises across the web's first window, outside it, and passes through none.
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
- Crush ribs (the leg redesign's Task 7, spec s7.1, R48; cad.parts.crush_rib, the arm-grip G1 form): the knee STS3215
  is gripped by ribs on the top flange's underside at KNEE_RIB_X (`knee_ribs`; the belly plate's opposed ribs stand on
  its top, cad.parts.belly_plate), fused on after every cut (`build`), so its housing counts in the femur's torsion
  (`housing_zone`, cad.stiffness). Each runs along x, its lead-in at its +x end, where the servo enters. The belly
  plate's ear is held along x by four more on the arm's rebate's end faces (`belly_ribs`), fused on with them.
  Deliberate MIN_WALL exception (R48, as R15/R16): a rib is CRUSH_RIB_W across its root, crushed by design. None at
  the output end: the back gap there holds the idler horn, the axle boss, the nut channel and the plug. None on the
  arm side either, a deviation from the spec's y ribs (KNEE_ARM_RIB_X): the far-end case-screw pads already hold the
  housing's back, and a rib on the arm's face would print lying down, over PRINT_OVERHANG_DEG. The fits and
  cad.stiffness's sections take the femur without its ribs (`without_ribs`; the sections with the belly plate fused
  on, `link_solid`): they carry nothing.
- The belly plate (the leg redesign's Task 10, spec s7.1, R48's locating floor; cad.parts.belly_plate): a 3 mm plate
  under the knee servo closes the knee box. It goes on last (servo, plug and lead, tibia, then the plate), lip first,
  and swings up into its seat (`belly_seat`, the user's choice (a) as ruled):
  - a BELLY_GROOVE_D groove along the plate wall's inner face, from the far-end wall to BELLY_GROOVE_END_X, stopped at
    both ends so the plate's lip locks it along x, line to line (no play in x). Its lower face is the 45 deg hinge
    line, so upside down it prints within PRINT_OVERHANG_DEG and its top flat faces up. Past the plate-side lower
    case-screw pad at both its ends (the keys, BellySeat.low) it rises to the plate's top, so the plate's whole edge
    runs in it there and bears on its stops;
  - the plate-side lower case-screw pad trimmed to the plate's top;
  - a rebate in the arm's underside, up to the plate's top, open below and to +y, which the plate's ear fills; the arm
    stands at both its ends, and its crush ribs (`belly_ribs`) close the ear's ends on them, so the ear locks the
    plate along x too;
  - one M3 heat-set insert (HEAT_SET_INSERT_*, `insert_probes`) up from the rebate's ceiling, midway between the
    arm-side lower case-screw counterbore and the plug window, MIN_WALL under the knee lead groove's ceiling, in a boss
    on the arm's servo-side face (BellySeat.boss_y, inside the housing's back gap; its print-down end at
    PRINT_OVERHANG_DEG), so a skin of BellySeat.skin (the link's walls, 2.1 mm) stands round the insert's outside
    (HEAT_SET_INSERT_OD) in y on both sides, and 3.5 mm to the counterbore and to the plug window in x.
  Named thin-wall exceptions (the user's ruling): the rebate's +x end leaves 2.3 mm of arm before the plug window (its
  lower part joined to the bar closing the window below, FEMUR_PLUG_BAR_T, bar A); the pad trim leaves 1.55 mm under
  the plate-side case screw's through-hole; the groove's top comes 1.2 mm (diagonally) off that screw's counterbore;
  the groove's +x stop is 1.5 mm of wall before the hub slot. cad.stiffness's sections
  take the plate fused on over the groove's span (`link_solid`): past it, at the neck, nothing anchors the plate.

Print pose (R14): on the flat top face (z = +17), without supports. Horizontal holes of
PRINT_TEARDROP_MIN_D and up get a teardrop roof toward -z (up in the print), bridged flat at
their radius; the round ends of the hip cheeks and the knee box meet the bed through
PRINT_OVERHANG_DEG fills. The horn hub, standing 3.15 mm off its cheek, is the one short
overhang left. The knee plate's hub slot opens upward in the print. Every window in a standing
wall closes toward print-up; the bottom flange's inner face bridges no more than PRINT_BRIDGE_MAX
(rib to rib, the ribs running on through the web where a window would undercut them).
"""
from __future__ import annotations

import dataclasses
import functools
import math
from typing import NamedTuple

from build123d import (Align, Axis, Box, Circle, Cylinder, Location, Part, Plane, Polygon, Rectangle, Solid, Vector,
                       Wire, extrude, fillet)

from cad import params as P
from cad import vendor_parts
from cad.fasteners import NutSlot, bearing_seat, clearance_hole, counterbore, nut_slot, screw_length
from cad.part import BuiltPart, Probe, probe_misses, ring
from cad.outline import area as _area, centroid as _centroid, clip as _clip, inset as _inset, unit as _unit, window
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


def _zcyl(r: float, z0: float, z1: float, x: float = 0.0, y: float = 0.0) -> Part:
    """Cylinder along z between z0 and z1 (either order) through (x, y)."""
    lo, hi = sorted((z0, z1))
    c = Cylinder(r, hi - lo, align=(Align.CENTER, Align.CENTER, Align.MIN))
    return Part(c.moved(Location((x, y, lo))).wrapped)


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


def _hip_span() -> tuple[tuple[float, float], tuple[float, float]]:
    """y of the hip clevis, each pair low to high: its outer faces (the cheeks' outsides) and its inner faces."""
    s, zh = pitch_stack(P.STS3250_GEOM), _y_dir(P.FEMUR_SERVO_Z_DIR)
    y0h = -s.mid * zh
    return (tuple(sorted((y0h + s.idler_cheek_out * zh, y0h + s.horn_cheek_out * zh))),
            tuple(sorted((y0h + s.idler_cheek_in * zh, y0h + s.horn_cheek_in * zh))))


def underside_z(x: float) -> float:
    """z of the beam's underside at x: -FEMUR_HALF_H to the hip box's end, rising from there to -FEMUR_KNEE_UNDER at
    the far-end wall's servo-side face."""
    x_in, _ = _far_wall()
    slope = (P.FEMUR_HALF_H - P.FEMUR_KNEE_UNDER) / (x_in - P.FEMUR_HIP_BOX_END)
    return -P.FEMUR_HALF_H + max(0.0, x - P.FEMUR_HIP_BOX_END) * slope


# --- the leg redesign's Task 4 (spec s7.1): the truss web, ring ribs and hip-box frames, the edges ---

def _pointed(h0: float, h1: float, z0: float, z1: float) -> list[tuple[float, float]]:
    """Outline, in a standing wall's own (h, z), of the rectangle h0 .. h1 by z0 .. z1 (z the femur's) closing toward
    print-up (-z) at PRINT_OVERHANG_DEG from vertical to a point mid-way across at z0: a window that prints without
    supports. Where the rectangle's sides would be left too short to take their fillets, the point rises until the
    window is a triangle."""
    oh = math.radians(P.PRINT_OVERHANG_DEG)
    hc, k = (h0 + h1) / 2, math.tan(oh)
    if (z1 - z0) - (h1 - h0) / 2 / k < P.FEMUR_WINDOW_FILLET * (1 + math.tan(oh / 2)):
        z0 = max(z0, z1 - (h1 - h0) / 2 / k)
    rect = [(h0, z0), (h1, z0), (h1, z1), (h0, z1)]
    return _clip(_clip(rect, (1.0, -k), hc - k * z0), (-1.0, -k), -hc - k * z0)


def web_diagonals() -> list[tuple[tuple[float, float], tuple[float, float]]]:
    """(x, z) end points of each truss diagonal's centreline, on the flanges' inner faces: between neighbouring nodes
    (FEMUR_WEB_NODES_TOP, FEMUR_WEB_NODES_BOTTOM), which alternate flange to flange (a Warren truss)."""
    top = [(x, P.FEMUR_HALF_H - P.MIN_WALL, True) for x in P.FEMUR_WEB_NODES_TOP]
    bottom = [(x, underside_z(x) + P.MIN_WALL, False) for x in P.FEMUR_WEB_NODES_BOTTOM]
    nodes = sorted(top + bottom)
    if any(a[2] == b[2] for a, b in zip(nodes, nodes[1:])):
        raise ValueError("the web's nodes must alternate between the flanges")
    return [((a[0], a[1]), (b[0], b[1])) for a, b in zip(nodes, nodes[1:])]


def _web_windows() -> list[list[tuple[float, float]]]:
    """(x, z) outlines of the truss web's windows (sharp; `_window` rounds them): the web between the flanges' inner
    faces, from the hip box's end wall to the far-end wall, less each diagonal (FEMUR_WEB_DIAG_W wide). A rib runs on
    through the web where a window would run along the bottom flange under it, so the flange's inner face (a bridge in
    the print pose) still spans rib to rib."""
    T, w = P.MIN_WALL, P.FEMUR_WEB_DIAG_W / 2
    x0, x1, top = P.FEMUR_HIP_BOX_END, _far_wall()[1], P.FEMUR_HALF_H - T
    windows = [[(x0, top), (x0, underside_z(x0) + T), (x1, underside_z(x1) + T), (x1, top)]]
    for (xa, za), (xb, zb) in web_diagonals():
        n = _unit(abs(zb - za), -(zb - za) * (xb - xa) / abs(zb - za))       # square to the diagonal, toward +x
        k = n[0] * xa + n[1] * za
        windows = [part for win in windows
                   for part in (_clip(win, n, k - w), _clip(win, (-n[0], -n[1]), -k - w)) if len(part) >= 3]
    for x in P.FEMUR_RIBS:
        under = Polygon((x, underside_z(x)), (x + T, underside_z(x + T)), (x + T, underside_z(x + T) + T + _EPS),
                        (x, underside_z(x) + T + _EPS), align=None)       # the flange's inner face under the rib
        out = []
        for win in windows:
            if (window(win, P.FEMUR_WINDOW_FILLET, _UP) & under).area > 0:
                out += [q for q in (_clip(win, (1.0, 0.0), x), _clip(win, (-1.0, 0.0), -x - T)) if len(q) >= 3]
            else:
                out.append(win)
        windows = out
    return windows


def _hip_side_window() -> list[tuple[float, float]]:
    """(x, z) outline of each hip cheek's window: its middle third of height, from MIN_WALL off the hub (PITCH_HUB_D,
    the largest boss round the hip axis) to FEMUR_SIDE_WINDOW_GAP short of the bridge wall's hollow face (ending on it,
    the cheek past the window met the wall on a line: the final review's knife edge). The cheeks it is cut through sit
    where `_hip_span` (pitch_stack(STS3250_GEOM)) puts them: STS3250_GEOM is a placeholder seeded from the STS3215,
    every value unverified."""
    H = P.FEMUR_HALF_H
    return _pointed(P.PITCH_HUB_D / 2 + P.MIN_WALL, P.PITCH_CLEVIS_R + P.FEMUR_BRIDGE_T - P.FEMUR_SIDE_WINDOW_GAP,
                    -H / 3, H / 3)


class _Window(NamedTuple):
    """A window and where it is cut: its sharp outline in its wall's own (h, z) (`_window` rounds it), the axis its
    wall is square to ("x": h is y; "y": h is x), the cut's extent along that axis and the wall's mid-plane."""
    pts: list[tuple[float, float]]
    axis: str
    span: tuple[float, float]
    mid: float


def _windows() -> dict[str, list[_Window]]:
    """The femur's windows (spec s7.1), keyed as window_points:
    - "web": the truss web's (`_web_windows`), through the -y web;
    - "ribs": each FEMUR_RIBS rib a ring, a FEMUR_FRAME_W frame round a window pointed toward print-up;
    - "hip_walls": the hip box's bridge wall and end wall ring frames, FEMUR_FRAME_W round the same window (on the -y
      side it stops at the web's inner face, which runs on from the end wall);
    - "hip_sides": a window through each hip cheek (`_hip_side_window`); over the bridge wall it is a pocket in the
      wall's frame.
    The hip entries take their y extents from `_hip_span` (pitch_stack(STS3250_GEOM)): STS3250_GEOM is a placeholder
    seeded from the STS3215, every value unverified.
    Every window in a wall standing in the print pose closes toward print-up (`_pointed`)."""
    T, F, H = P.MIN_WALL, P.FEMUR_FRAME_W, P.FEMUR_HALF_H
    y_lo, y_hi = _beam_faces()
    (hip_lo, hip_hi), (in_lo, in_hi) = _hip_span()
    bridge, end = P.PITCH_CLEVIS_R, P.FEMUR_HIP_BOX_END
    ribs = [_Window(_pointed(y_lo + T + F, y_hi - F, underside_z(x + T) + T + F, H - T - F), "x",
                    (x - _EPS, x + T + _EPS), x + T / 2) for x in P.FEMUR_RIBS]
    frame = _pointed(max(in_lo + F, y_lo + T), in_hi - F, -H + T + F, H - T - F)
    side = _hip_side_window()
    return {
        "web": [_Window(w, "y", (y_lo - _OVER, y_lo + T + _EPS), y_lo + T / 2) for w in _web_windows()],
        "ribs": ribs,
        "hip_walls": [_Window(frame, "x", (bridge - _OVER, bridge + P.FEMUR_BRIDGE_T + _EPS),
                              bridge + P.FEMUR_BRIDGE_T / 2),
                      _Window(frame, "x", (end - T - _EPS, end + _OVER), end - T / 2)],
        "hip_sides": [_Window(side, "y", (hip_lo - _OVER, in_lo), (hip_lo + in_lo) / 2),
                      _Window(side, "y", (in_hi, hip_hi + _OVER), (in_hi + hip_hi) / 2)],
    }


def _window_cutter(w: _Window) -> Part:
    lo, hi = sorted(w.span)
    if w.axis == "y":                    # local (x, z): the plane's y_dir is femur +z
        plane, d = Plane(origin=(0, hi, 0), x_dir=(1, 0, 0), z_dir=(0, -1, 0)), (0, -1, 0)
    else:                                # local (y, z)
        plane, d = Plane(origin=(lo, 0, 0), x_dir=(0, 1, 0), z_dir=(1, 0, 0)), (1, 0, 0)
    face = window(w.pts, P.FEMUR_WINDOW_FILLET, _UP).moved(Location(plane))
    return Part(extrude(face, amount=hi - lo, dir=d).wrapped)


def window_points() -> dict[str, list[Vector]]:
    """A point inside each window (`_windows`), on its wall's mid-plane: keyed "web", "ribs", "hip_walls" (the bridge
    wall and the hip box's end wall) and "hip_sides"."""
    out = {}
    for key, group in _windows().items():
        out[key] = []
        for w in group:
            h, z = _centroid(w.pts)
            out[key].append(Vector(h, w.mid, z) if w.axis == "y" else Vector(w.mid, h, z))
    return out


def web_ga() -> tuple[float, float, float]:
    """(x0, x1, GA): the truss web's span, from the hip box's end to the far-end wall's outer face, and its shear
    stiffness, N: LEG_E x FEMUR_WEB_DIAG_W x MIN_WALL x sin^2 a cos a, a = FEMUR_WEB_DIAG_DEG (one face, spec s9).
    cad.stiffness.link_tables puts it on the femur's rows inside the span."""
    a = math.radians(P.FEMUR_WEB_DIAG_DEG)
    ga = P.LEG_E * P.FEMUR_WEB_DIAG_W * P.MIN_WALL * math.sin(a) ** 2 * math.cos(a)
    return P.FEMUR_HIP_BOX_END, _far_wall()[1], ga


def _edge_rounds() -> Part:
    """Cutters rounding the bottom flange's long edges by FEMUR_EDGE_R (print-top, so any curve prints), from the hip
    box's end to the far-end wall's servo-side face, along the underside's slope. Past that the knee box's walls carry
    the case-screw counterbores, MIN_WALL off its underside."""
    r, x0, (x1, _) = P.FEMUR_EDGE_R, P.FEMUR_HIP_BOX_END, _far_wall()
    z0, run = underside_z(x0), Vector(x1 - x0, 0, underside_z(x1) - underside_z(x0))
    d = run.normalized()
    # square to the edge, so the round is a true cylinder (its sections square to the femur are ellipses, which
    # cad.stiffness's skin offset takes; a sheared one's are splines, which it doesn't); local (y, up from the underside)
    plane = Plane(origin=tuple(Vector(x0, 0, z0) - d * _OVER), x_dir=(0, 1, 0), z_dir=tuple(d))
    cut = None
    for y, out in zip(_beam_faces(), (-1.0, 1.0)):
        corner = Rectangle(r + _OVER, r + _OVER, align=(Align.MIN, Align.MIN))
        corner = corner.moved(Location((min(y - out * r, y + out * _OVER), -_OVER, 0)))
        face = (corner - Circle(r).moved(Location((y - out * r, r, 0)))).moved(Location(plane))
        c = extrude(face, amount=run.length + 2 * _OVER, dir=tuple(d))
        cut = c if cut is None else cut + c
    y_lo, y_hi = _beam_faces()
    span = _box(x0, x1, y_lo - 2 * _OVER, y_hi + 2 * _OVER, z0 - 2 * _OVER, z0 + 2 * r)
    return Part((cut & span).wrapped)


def _bed_chamfer() -> Part:
    """Cutter for a FEMUR_BED_CHAMFER 45 deg chamfer on the flat top's outer edges (the bed side: the first layer
    doesn't flare): the top face's outline tapered in by it. The outline runs out past the round ends' bed fills,
    which already meet the bed at PRINT_OVERHANG_DEG.
    It leaves the neck whole (FEMUR_NECK_X, x 104 to 114), which the leg redesign's Task 10's belly plate can't anchor
    (BELLY_GROOVE_END_X): run on over it, the chamfer takes the top plate's outer corners, the neck's farthest fibres,
    and tips its LC3 row (sigma_eq at s 110.25, the walk stance, 31.38 MPa against the 31.33 allowable; 31.22 without
    it)."""
    c, H, L, R = P.FEMUR_BED_CHAMFER, P.FEMUR_HALF_H, P.FEMUR_LEN, P.PITCH_CLEVIS_R
    end, (y_lo, y_hi) = P.FEMUR_HIP_BOX_END, _beam_faces()
    (hip_lo, hip_hi), (in_lo, in_hi) = _hip_span()
    (_, _), (fs, _) = _overhang(H)
    xa, xb = -fs - 2 * c, L + fs + 2 * c                  # the bed fills' edges, run out clear of the taper
    outline = [(xa, hip_lo), (end, hip_lo), (end, y_lo), (xb, y_lo), (xb, y_hi), (end, y_hi), (end, hip_hi),
               (xa, hip_hi), (xa, in_hi), (R, in_hi), (R, in_lo), (xa, in_lo)]
    outline = outline if _area(outline) > 0 else outline[::-1]
    # ruled from the outline to its mitred inset, so the inside corners are planes too (a draft's are cones, whose
    # hyperbolic sections cad.stiffness's skin offset can't take)
    rings = [Wire.make_polygon([Vector(x, y, z) for x, y in pts], close=True)
             for pts, z in ((outline, H - c), (_inset(outline, c), H))]
    top = Solid.make_loft(rings, ruled=True)
    slab = _box(xa - _OVER, xb + _OVER, hip_lo - _OVER, hip_hi + _OVER, H - c, H + _OVER)
    n0, n1 = P.FEMUR_NECK_X
    neck = _box(n0, n1, hip_lo - 2 * _OVER, hip_hi + 2 * _OVER, H - c - _OVER, H + 2 * _OVER)
    return Part((slab - top - neck).wrapped)


def _knee_corner() -> Part:
    """Cutter for the knee box's lower front corner, side view: the underside (z -FEMUR_KNEE_UNDER) runs on into a
    FEMUR_KNEE_CORNER_R round, tangent to the round end (FEMUR_HALF_H about the knee axis), which today dips under the
    underside on the arm from x 113.0. Print-top, so any curve prints; nothing of the knee box's insides changes. It
    starts past the neck (FEMUR_NECK_X), so the dip's first mm (at most 0.4 mm under the underside) stays: the leg
    redesign's Task 10's belly plate isn't anchored there."""
    r, H, L, zu = P.FEMUR_KNEE_CORNER_R, P.FEMUR_HALF_H, P.FEMUR_LEN, -P.FEMUR_KNEE_UNDER
    zc = zu + r
    if not 0.0 < r < P.FEMUR_KNEE_UNDER:
        raise ValueError(f"FEMUR_KNEE_CORNER_R {r} must meet the round end below the knee axis")
    xc = L + math.sqrt((H - r) ** 2 - zc ** 2)            # the round's centre: on the underside's normal, inside H
    a, reach = math.atan2(zc, xc - L), 2 * H               # its tangent with the round end, seen from the knee axis
    dip = max(L - math.sqrt(H ** 2 - zu ** 2) - _OVER, P.FEMUR_NECK_X[1])   # the round end dips under from 113.0
    ray = lambda t: (xc + reach * math.cos(t), zc + reach * math.sin(t))          # noqa: E731
    pts = [(dip, zu), (dip, -H - _OVER), ray(-math.pi / 2), ray((a - math.pi / 2) / 2), ray(a), (xc, zc), (xc, zu)]
    y_lo, y_hi = _beam_faces()
    return _xz_prism(pts, y_lo - _OVER, y_hi + _OVER) - _ycyl(r, y_lo - 2 * _OVER, y_hi + 2 * _OVER, x=xc, z=zc)


def torsion_couples() -> list[torsion.Couple]:
    """Where the femur carries torsion as a plate couple (spec s5, s9): two plates fixed between stiff boxes, bending
    in their own planes. Each couple's J replaces the cut sections' between its s0 and s1 (cad.stiffness.link_tables).
    - The hip clevis, s 0 to PITCH_CLEVIS_R: the horn and idler cheeks, PITCH_CHEEK_T and PITCH_IDLER_CHEEK_T thick by
      2 x FEMUR_HALF_H tall less their windows' height in the middle third (the leg redesign's Task 4: taken over the
      whole span, on the safe side), h their centres apart in the hip's pitch stack; free at the axis end (a
      cantilever).
    - The beam, FEMUR_HIP_BOX_END to the knee box's far-end wall (its outer face): the top and bottom flanges, MIN_WALL
      thick by the beam's width, h their centres apart at mid-span, between the hip box and the knee box (the truss
      web's windows leave the flanges whole).
    Each couple's plates carry the torque T as in-plane shear, T / h each, its peak 1.5 T / (h A) on a plate's section
    A (a rectangle's; the thinner cheek's, less its window): its tau per N.mm, which replaces the cut sections' (the
    final review). Not counted: the plates' in-plane bending under that shear, about 1.0 MPa at the clevis's root and
    1.6 at the beam's ends at LC3's 2606 N.mm by hand, against rows (s 0 to 80.5) that read under 3 MPa of 28.7."""
    from cad import torsion          # not at the top: cad.torsion imports cad.stiffness, which imports this module
    sh, tall, t = pitch_stack(P.STS3250_GEOM), 2 * P.FEMUR_HALF_H, P.MIN_WALL
    h_cheeks = abs(sh.horn_cheek_in + sh.horn_cheek_out - sh.idler_cheek_in - sh.idler_cheek_out) / 2
    zs = [z for _, z in _hip_side_window()]
    plate = tall ** 3 - (max(zs) - min(zs)) ** 3                          # the cheek less its window, x 12 / thickness
    clevis = torsion.couple_j(P.PITCH_CLEVIS_R, h_cheeks, P.PITCH_CHEEK_T * plate / 12,
                              P.PITCH_IDLER_CHEEK_T * plate / 12, cantilever=True)
    cheek_a = min(P.PITCH_CHEEK_T, P.PITCH_IDLER_CHEEK_T) * (tall - (max(zs) - min(zs)))
    x0, (_, x1) = P.FEMUR_HIP_BOX_END, _far_wall()
    y_lo, y_hi = _beam_faces()
    flange = t * (y_hi - y_lo) ** 3 / 12
    h_flanges = (P.FEMUR_HALF_H - t / 2) - (underside_z((x0 + x1) / 2) + t / 2)
    return [torsion.Couple(0.0, P.PITCH_CLEVIS_R, clevis, 1.5 / (h_cheeks * cheek_a)),
            torsion.Couple(x0, x1, torsion.couple_j(x1 - x0, h_flanges, flange, flange),
                           1.5 / (h_flanges * t * (y_hi - y_lo)))]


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


def knee_ribs() -> list[crush_rib.Rib]:
    """The knee STS3215's crush ribs (spec s7.1, R48; cad.parts.crush_rib) on the top flange's underside, one at each
    KNEE_RIB_X (its centre), KNEE_RIB_L long, on the housing's mid-height (servo z -body[2] / 2), its lead-in at its
    +x end, where the servo enters. Each plane lies SERVO_CLEAR off the housing's face as the STS3215 STEP measures it
    (ARM_PAN_HOUSING[1]), 0.05 into the flange (sized from the datasheet's body[1]), so each crushes FIT_CRUSH. None
    on the arm side (KNEE_ARM_RIB_X, its comment)."""
    from cad.parts import crush_rib        # not at the top: cad.parts.crush_rib imports this module
    if P.KNEE_ARM_RIB_X:
        raise ValueError("KNEE_ARM_RIB_X: a y rib on the arm's face would print lying down, over PRINT_OVERHANG_DEG")
    gk, zk = P.STS3215_GEOM, _y_dir(P.KNEE_SERVO_Z_DIR)
    y0k = -pitch_stack(gk).mid * zk                                      # the knee servo frame's origin, as in _bare
    y, z = y0k - gk.body[2] / 2 * zk, P.ARM_PAN_HOUSING[1] + P.SERVO_CLEAR
    return [crush_rib.Rib(f"femur top x {x:g}", Plane(origin=(x + P.KNEE_RIB_L / 2, y, z), x_dir=(-1, 0, 0),
                                                        z_dir=(0, 0, -1)), P.KNEE_RIB_L)
            for x in P.KNEE_RIB_X]


def belly_ribs() -> list[crush_rib.Rib]:
    """The belly plate's ear's crush ribs (the leg redesign's Task 10, cad.parts.crush_rib's G1 form): two on each of
    the arm's rebate's end faces (`belly_seat`), at the arm's quarter widths, bearing on the ear's ends, which stand
    FIT_SLIP / 2 off them (Rib.gap), so each crushes BELLY_EAR_CRUSH (Rib.crush: half of FIT_CRUSH, for the rebate's +x
    stop, which takes their standing preload) and the ear is held along x without play. Each runs up the rebate's
    height from the arm's underside, its lead-in there, where the ear swings up in. Upside down in the femur's print
    they stand upright."""
    from cad.parts import crush_rib        # not at the top: cad.parts.crush_rib imports this module
    seat = belly_seat()
    q = (seat.out_y - seat.arm_y) / 4
    return [crush_rib.Rib(f"rebate x {x:g}, y {y:g}", Plane(origin=(x, y, seat.z_under), x_dir=(0, 0, 1),
                                                            z_dir=(toward, 0, 0)),
                          seat.z_top - seat.z_under, gap=P.FIT_SLIP / 2, crush=P.BELLY_EAR_CRUSH)
            for x, toward in ((seat.rebate[0], 1.0), (seat.rebate[1], -1.0)) for y in (seat.arm_y + q, seat.out_y - q)]


def housing_zone() -> tuple[float, float]:
    """x where the knee servo's housing, gripped by its crush ribs, counts in the femur's torsion
    (cad.stiffness.link_tables(housing=True)): from the far-end wall's servo-side face to the knee axis."""
    return _far_wall()[0], P.FEMUR_LEN


class BellySeat(NamedTuple):
    """Where the belly plate (cad.parts.belly_plate) seats in the knee box, femur frame (mm): the femur's side of each
    fit, which the plate opens by FIT_SLIP / 2 a side."""
    x0: float                    # the far-end wall's servo-side face: the plate's -x end, the groove's -x stop
    x1: float                    # BELLY_GROOVE_END_X, the groove's +x stop: x0..x1 is where the plate is anchored
    wall_y: float                # the plate wall's inner face (the hinge side)
    arm_y: float                 # the arm's servo-side face
    out_y: float                 # the arm's outer face
    pad: tuple[float, float]     # the arm-side lower case-screw pad's servo-side face (y) and its +x end: the plate is
                                 # notched round it, the rebate cuts its end
    z_under: float               # the knee box's underside
    z_top: float                 # the plate's top: the rebate's ceiling; the plate-side pad is trimmed to it
    hinge: float                 # the hinge line, y + z = hinge: the groove's lower face, the lip's, the plate's
                                 # chamfer
    groove_floor: float          # y of the groove's floor, BELLY_GROOVE_D into the plate wall
    groove_top: float            # z of its top beside the plate-side lower case-screw pad (`low`): the lip's
                                 # (BELLY_LIP_TOP) and BELLY_LIP_PLAY
    low: tuple[float, float]     # x of that pad (MIN_WALL round its counterbore): the groove stays low beside it
    key_top: float               # z of the groove's top past the pad, at both its ends: the plate's top and
                                 # BELLY_LIP_PLAY, so the plate's whole edge runs in it there (its keys)
    rebate: tuple[float, float]  # x of the arm's rebate the ear fills: the insert's x +- BELLY_EAR_HALF
    stops: tuple[float, float]   # x where the walls past the +x stops end: the hub slot's -x edge (past the groove's
                                 # stop) and the plug window's (past the rebate's)
    insert: tuple[float, float]  # (x, y) of the heat-set insert's axis
    boss_y: float                # y of the boss's servo-side face on the arm round the insert
    skin: float                  # the arm's skin round the insert's outside (HEAT_SET_INSERT_OD), each side


@functools.cache
def belly_seat() -> BellySeat:
    """The belly plate's seat (the leg redesign's Task 10, the user's choice (a) as ruled). The plate's top is
    BELLY_PLATE_T over its outer face (BELLY_PLATE_Z). The hinge line runs through the plate's -y edge (FIT_SLIP / 2 off
    the wall) chamfered FEMUR_BED_CHAMFER, on into the groove's mouth: there it meets the wall's face above the
    underside, so the wall's ledge holds the lip. The groove stays low (BELLY_LIP_TOP) beside the plate-side lower
    case-screw pad, under the screw's counterbore; past the pad, at both ends, it rises to the plate's top, so the
    plate's whole edge runs in it there and bears on its stops (the keys). The insert sits midway between the arm-side
    lower case-screw counterbore and the plug window, the link's skin (PRINT_SETTINGS["link"]'s walls x PRINT_LINE_W)
    of arm outside its outside diameter (HEAT_SET_INSERT_OD) on the arm's outer face, and as much inside it on a boss
    off the arm's servo-side face; the rebate BELLY_EAR_HALF either side of it."""
    gk = P.STS3215_GEOM
    sk, zk = pitch_stack(gk), _y_dir(P.KNEE_SERVO_Z_DIR)
    y0k = -sk.mid * zk                                                   # the knee servo frame's origin, as in _bare
    knee = _frame((P.FEMUR_LEN, y0k, 0), P.KNEE_SERVO_Z_DIR, P.KNEE_SERVO_X_DIR)
    wall_y, arm_y, out_y = (y0k + s * zk for s in (0.0, sk.arm_in, sk.arm_out))
    if not wall_y < arm_y < out_y:
        raise ValueError("the belly plate's seat is laid out for the knee plate on -y and the arm on +y")
    def lower(top: bool) -> tuple[Vector, float]:                       # a face's lower case screw, its servo z
        (h,) = [h for h in case_screw_holes(gk) if (h[2] > -gk.body[2] / 2) == top and _at(knee, *h).Z < 0]
        return _at(knee, *h), h[2]
    (p, z_s), (q, _) = lower(False), lower(True)                         # the arm-side one, the plate-side one
    r_pad = P.SERVO_SCREW_CBORE_D / 2 + P.MIN_WALL                       # its pad round it, as in _bare
    x_window = P.FEMUR_LEN - gk.cable_exit[0] - P.BUS_PLUG_WINDOW[0] / 2
    x_ins = (p.X + P.SERVO_SCREW_CBORE_D / 2 + x_window) / 2
    skin = P.PRINT_SETTINGS["link"][0] * P.PRINT_LINE_W
    y_ins = out_y - P.HEAT_SET_INSERT_OD / 2 - skin
    z_top, c = P.BELLY_PLATE_Z + P.BELLY_PLATE_T, P.FIT_SLIP / 2
    seat = BellySeat(
        x0=_far_wall()[0], x1=P.BELLY_GROOVE_END_X, wall_y=wall_y, arm_y=arm_y, out_y=out_y,
        pad=(y0k + z_s * zk, p.X + r_pad), z_under=-P.FEMUR_KNEE_UNDER, z_top=z_top,
        hinge=wall_y + c + P.BELLY_PLATE_Z + P.FEMUR_BED_CHAMFER, groove_floor=wall_y - P.BELLY_GROOVE_D,
        groove_top=P.BELLY_PLATE_Z + P.BELLY_LIP_TOP + P.BELLY_LIP_PLAY, low=(q.X - r_pad, q.X + r_pad),
        key_top=z_top + P.BELLY_LIP_PLAY, rebate=(x_ins - P.BELLY_EAR_HALF, x_ins + P.BELLY_EAR_HALF),
        stops=(P.FEMUR_LEN - sk.plate_hole_d / 2, x_window), insert=(x_ins, y_ins),
        boss_y=y_ins - P.HEAT_SET_INSERT_OD / 2 - skin, skin=skin)
    if not seat.z_under < seat.hinge - wall_y < seat.groove_top < z_top:
        raise ValueError("the hinge groove must open above the knee box's underside and below the plate's top")
    if not seat.x0 < seat.low[0] < seat.low[1] < seat.x1 < seat.stops[0]:
        raise ValueError("the groove's keys must stand at both its ends, past the plate-side lower case-screw pad")
    if not (seat.rebate[0] < seat.pad[1] and seat.rebate[1] < x_window):
        raise ValueError("the rebate must cut the arm-side pad's end and stop short of the plug window")
    if not seat.pad[0] < seat.boss_y < arm_y:
        raise ValueError("the insert's boss must stand off the arm's servo-side face, inside the housing's back gap")
    return seat


def link_solid(span: tuple[float, float] | None = None) -> Part:
    """The femur link's printed parts as cad.stiffness's sections cut them (the leg redesign's Task 10): the femur
    without its crush ribs (`without_ribs`) fused with the belly plate seated with its fits closed, over the span where
    it is anchored to the walls only (cad.parts.belly_plate.anchored_solid), or over `span` (x0, x1) instead (a
    sensitivity: cad.stiffness.lc2_lateral). Cached on `span` (`link_solid()` and `link_solid(None)` are one solid)."""
    return _link_solid(span)


@functools.cache
def _link_solid(span: tuple[float, float] | None) -> Part:
    from cad.parts import belly_plate        # not at the top: it imports this module
    return Part((without_ribs() + belly_plate.anchored_solid(span)).wrapped)


@functools.cache
def build() -> BuiltPart:
    """The femur: every cut made (`_bare`), then the knee servo's crush ribs (`knee_ribs`) and the belly plate ear's
    (`belly_ribs`) fused on."""
    from cad.parts import crush_rib
    bare = _bare()
    solid = bare.solid
    for r in knee_ribs() + belly_ribs():
        solid = solid + crush_rib.solid(r)
    return dataclasses.replace(bare, solid=Part(solid.wrapped))


def without_ribs() -> Part:
    """The femur's solid before its crush ribs are fused on: what its fits (`servo_fit_overlaps`, the belly plate's)
    and cad.stiffness's sections take (the ribs are crushed by design and carry nothing)."""
    return _bare().solid


@functools.cache
def _bare() -> BuiltPart:
    """The femur with every cut made, before its crush ribs are fused on (`build`)."""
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
    (hip_lo, hip_hi), (hip_in_lo, hip_in_hi) = _hip_span()               # hip rider span, cheek inner faces
    hip = _frame((0, y0h, 0), P.FEMUR_SERVO_Z_DIR, P.FEMUR_SERVO_X_DIR)  # STS3250 servo frame
    knee = _frame((L, y0k, 0), P.KNEE_SERVO_Z_DIR, P.KNEE_SERVO_X_DIR)   # tibia STS3215 servo frame

    # Knee box extents along x and z.
    x_far_in, x_far_out = _far_wall()                                    # far-end wall, servo side and outer face
    z_under, z_top_in = -P.FEMUR_KNEE_UNDER, gk.body[1] / 2 + P.SERVO_CLEAR
    z_bot = underside_z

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

    # hub slot in the plate, open downward for the tibia (R19; in print it opens upward). Past the
    # point where the round end's prong beside it would drop below MIN_WALL, the prong ends square.
    # Bus-plug window in the arm, its corners rounded at FEMUR_PLUG_WINDOW_R and closed below by a
    # FEMUR_PLUG_BAR_T bar (bar A: the neck), where the plug goes on with the servo seated; the lead
    # turns off it into a groove FEMUR_CABLE_GROOVE deep in the arm's servo-side face (R25: under
    # MIN_WALL of arm, away from the tibia's idler cheek), which runs open to the housing back, so
    # no sliver of the case-screw pads is left beside it, and on through the far-end wall. There it
    # is a slot open to the +y side (R28: the lead, plugs crimped on both ends, lays in from the
    # channel; the groove from the servo cavity, before the servo goes in)
    body -= hub_slot(sk, knee, P.KNEE_INSERT_DIR)
    r_slot = sk.plate_hole_d / 2
    t_end = math.sqrt(H ** 2 - (r_slot + T) ** 2)
    body -= _box(L + r_slot, L + H + _OVER, yk(-_EPS), yk(sk.plate_out + _OVER), -H - _OVER, -t_end)
    xc = L - gk.cable_exit[0]
    wx, wy = P.BUS_PLUG_WINDOW[0] / 2, P.BUS_PLUG_WINDOW[1] / 2
    window_box = _box(xc - wx, xc + wx, yk(sk.arm_in + _OVER), yk(sk.arm_out - _OVER), z_under + P.FEMUR_PLUG_BAR_T, wy)
    body -= fillet(window_box.edges().filter_by(Axis.Y), P.FEMUR_PLUG_WINDOW_R)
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

    # the belly plate's seat (the leg redesign's Task 10, `belly_seat`): the plate-side lower case-screw pad trimmed to
    # the plate's top; the hinge groove along the plate wall's inner face, stopped at both ends (the far-end wall, the
    # wall before the hub slot), its lower face the hinge line, low beside that pad and up to the plate's top past it
    # (the keys); the rebate in the arm's underside the plate's ear fills, open below and to +y, the arm left at both
    # its ends; the boss on the arm's servo-side face round the heat-set insert, its print-down end at
    # PRINT_OVERHANG_DEG, and the insert's hole up from the rebate's ceiling
    seat = belly_seat()
    body -= _box(seat.x0, L, seat.wall_y, 0.0, -H - _OVER, seat.z_top)
    z_mouth, z_floor = seat.hinge - seat.wall_y, seat.hinge - seat.groove_floor
    for top, xa, xb in ((seat.groove_top, seat.x0, seat.x1), (seat.key_top, seat.x0, seat.low[0]),
                        (seat.key_top, seat.low[1], seat.x1)):
        body -= _yz_prism([(seat.wall_y + _OVER, z_mouth), (seat.wall_y, z_mouth), (seat.groove_floor, z_floor),
                           (seat.groove_floor, top), (seat.wall_y + _OVER, top)], xa, xb)
    body -= _box(*seat.rebate, 0.0, y_hi + _OVER, -H - _OVER, seat.z_top)
    (x_ins, y_ins), reach = seat.insert, P.HEAT_SET_INSERT_OD / 2 + seat.skin
    z_end, rise = seat.z_top + P.HEAT_SET_INSERT_DEPTH, seat.arm_y - seat.boss_y
    body += _yz_prism([(seat.arm_y + _EPS, seat.z_top), (seat.boss_y, seat.z_top), (seat.boss_y, z_end),
                       (seat.arm_y, z_end + rise), (seat.arm_y + _EPS, z_end + rise)], x_ins - reach, x_ins + reach)
    body -= _zcyl(P.HEAT_SET_INSERT_D / 2, seat.z_top - _EPS, z_end, x_ins, y_ins)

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

    # --- channel: ribs, each from the low end of its footprint on the bottom flange (fused to it over its whole
    # thickness); the windows (`_windows`: the truss web, the ribs' rings, the hip box's frames and side windows);
    # zip-tie slot pairs, the clip points of the bus lead (R28: it passes no closed hole: tied along the top face,
    # it passes none of the windows) ---
    for x_r in P.FEMUR_RIBS:
        body += _box(x_r, x_r + T, y_lo + T - _EPS, y_hi, z_bot(x_r) + T - _EPS, H - T + _EPS)
    for w in (w for group in _windows().values() for w in group):
        body -= _window_cutter(w)
    for cut in tie_slot_cutters():
        body -= cut

    # --- the edges (spec s7.1): R FEMUR_EDGE_R on the bottom flange's long edges, a FEMUR_BED_CHAMFER on the flat
    # top's, FEMUR_KNEE_CORNER_R on the knee box's lower front corner ---
    body -= _edge_rounds()
    body -= _bed_chamfer()
    body -= _knee_corner()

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
        "belly_insert": _frame((x_ins, y_ins, seat.z_top), (0, 0, 1)),   # the insert's mouth, +z into its hole
    }
    return BuiltPart(
        name="femur", solid=solid, material=P.LEG_MATERIAL, print_class="link",
        print_location=print_location, datums=datums,
        screws=[screw_length(sk.axle_grip)], nuts=1, nut_pockets=[nut_loc], inserts=1,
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


def insert_probes() -> list[Probe]:
    """The belly plate's heat-set insert (the leg redesign's Task 10, `belly_seat`): its hole open on its axis, at its
    mouth and its end; the arm round its outside (HEAT_SET_INSERT_OD) at its mid-depth, the link's skin thick each way
    (seat.skin, under MIN_WALL: a named thin-wall exception), on the arm's outer face and on the boss off its
    servo-side face, and no more; MIN_WALL of arm over its end, under the knee lead groove's ceiling (the femur tests
    and cad.checks.run_all check them)."""
    seat = belly_seat()
    (x, y), r, end = seat.insert, P.HEAT_SET_INSERT_D / 2, seat.z_top + P.HEAT_SET_INSERT_DEPTH
    reach, z = P.HEAT_SET_INSERT_OD / 2 + seat.skin, (seat.z_top + seat.z_top + P.HEAT_SET_INSERT_L) / 2
    mid = _frame((x, y, z), (0, 0, 1))
    return ([Probe("insert hole", Vector(x, y, seat.z_top + _PROBE_FACE), False),
             Probe("insert hole's end", Vector(x, y, end - _PROBE_FACE), False)]
            + ring("insert skin", mid, reach - _PROBE_IN)
            + [Probe(f"insert skin's face at y {y + s * (reach + _PROBE_FACE):g}",
                     Vector(x, y + s * (reach + _PROBE_FACE), z), False) for s in (-1, 1)]
            + [Probe(f"MIN_WALL over the insert at y {y + dy:g}", Vector(x, y + dy, end + P.MIN_WALL - _PROBE_IN), True)
               for dy in (-r, 0.0, r)])


def wall_probes() -> list[Probe]:
    """Every MIN_WALL probe of the femur."""
    return counterbore_probes() + lip_probes() + insert_probes()


# --- fits and assembly checks (the femur tests and cad.checks.run_all call them) ---

def servo_fit_overlaps() -> list[tuple[str, float]]:
    """(servo, volume) for each servo overlapping the femur by more than COLLISION_VOL in its seat: the knee STS3215
    in its holder, and the STS3215 STEP (horn, centre screw) standing in for the STS3250 at the hip, whose hub and
    recess must clear it. The femur without its crush ribs (`without_ribs`): they stand into the housing by design,
    and `rib_problems` checks them."""
    femur, bare = build(), without_ribs()
    out = []
    for name, datum in (("knee sts3215", "tibia_servo"), ("hip sts3215 stand-in", "femur_servo")):
        v = hits(bare, vendor_parts.load("sts3215").solid.moved(femur.datums[datum]))
        if v > P.COLLISION_VOL:
            out.append((name, round(v, 3)))
    return out


def rib_problems() -> list[str]:
    """R48: the knee servo's crush ribs against its STEP, seated (cad.parts.crush_rib.crush_problems): each crushes
    as designed, and the femur less its ribs clears the servo. What fails, if anything."""
    from cad.parts import crush_rib
    femur = build()
    servo = vendor_parts.load("sts3215").solid.moved(femur.datums["tibia_servo"])
    return crush_rib.crush_problems(knee_ribs(), servo, femur.solid)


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
