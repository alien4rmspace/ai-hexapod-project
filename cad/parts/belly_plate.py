"""The belly plate (the leg redesign's Task 10, spec s7.1, R48's locating floor): a BELLY_PLATE_T PETG plate under the
knee STS3215 that closes the femur's knee box. Its outer face sits at BELLY_PLATE_Z, 0.4 below the box and inside the
flank strip the tibia keeps out of. It runs from the far-end wall to BELLY_PLATE_X[1], short of the knee axle's nut
channel, and covers only the cavity's width where the plate's hub slot is, so the tibia's hub path stays clear. Femur
frame (cad.parts.femur); one per leg, riding with the femur link (cad.leg).

Fixing (the user's choice (a), 2026-12-04, as ruled), into the femur's seat (femur.belly_seat):
- The hinge. Along its -y edge a lip (BELLY_LIP_TOP) sits in the BELLY_GROOVE_D groove along the plate wall's inner
  face. The groove is stopped at both ends, so the lip's ends lock the plate along x. The lip's lower face carries on
  the plate's bed chamfer at 45 deg (the hinge line), so both parts print it within PRINT_OVERHANG_DEG. The groove
  leaves BELLY_LIP_PLAY over the lip: the plate goes on lip first, tilted BELLY_SWING_DEG, and swings up into its seat
  about the groove's mouth (`swing_overlaps`).
- The ear. On its +y edge the plate fills the arm's rebate less FIT_SLIP, so the ear's ends bear on the rebate's ends
  along x. Its outer face is 0.4 below the arm, flush with the arm's outer face. One M3 (ISO 4762, `screw_length`)
  goes up through it into the femur's heat-set insert. Its head is counterbored BELLY_SCREW_CBORE into the ear and
  stands under the plate to z -17.
- Elsewhere the plate stands FIT_SLIP / 2 off the femur: its -x end off the far-end wall, its +y edge off the arm,
  notched round the arm-side case-screw pad.
Crush ribs on its top at KNEE_RIB_X (`ribs`, cad.parts.crush_rib's G1 form) oppose the top flange's (femur.knee_ribs):
the plate is the housing's floor. They stand up in print, so they aren't skewed.

Print pose: flat on its outer face, ribs up. Its outer face's edges get the femur's bed chamfer (FEMUR_BED_CHAMFER);
on the -y edge that chamfer is the hinge line. The ear's edges stay square, a deviation: they sit in the rebate or
flush with the arm's face, 0.4 below the arm, where the first layer's flare clears both, and its ends bear there in
full. The counterbore leaves 0.6 mm of ear round the head (a named thin-wall exception, not structural), which a
chamfer would break through.

Assembly (spec s7.1): servo, plug and lead, tibia, then the plate. Its screw is reached from below with the tibia on,
at some knee angle (`fixing_paths`).

cad.stiffness's femur sections take the plate seated with its fits closed, fused to the femur over the span where it
is anchored (`anchored_solid`, femur.link_solid): the far-end wall to BELLY_GROOVE_END_X. Past it, at the neck (to the
plug window's end), nothing anchors the plate, so the neck's margin is unchanged. `retention` (cad.checks' PLATE_ROW,
reported) sets the box's Bredt shear flow at LC3, along each edge over that span, against the ear's and the lip's end
bearing and the screw's clamp friction.
"""
from __future__ import annotations

import functools
from typing import NamedTuple

import numpy as np
from build123d import Align, Axis, Cylinder, Location, Part, Plane, Polygon, extrude

from cad import params as P
from cad import vendor_parts
from cad.fasteners import clearance_hole, counterbore
from cad.part import BuiltPart
from cad.parts import crush_rib
from cad.parts import femur as femur_mod
from cad.parts.femur import _OVER, _box, _frame, _xz_prism, _yz_prism
from cad.paths import hits

_FLOAT = 1e-6        # mm: float noise where a stocked length meets its need exactly (not a part dimension)
_STEPS = 5           # the swing check's steps over BELLY_SWING_DEG, and the slide's over the lip's depth (not a
                     # dimension)


def _slip(c: float) -> float:
    """The lip's room under the groove's top: BELLY_LIP_PLAY as built, none with the fits closed (c = 0)."""
    return P.BELLY_LIP_PLAY if c > 0 else 0.0


@functools.cache
def _plate(c: float) -> Part:
    """The plate without its ribs, c off the femur's seat on each side (FIT_SLIP / 2 as built; 0, seated with its fits
    closed, the lip filling the groove), its outer face's edges chamfered and its screw's counterbore and hole cut."""
    seat, ch = femur_mod.belly_seat(), P.FEMUR_BED_CHAMFER
    z0, z1 = P.BELLY_PLATE_Z, seat.z_top
    xa, xb = seat.x0 + c, P.BELLY_PLATE_X[1]
    ya, yb, yn, ye = seat.wall_y + c, seat.arm_y - c, seat.pad[0] - c, seat.out_y
    xe0, xe1 = seat.rebate[0] + c, seat.rebate[1] - c                     # the ear
    outline = [(xa, ya), (xb, ya), (xb, yb), (xe1, yb), (xe1, ye), (xe0, ye), (xe0, yn), (xa, yn)]
    plate = _xy_prism(outline, z0, z1)
    # the lip, its lower face on the hinge line, run on into the plate (the hinge's chamfer trims under it)
    yl, top = seat.groove_floor + c, seat.groove_top - _slip(c)
    h = seat.hinge
    plate += _yz_prism([(ya + _OVER, h - ya - _OVER), (yl, h - yl), (yl, top), (ya + _OVER, top)],
                       seat.x0 + c, seat.x1 - c)
    # the bed chamfer: the hinge line along the -y edge, FEMUR_BED_CHAMFER at 45 deg round the rest but the ear's
    lo = z0 - _OVER
    plate -= _yz_prism([(h - lo, lo), (yl - _OVER, h - yl + _OVER), (yl - _OVER, lo)], xa - _OVER, xb + _OVER)
    for x, out in ((xa, -1.0), (xb, 1.0)):                               # the ends
        plate -= _xz_prism([(x - out * (ch + _OVER), lo), (x + out * _OVER, z0 + ch + _OVER), (x + out * _OVER, lo)],
                           yl - _OVER, yb + _OVER)
    for y, x0, x1 in ((yb, xe1, xb + _OVER), (yn, xa - _OVER, xe0)):     # the +y edges beside the ear, to its ends
        plate -= _yz_prism([(y - ch - _OVER, lo), (y + _OVER, z0 + ch + _OVER), (y + _OVER, lo)], x0, x1)
    x, y = seat.insert
    plate -= counterbore(P.BELLY_SCREW_CBORE + _OVER).moved(Location((x, y, lo)))
    plate -= clearance_hole(P.BELLY_PLATE_T + 2 * _OVER).moved(Location((x, y, lo)))
    return Part(plate.wrapped)


def _xy_prism(pts: list[tuple[float, float]], z0: float, z1: float) -> Part:
    """Polygon of (x, y) points extruded along z between z0 and z1."""
    area2 = sum(a[0] * b[1] - b[0] * a[1] for a, b in zip(pts, pts[1:] + pts[:1]))
    face = Polygon(*(pts if area2 > 0 else pts[::-1]), align=None).moved(Location((0, 0, z0)))
    return Part(extrude(face, amount=z1 - z0, dir=(0, 0, 1)).wrapped)


def ribs() -> list[crush_rib.Rib]:
    """The knee STS3215's crush ribs on the plate's top (R48), one at each KNEE_RIB_X (its centre), KNEE_RIB_L long,
    opposing the top flange's (femur.knee_ribs). Placed from the knee servo's datum ("tibia_servo"): on the housing's
    mid-height, each plane SERVO_CLEAR off its face as the STS3215 STEP measures it (ARM_PAN_HOUSING[1]: the plate's
    top), its z out of the plate toward the servo, its lead-in at its +x end as the top flange's. They stand up in the
    plate's print pose, so they aren't skewed."""
    datum = femur_mod.build().datums["tibia_servo"]
    frame, inv = Plane(datum), datum.inverse()
    gk, face = P.STS3215_GEOM, P.ARM_PAN_HOUSING[1] + P.SERVO_CLEAR
    out = []
    for x in P.KNEE_RIB_X:
        sx = (inv * Location((x + P.KNEE_RIB_L / 2, 0, 0))).position.X       # the rib's +x end, servo x
        origin = (datum * Location((sx, face, -gk.body[2] / 2))).position
        out.append(crush_rib.Rib(f"belly plate x {x:g}", Plane(origin=tuple(origin), x_dir=tuple(frame.x_dir),
                                                               z_dir=tuple(-frame.y_dir)), P.KNEE_RIB_L))
    return out


def screw_length() -> int:
    """The plate's M3 (ISO 4762) into the femur's heat-set insert: the shortest stocked length (M3_LENGTHS) that
    engages M3_D (one diameter) of the insert past the ear under its head. Its tip must stop short of the insert
    hole's end (HEAT_SET_INSERT_DEPTH)."""
    grip = P.BELLY_PLATE_T - P.BELLY_SCREW_CBORE                         # the ear under the head
    n = min((m for m in P.M3_LENGTHS if m >= grip + P.M3_D - _FLOAT), default=None)
    if n is None or n >= grip + P.HEAT_SET_INSERT_DEPTH:
        raise ValueError(f"no stocked M3 engages {P.M3_D:g} mm of the insert and stops short of its hole's end")
    return n


@functools.cache
def build() -> BuiltPart:
    """The plate as built (FIT_SLIP / 2 off its seat), its ribs (`ribs`) fused on; printed flat on its outer face."""
    seat = femur_mod.belly_seat()
    solid = _plate(P.FIT_SLIP / 2)
    for r in ribs():
        solid = solid + crush_rib.solid(r)
    solid = Part(solid.wrapped)
    bb = solid.bounding_box()
    x, y = seat.insert
    return BuiltPart(
        name="belly_plate", solid=solid, material="PETG", print_class="link",
        print_location=Location((-bb.min.X, -bb.min.Y, -bb.min.Z)),
        datums={"screw_head": _frame((x, y, P.BELLY_PLATE_Z + P.BELLY_SCREW_CBORE), (0, 0, 1))},  # its seat, +z up
        screws=[screw_length()], nuts=0, nut_pockets=[],
    )


@functools.cache
def anchored_solid() -> Part:
    """The plate seated with its fits closed (no slip, the lip filling its groove; no ribs: they carry nothing), over
    the span where it is anchored to the walls only: the far-end wall to BELLY_GROOVE_END_X. femur.link_solid fuses it
    on for cad.stiffness's sections."""
    seat = femur_mod.belly_seat()
    clip = _box(seat.x0 - _OVER, seat.x1, seat.groove_floor - _OVER, seat.out_y + _OVER, P.BELLY_PLATE_Z - _OVER,
                seat.z_top + _OVER)
    return Part((_plate(0.0) & clip).wrapped)


def fixing_paths() -> list[Part]:
    """Per fixing (the one screw), a driver's straight path to it from below (Review Focus 1): the 2.5 mm hex key's
    long arm (HEX_KEY_D round, HEX_KEY_ARMS[0] long) down the screw's axis from its head's outer face."""
    seat = femur_mod.belly_seat()
    x, y = seat.insert
    head = P.BELLY_PLATE_Z + P.BELLY_SCREW_CBORE - P.M3_HEAD_H
    key = Cylinder(P.HEX_KEY_D / 2, P.HEX_KEY_ARMS[0], align=(Align.CENTER, Align.CENTER, Align.MAX))
    return [Part(key.moved(Location((x, y, head))).wrapped)]


def _hinge() -> Axis:
    """The hinge: along x through the groove's mouth, its lower corner; turning about it, the plate's +y side drops."""
    seat = femur_mod.belly_seat()
    return Axis((0.0, seat.wall_y, seat.hinge - seat.wall_y), (-1.0, 0.0, 0.0))


def swing_overlaps() -> list[tuple[str, float]]:
    """(where, mm^3) wherever the plate (as built, its ribs on) going on shares more than CLEAR_VOL with the femur:
    tilted BELLY_SWING_DEG about the hinge, its lip slid into the groove along the tilted plate (from clear of the
    groove's floor by FIT_SLIP / 2 past the lip's depth); then swung up into its seat in _STEPS steps."""
    femur, plate = femur_mod.build().solid, build().solid
    tilt = np.radians(P.BELLY_SWING_DEG)
    tilted = plate.rotate(_hinge(), P.BELLY_SWING_DEG)
    out = []
    reach = P.BELLY_GROOVE_D + P.FIT_SLIP                                 # the lip's depth and both slips
    for k in range(_STEPS + 1):
        s = reach * k / _STEPS
        v = hits(tilted.moved(Location((0.0, s * np.cos(tilt), -s * np.sin(tilt)))), femur)
        if v >= P.CLEAR_VOL:
            out.append((f"{P.BELLY_SWING_DEG:g} deg, {s:.2f} mm out", round(v, 3)))
    for k in range(_STEPS):
        deg = P.BELLY_SWING_DEG * k / _STEPS
        v = hits(plate.rotate(_hinge(), deg), femur)
        if v >= P.CLEAR_VOL:
            out.append((f"{deg:g} deg", round(v, 3)))
    return out


def unreachable_fixings() -> list[int]:
    """The fixings whose driver's path (`fixing_paths`) meets the tibia link (its yoke and shank) by CLEAR_VOL or
    more at every knee angle of KNEE_RANGE_DEG, every JOINT_SWEEP_STEP_DEG[1] (straightest first): the plate goes on
    with the tibia on."""
    from cad import leg                                  # it imports this module
    from cad.parts import tibia as tibia_mod
    tibia = tibia_mod.link_solid()
    degs = leg._even(*P.KNEE_RANGE_DEG, P.JOINT_SWEEP_STEP_DEG[1])[::-1]
    return [i for i, path in enumerate(fixing_paths())
            if not any(hits(path, tibia_mod.knee_posed(tibia, k)) < P.CLEAR_VOL for k in degs)]


def fit_problems() -> list[str]:
    """What fails, if anything, of the plate in the femur (cad.checks' BELLY_FIT_ROW): seated, it shares nothing with
    the femur (CLEAR_VOL); its ribs crush as designed against the knee servo's STEP and the plate less its ribs clears
    the servo (crush_rib.crush_problems); it goes on lip first and swings up clear of the femur (`swing_overlaps`);
    its screw is reached from below with the tibia on (`unreachable_fixings`)."""
    femur, plate = femur_mod.build(), build().solid
    out = []
    if (v := hits(plate, femur.solid)) >= P.CLEAR_VOL:
        out.append(f"seated: {v:.3f} mm^3 in the femur")
    servo = vendor_parts.load("sts3215").solid.moved(femur.datums["tibia_servo"])
    out += crush_rib.crush_problems(ribs(), servo, plate)
    out += [f"going on at {where}: {v:.3f} mm^3 in the femur" for where, v in swing_overlaps()]
    out += [f"fixing {i}: its driver's path meets the tibia at every knee angle" for i in unreachable_fixings()]
    return out


class Retention(NamedTuple):
    """The plate's retention at LC3 (`retention`)."""
    case: str                   # the LC3 case with the largest torque on the anchored span
    torque: float               # N.mm about the femur's axis there
    area: float                 # mm^2, the closed cell's mid-line area (A_m: the walls', the top flange's, the plate's)
    shear_flow: float           # N/mm round the cell (Bredt): torque / (2 area)
    span: tuple[float, float]   # x where the plate is anchored
    edge_n: float               # N along each of the plate's two edges over the span: the shear flow times its length
    ear_mm2: float              # the ear's end bearing on the rebate's end (the +x one, the smaller)
    ear_mpa: float
    lip_mm2: float              # the lip's end on the groove's stop
    lip_mpa: float
    friction_n: float           # N, the screw's clamp friction alone (BELLY_SCREW_PRELOAD_N x BELLY_FRICTION)
    allowable: float            # MPa, LC3 along the layers: every bearing face is square to x, so it bears along the
                                # layers in both parts' print poses (cad.loads.allowable_mpa)


def retention() -> Retention:
    """The box's shear flow at LC3 (the leg redesign's ruling 5): the largest torque of the LC3 cases about the femur's
    axis over the anchored span (cad.stiffness.section_loads), Bredt's q = T / 2 A_m round the closed cell, so each of
    the plate's edges carries q along the span's length. One edge hands it to the femur through the lip's end on the
    groove's stop, the other through the ear's end on the rebate's (each end bears one way; the -x ends also bear on
    the far-end wall); the screw's clamp friction alone is set beside them. The neck, past the span, isn't anchored."""
    from cad import loads, stiffness                     # they import cad.leg, which imports this module
    seat, c = femur_mod.belly_seat(), P.FIT_SLIP / 2
    span = (seat.x0, seat.x1)
    torques = []
    for case in stiffness.cases():
        if case.kind == "LC3":
            contact, force = loads.leg_plane(case.stance).contact, np.array(case.force)
            torques += [(abs(stiffness.section_loads(*stiffness.link_point(case.stance, "femur", s), contact, force,
                                                     case.lateral)[2]), case.name) for s in span]
    t, name = max(torques)
    y_lo, y_hi = femur_mod._beam_faces()
    width = (seat.arm_y + y_hi) / 2 - (y_lo + seat.wall_y) / 2
    height = (P.STS3215_GEOM.body[1] / 2 + P.SERVO_CLEAR + P.FEMUR_HALF_H) / 2 - (P.BELLY_PLATE_Z + P.BELLY_PLATE_T / 2)
    area = width * height
    q = t / (2 * area)
    edge = q * (span[1] - span[0])
    ear = (seat.out_y - seat.arm_y) * (seat.z_top - seat.z_under)
    ya, yl, top = seat.wall_y + c, seat.groove_floor + c, seat.groove_top - P.BELLY_LIP_PLAY
    lip = (ya - yl) * ((top - (seat.hinge - ya)) + (top - (seat.hinge - yl))) / 2
    return Retention(name, t, area, q, span, edge, ear, edge / ear, lip, edge / lip,
                     P.BELLY_SCREW_PRELOAD_N * P.BELLY_FRICTION, loads.allowable_mpa("LC3", along=True))
