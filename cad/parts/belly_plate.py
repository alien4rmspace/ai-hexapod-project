"""The belly plate (the leg redesign's Task 10, spec s7.1, R48's locating floor): a BELLY_PLATE_T printed plate under the
knee STS3215 that closes the femur's knee box. Its outer face sits at BELLY_PLATE_Z, 0.4 below the box and inside the
flank strip the tibia keeps out of. It runs from the far-end wall to BELLY_PLATE_X[1], short of the knee axle's nut
channel, and covers only the cavity's width where the plate's hub slot is, so the tibia's hub path stays clear. Femur
frame (cad.parts.femur); one per leg, riding with the femur link (cad.leg).

Fixing (the user's choice (a), 2026-12-04, as ruled), into the femur's seat (femur.belly_seat):
- The hinge. Along its -y edge a lip (BELLY_LIP_TOP) sits in the BELLY_GROOVE_D groove along the plate wall's inner
  face. Past the plate-side lower case-screw pad, at both ends, the groove rises to the plate's top and the plate's
  whole edge runs in it (the keys). The groove is stopped at both ends and the lip's ends meet its stops line to line,
  so they lock the plate along x without play (a lip printed long is shaved at its ends as it goes in: each end is
  under 1.5 mm^2). The lip's lower face carries on the plate's bed chamfer at 45 deg (the hinge line), so both parts
  print it within PRINT_OVERHANG_DEG. The groove leaves BELLY_LIP_PLAY over the lip and the keys: the plate goes on
  lip first, tilted BELLY_SWING_DEG, and swings up into its seat about the groove's mouth (`swing_overlaps`).
- The ear. On its +y edge the plate fills the arm's rebate less FIT_SLIP; crush ribs on the rebate's end faces
  (femur.belly_ribs) stand across that slip and BELLY_EAR_CRUSH into the ear's ends, so they lock it along x without
  play too. Its outer face is 0.4 below the arm, flush with the arm's outer face. One M3 (ISO 4762, `screw_length`)
  goes up through it into the femur's heat-set insert. Its head is counterbored BELLY_SCREW_CBORE into the ear and
  stands under the plate to z -18 (`head_clearance`: the tibia's nearest pass).
- Elsewhere the plate stands FIT_SLIP / 2 off the femur: its -x end off the far-end wall, its +y edge off the arm,
  notched round the arm-side case-screw pad.
Crush ribs on its top at KNEE_RIB_X (`ribs`, cad.parts.crush_rib's G1 form) oppose the top flange's (femur.knee_ribs):
the plate is the housing's floor. They stand up in print, so they aren't skewed.

Print pose: flat on its outer face, ribs up. Its outer face's edges get the femur's bed chamfer (FEMUR_BED_CHAMFER);
on the -y edge that chamfer is the hinge line. The ear's edges stay square, a deviation: they sit in the rebate or
flush with the arm's face, 0.4 below the arm, where the first layer's flare clears both, and its ends bear there in
full. The counterbore leaves 0.65 mm of ear round the head along x (a named thin-wall exception, not structural),
which a chamfer would break through.

Assembly (spec s7.1): servo, plug and lead, tibia, then the plate. Its screw is reached from below with the tibia on,
at some knee angle (`fixing_paths`).

cad.stiffness's femur sections take the plate seated with its fits closed, fused to the femur over the span where it
is anchored (`anchored_solid`, femur.link_solid): the far-end wall to BELLY_GROOVE_END_X. Past it, at the neck (to the
plug window's end), nothing anchors the plate, so the neck's margin is unchanged. cad.stiffness.lc2_lateral takes it
fused over the screw-held ear's span only, a sensitivity (cad.checks' PLATE_SPAN_ROW). `retention` (cad.checks'
PLATE_ROW, reported) sets the box's Bredt shear flow at LC3, along each edge over the anchored span, against the
lip's and the ear's end bearing (measured on the solids), the in-plane couple of the two edges' reactions as y-bearing
either side of the screw (on every face each edge bears on, the arm past the plug window included; the +y edge's
measured on the solids, `arm_faces`), the groove's +x stop's face under its side's whole y-bearing (it closes first),
each +x stop under the loads it carries at once (the rebate's the end of the bar closing the plug window below, held
by its root and by the bar, `stub_root`, under the ear's crush ribs' standing preload too, which their light crush,
BELLY_EAR_CRUSH, keeps within its root even if it took every x-load), the bar along the layers, and the screw's clamp
friction at the ear.
"""
from __future__ import annotations

import functools
import math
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
_PROBE_D = 0.05      # mm: a bearing face is measured as the slab this thick behind it, pressed this far past its
                     # contact (`_end_bearing`; not a part dimension)
_APPROACH = 40.0     # mm: the plate comes straight up from this far below its tilted, slid-out pose (`tibia_overlaps`;
                     # not a part dimension)


def _slip(c: float) -> float:
    """The lip's room under the groove's top: BELLY_LIP_PLAY as built, none with the fits closed (c = 0)."""
    return P.BELLY_LIP_PLAY if c > 0 else 0.0


@functools.cache
def _plate(c: float) -> Part:
    """The plate without its ribs, c off the femur's seat on each side (FIT_SLIP / 2 as built; 0, seated with its fits
    closed, the lip and the keys filling the groove), but for the lip's ends, line to line with the groove's stops; its
    outer face's edges chamfered and its screw's counterbore and hole cut."""
    seat, ch = femur_mod.belly_seat(), P.FEMUR_BED_CHAMFER
    z0, z1 = P.BELLY_PLATE_Z, seat.z_top
    xa, xb = seat.x0 + c, P.BELLY_PLATE_X[1]
    ya, yb, yn, ye = seat.wall_y + c, seat.arm_y - c, seat.pad[0] - c, seat.out_y
    xe0, xe1 = seat.rebate[0] + c, seat.rebate[1] - c                     # the ear
    outline = [(xa, ya), (xb, ya), (xb, yb), (xe1, yb), (xe1, ye), (xe0, ye), (xe0, yn), (xa, yn)]
    plate = _xy_prism(outline, z0, z1)
    # the lip, its lower face on the hinge line, run on into the plate (the hinge's chamfer trims under it), its ends at
    # the groove's stops; at both ends, past the plate-side pad, the keys: the plate's whole edge, up to the groove's
    # top with the fits closed
    yl, h = seat.groove_floor + c, seat.hinge
    plate += _yz_prism([(ya + _OVER, h - ya - _OVER), (yl, h - yl), (yl, seat.groove_top - _slip(c)),
                        (ya + _OVER, seat.groove_top - _slip(c))], seat.x0, seat.x1)
    top = seat.key_top - _slip(c)
    step = [(yl, top), (seat.wall_y, top), (seat.wall_y, z1)] if top > z1 else [(yl, z1)]
    for x0, x1 in ((seat.x0, seat.low[0] - c), (seat.low[1] + c, seat.x1)):
        plate += _yz_prism([(ya + _OVER, h - ya - _OVER), (yl, h - yl), *step, (ya + _OVER, z1)], x0, x1)
    if c > 0:                                    # past the plate's -x end, the lip's end only
        plate -= _box(seat.x0 - _OVER, xa, ya, ye + _OVER, z0 - _OVER, z1 + _OVER)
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
        name="belly_plate", solid=solid, material=P.LEG_MATERIAL, print_class="link",
        print_location=Location((-bb.min.X, -bb.min.Y, -bb.min.Z)),
        datums={"screw_head": _frame((x, y, P.BELLY_PLATE_Z + P.BELLY_SCREW_CBORE), (0, 0, 1))},  # its seat, +z up
        screws=[screw_length()], nuts=0, nut_pockets=[],
    )


@functools.cache
def anchored_solid(span: tuple[float, float] | None = None) -> Part:
    """The plate seated with its fits closed (no slip, the lip and the keys filling the groove; no ribs: they carry
    nothing), over the span where it is anchored to the walls only: the far-end wall to BELLY_GROOVE_END_X, or over
    `span` (x0, x1) instead. femur.link_solid fuses it on for cad.stiffness's sections."""
    seat = femur_mod.belly_seat()
    x0, x1 = span or (seat.x0 - _OVER, seat.x1)
    clip = _box(x0, x1, seat.groove_floor - _OVER, seat.out_y + _OVER, P.BELLY_PLATE_Z - _OVER, seat.z_top + _OVER)
    return Part((_plate(0.0) & clip).wrapped)


def _head() -> Part:
    """The screw's head (M3_HEAD_D round, M3_HEAD_H tall) on its seat, standing under the plate."""
    x, y = femur_mod.belly_seat().insert
    head = Cylinder(P.M3_HEAD_D / 2, P.M3_HEAD_H, align=(Align.CENTER, Align.CENTER, Align.MAX))
    return Part(head.moved(Location((x, y, P.BELLY_PLATE_Z + P.BELLY_SCREW_CBORE))).wrapped)


def fixing_paths() -> list[Part]:
    """Per fixing (the one screw), a driver's straight path to it from below (Review Focus 1): the 2.5 mm hex key's
    long arm (HEX_KEY_D round, HEX_KEY_ARMS[0] long) down the screw's axis from its head's outer face."""
    seat = femur_mod.belly_seat()
    x, y = seat.insert
    head = P.BELLY_PLATE_Z + P.BELLY_SCREW_CBORE - P.M3_HEAD_H
    key = Cylinder(P.HEX_KEY_D / 2, P.HEX_KEY_ARMS[0], align=(Align.CENTER, Align.CENTER, Align.MAX))
    return [Part(key.moved(Location((x, y, head))).wrapped)]


def _knee_degs() -> list[float]:
    """The knee angles the plate's checks take the tibia at: KNEE_RANGE_DEG every JOINT_SWEEP_STEP_DEG[1]."""
    from cad import leg                                  # it imports this module
    return leg._even(*P.KNEE_RANGE_DEG, P.JOINT_SWEEP_STEP_DEG[1])


def head_clearance() -> tuple[float, float]:
    """(mm, knee deg): the nearest the tibia link (its yoke and shank) comes to the screw's head over KNEE_RANGE_DEG
    (`_knee_degs`), and where; 0 if it meets it."""
    from cad.parts import tibia as tibia_mod
    tibia, head = tibia_mod.link_solid(), _head()
    return min((tibia_mod.knee_posed(tibia, k).distance_to(head), k) for k in _knee_degs())


def _hinge() -> Axis:
    """The hinge: along x through the groove's mouth, its lower corner; turning about it, the plate's +y side drops."""
    seat = femur_mod.belly_seat()
    return Axis((0.0, seat.wall_y, seat.hinge - seat.wall_y), (-1.0, 0.0, 0.0))


def _going_on(approach: bool = False) -> list[tuple[str, Part]]:
    """(where, the plate there) along its way on (as built, its ribs on): with `approach`, first straight up from
    _APPROACH below its tilted, slid-out pose in _STEPS steps; tilted BELLY_SWING_DEG about the hinge, its lip slid into
    the groove along the tilted plate (from clear of the groove's floor by FIT_SLIP / 2 past the lip's depth); then
    swung up into its seat in _STEPS steps."""
    plate = build().solid
    tilt = np.radians(P.BELLY_SWING_DEG)
    tilted = plate.rotate(_hinge(), P.BELLY_SWING_DEG)
    reach = P.BELLY_GROOVE_D + P.FIT_SLIP                                 # the lip's depth and both slips
    out = []
    if approach:
        for k in range(_STEPS, 0, -1):
            drop = _APPROACH * k / _STEPS
            out.append((f"{drop:g} mm below, tilted", tilted.moved(Location(
                (0.0, reach * np.cos(tilt), -reach * np.sin(tilt) - drop)))))
    for k in range(_STEPS + 1):
        s = reach * k / _STEPS
        out.append((f"{P.BELLY_SWING_DEG:g} deg, {s:.2f} mm out", tilted.moved(Location(
            (0.0, s * np.cos(tilt), -s * np.sin(tilt))))))
    out += [(f"{P.BELLY_SWING_DEG * k / _STEPS:g} deg", plate.rotate(_hinge(), P.BELLY_SWING_DEG * k / _STEPS))
            for k in range(_STEPS)]
    return out


def swing_overlaps() -> list[tuple[str, float]]:
    """(where, mm^3) wherever the plate (as built, its ribs on) going on (`_going_on`: tilted, slid in, swung up)
    shares more than CLEAR_VOL with the femur without its crush ribs (the ear's crush the ribs on the rebate's ends by
    design: `fit_problems` checks them)."""
    femur = femur_mod.without_ribs()
    return [(where, round(v, 3)) for where, pose in _going_on() if (v := hits(pose, femur)) >= P.CLEAR_VOL]


def tibia_overlaps(knee: float = P.BELLY_FIT_KNEE_DEG) -> list[tuple[str, float]]:
    """(where, mm^3) wherever the plate going on with the tibia on (`_going_on`, its straight approach from below
    included) shares more than CLEAR_VOL with the tibia link (its yoke and shank) posed at `knee` (cad/README's
    assembly step 9 fits it at BELLY_FIT_KNEE_DEG; the final review's rv_swing)."""
    from cad.parts import tibia as tibia_mod
    tibia = tibia_mod.knee_posed(tibia_mod.link_solid(), knee)
    return [(where, round(v, 3)) for where, pose in _going_on(approach=True) if (v := hits(pose, tibia)) >= P.CLEAR_VOL]


def unreachable_fixings() -> list[int]:
    """The fixings whose driver's path (`fixing_paths`) meets the tibia link (its yoke and shank) by CLEAR_VOL or
    more at every knee angle of `_knee_degs` (straightest first): the plate goes on with the tibia on."""
    from cad.parts import tibia as tibia_mod
    tibia = tibia_mod.link_solid()
    degs = _knee_degs()[::-1]
    return [i for i, path in enumerate(fixing_paths())
            if not any(hits(path, tibia_mod.knee_posed(tibia, k)) < P.CLEAR_VOL for k in degs)]


def fit_problems() -> list[str]:
    """What fails, if anything, of the plate in the femur (cad.checks' BELLY_FIT_ROW): seated, it shares nothing with
    the femur without its crush ribs (CLEAR_VOL); the ribs on the rebate's ends crush the ear's ends as designed
    (femur.belly_ribs); its own ribs crush as designed against the knee servo's STEP and the plate less its ribs clears
    the servo (crush_rib.crush_problems); it goes on lip first and swings up clear of the femur (`swing_overlaps`) and,
    the knee at BELLY_FIT_KNEE_DEG, of the tibia (`tibia_overlaps`); its screw is reached from below with the tibia on
    (`unreachable_fixings`) and its head clears the tibia (`head_clearance`)."""
    femur, plate = femur_mod.build(), build().solid
    out = []
    if (v := hits(plate, femur_mod.without_ribs())) >= P.CLEAR_VOL:
        out.append(f"seated: {v:.3f} mm^3 in the femur")
    out += crush_rib.crush_problems(femur_mod.belly_ribs(), plate, femur.solid)
    servo = vendor_parts.load("sts3215").solid.moved(femur.datums["tibia_servo"])
    out += crush_rib.crush_problems(ribs(), servo, plate)
    out += [f"going on at {where}: {v:.3f} mm^3 in the femur" for where, v in swing_overlaps()]
    out += [f"going on at {where}, knee {P.BELLY_FIT_KNEE_DEG:g} deg: {v:.3f} mm^3 in the tibia"
            for where, v in tibia_overlaps()]
    out += [f"fixing {i}: its driver's path meets the tibia at every knee angle" for i in unreachable_fixings()]
    if (d := head_clearance())[0] <= 0.0:
        out.append(f"the screw's head meets the tibia at knee {d[1]:g} deg")
    return out


# --- retention (cad.checks' PLATE_ROW) ---

class Bearing(NamedTuple):
    """A bearing or shear face of the plate's fixing (`retention`)."""
    where: str
    mm2: float
    mpa: float


class Couple(NamedTuple):
    """One sign of the in-plane couple's y-bearing pair (`retention`)."""
    where: str
    lever: float                # mm along x between the two bearings' centres
    newtons: float              # each bearing's force: the couple over the lever
    lip: Bearing                # the plate's -y edge on the plate wall (+y on the plate)
    arm: Bearing                # its +y edge on the arm side (-y on the plate)
    shares: tuple[tuple[str, float], ...]   # (face, N) of each face of the two patches: its area's share


class YFace(NamedTuple):
    """A face one of the plate's long edges bears on in y (`retention`'s couple): where, its x extent, its area and
    the x of its centre."""
    where: str
    x0: float
    x1: float
    mm2: float
    x: float


class Stop(NamedTuple):
    """A +x stop under the loads it carries at once (`retention`): its end's bearing along x and, in the same sign of
    the torque, its face's y-bearing; the rebate's also the ear's crush ribs' standing preload."""
    where: str
    fx: float                   # N along x: the lip's or the ear's end on it (edge_n)
    fy: float                   # N along y: its face's y-load (the groove's its side's whole, the rebate's its share)
    preload: float              # N along x: the crush ribs on its face, crushed as designed (crush_rib.preload)
    mm2: float                  # its shear planes (the groove's) or its root (the rebate's)
    tau: float                  # MPa, the mean shear over them
    sigma: float                # MPa, bending across the layers at the root's worst corner (0: held on three planes)
    eq: float                   # MPa, von Mises: sqrt(sigma^2 + 3 tau^2), against the allowable across the layers
    bound: float                # MPa, eq with the root taking every x-load, none along the bar (the bound on
                                # `Stub.share`, the unverified part, stub_stress(shared=False)); eq where nothing is
                                # shared (the groove's)


class Retention(NamedTuple):
    """The plate's retention at LC3 (`retention`)."""
    case: str                   # the LC3 case with the largest torque on the anchored span
    torque: float               # N.mm about the femur's axis there
    area: float                 # mm^2, the closed cell's mid-line area (A_m: the walls', the top flange's, the plate's)
    shear_flow: float           # N/mm round the cell (Bredt): torque / (2 area)
    span: tuple[float, float]   # x where the plate is anchored
    edge_n: float               # N along each of the plate's two edges over the span: the shear flow times its length
    ends: tuple[Bearing, ...]   # each end of the lip and of the ear bearing on its stop, edge_n on it (`_end_bearing`)
    stops: tuple[Stop, Stop]    # the groove's and the rebate's +x stops under the loads each carries at once
    groove_face: Bearing        # the groove's +x stop's face under its side's whole y-bearing (it closes first)
    bar: Bearing                # the bar under the plug window, along the layers (`bar_stress`)
    lever_y: float              # mm along y between the lip's and the ear's bearings
    couple_nmm: float           # the in-plane couple of the two edges' reactions: edge_n x lever_y
    couples: tuple[Couple, Couple]   # its y-bearing pair for either sign of the torque
    friction_n: float           # N, the screw's clamp friction alone, at the ear (BELLY_SCREW_PRELOAD_N x BELLY_FRICTION)
    allowable: float            # MPa, LC3 bearing along the layers: every bearing face stands square to the layers in
                                # both parts' print poses (cad.loads.allowable_mpa)
    across_allowable: float     # MPa, LC3 across the layers: a stop's planes include a layer plane (its von Mises)

    def _min(self, part: str) -> Bearing:
        return min((b for b in self.ends if b.where.startswith(part)), key=lambda b: b.mm2)

    @property
    def ear_mm2(self) -> float:
        """The ear's smaller end bearing (mm^2)."""
        return self._min("ear").mm2

    @property
    def ear_mpa(self) -> float:
        return self._min("ear").mpa

    @property
    def lip_mm2(self) -> float:
        """The lip's smaller end bearing (mm^2)."""
        return self._min("lip").mm2

    @property
    def lip_mpa(self) -> float:
        return self._min("lip").mpa

    @property
    def ok(self) -> bool:
        """Every bearing and the bar under the plug window within the allowable, every stop's von Mises within the
        allowable across the layers, its bound (the root taking every x-load) too."""
        bearings = list(self.ends) + [b for c in self.couples for b in (c.lip, c.arm)] + [self.groove_face, self.bar]
        return (all(b.mpa <= self.allowable for b in bearings)
                and all(max(s.eq, s.bound) <= self.across_allowable for s in self.stops))


def _probe(region: Part, shift: tuple[float, float, float]) -> Part:
    """The as-built plate's part inside `region` (a slab _PROBE_D thick behind one of its faces), moved by `shift`
    (the face's gap and _PROBE_D toward the femur), where it meets the femur without its ribs: the face's bearing patch
    once it has closed the gap, _PROBE_D deep (empty if it meets nothing)."""
    hit = (_plate(P.FIT_SLIP / 2) & region).moved(Location(shift)) & femur_mod.without_ribs()
    return Part() if hit is None else Part(hit.wrapped)


def _end_patch(x_end: float, toward: float, gap: float) -> Part:
    """The as-built plate's end face at x_end, facing `toward` (+-1 along x), where it bears on the femur (without its
    ribs) once it has closed `gap` (`_probe`)."""
    bb = _plate(P.FIT_SLIP / 2).bounding_box()
    lo, hi = sorted((x_end, x_end - toward * _PROBE_D))
    region = _box(lo, hi, bb.min.Y - _OVER, bb.max.Y + _OVER, bb.min.Z - _OVER, bb.max.Z + _OVER)
    return _probe(region, (toward * (gap + _PROBE_D), 0.0, 0.0))


def _end_bearing(x_end: float, toward: float, gap: float) -> float:
    """mm^2 of the as-built plate's end face at x_end, facing `toward` (+-1 along x), that bears on the femur (without
    its ribs) once it has closed `gap` (`_end_patch`: the volume it shares with the femur over _PROBE_D)."""
    return _end_patch(x_end, toward, gap).volume / _PROBE_D


@functools.cache
def arm_faces() -> tuple[YFace, ...]:
    """The faces the plate's +y edges bear on in y, measured on the solids (as `_end_bearing`): the plate's slab
    _PROBE_D thick inside each +y edge beside the ear (short of it, on the arm-side pad; past it, to the plate's end),
    pressed FIT_SLIP / 2 + _PROBE_D toward +y into the femur without its ribs, each connected patch a face: the pad's
    short of the ear; past it one face, the plug window closed below by its bar (FEMUR_PLUG_BAR_T), taken in its three
    parts along x pro rata (one band, one height): the rebate's +x stop's, the bar's under the window and the arm's
    past it."""
    seat, c = femur_mod.belly_seat(), P.FIT_SLIP / 2
    bb = _plate(c).bounding_box()
    x_win = (seat.stops[1], seat.stops[1] + P.BUS_PLUG_WINDOW[0])
    names = (("the pad",), (f"the {_rebate_stop()}", _BAR, "the arm past the plug window"))
    out = []
    for (y, x0, x1), where in zip(((seat.pad[0] - c, seat.x0 + c, seat.rebate[0] + c),
                                   (seat.arm_y - c, seat.rebate[1] - c, P.BELLY_PLATE_X[1])), names):
        region = _box(x0, x1, y - _PROBE_D, y, bb.min.Z - _OVER, bb.max.Z + _OVER)
        patches = _probe(region, (0.0, c + _PROBE_D, 0.0)).solids()
        if len(patches) != 1:
            raise ValueError(f"the plate's +y edge at y {y:g} bears on {len(patches)} faces, not one")
        f = patches[0]
        lo, hi, mm2 = f.bounding_box().min.X, f.bounding_box().max.X, f.volume / _PROBE_D
        cuts = [lo] + [x for x in x_win if lo < x < hi][:len(where) - 1] + [hi]
        if len(cuts) != len(where) + 1:
            raise ValueError(f"the plate's +y edge's face at y {y:g} ({lo:.2f} to {hi:.2f}) doesn't span the window")
        out += [YFace(w, a, b, mm2 * (b - a) / (hi - lo), (a + b) / 2) for w, a, b in zip(where, cuts, cuts[1:])]
    return tuple(out)


def _overlap(a: tuple[float, float], b: tuple[float, float]) -> float:
    return max(0.0, min(a[1], b[1]) - max(a[0], b[0]))


def _patch(faces: list[YFace], lo: float, hi: float) -> tuple[float, float, list[tuple[str, float]]]:
    """(mm^2, its centre's x, (face, mm^2) of each part) of the faces' parts between x lo and hi: a face wholly inside
    at its own area and centre, one cut by them pro rata, its part's centre mid-way."""
    parts = []
    for f in faces:
        a, b = max(f.x0, lo), min(f.x1, hi)
        if b > a:
            whole = a == f.x0 and b == f.x1
            parts.append((f.where, f.mm2 if whole else f.mm2 * (b - a) / (f.x1 - f.x0), f.x if whole else (a + b) / 2))
    area = sum(m for _, m, _ in parts)
    return area, sum(m * x for _, m, x in parts) / area, [(w, m) for w, m, _ in parts]


def _arm_h() -> float:
    """mm (z) of the plate's +y edge that bears on the arm: its bed chamfer's top to the plate's top, within the knee
    box's underside."""
    seat = femur_mod.belly_seat()
    return _overlap((P.BELLY_PLATE_Z + P.FEMUR_BED_CHAMFER, seat.z_top), (seat.z_under, seat.z_top))


_BAR = "the bar under the plug window"


def _rebate_stop() -> str:
    seat = femur_mod.belly_seat()
    return f"rebate's +x stop ({seat.stops[1] - seat.rebate[1]:g} mm before the plug window)"


class Stub(NamedTuple):
    """The rebate's +x stop (`stub_root`): its root, its loads' levers under it and the bar it joins (mm)."""
    lx: float                   # its root along x: the rebate's end to the plug window
    ly: float                   # along y: the arm's thickness
    hx: float                   # the ear's end's bearing's centre, measured (`_end_patch`)
    hy: float                   # the plate's +y edge's: the middle of its band (`_arm_h`)
    ribs: int                   # the ear's crush ribs on its face (femur.belly_ribs)
    rib_mm2: float              # each one's crushed area (crush_rib.contact)
    rib_h: float                # their crushed areas' centre
    bar_mm2: float              # the bar under the plug window (FEMUR_PLUG_BAR_T): its section, measured (0: open)
    bar_l: float                # its length, the window's along x

    @property
    def preload(self) -> float:
        """N, the ribs' standing preload on it: rib count x crushed area x CRUSH_RIB_FLOW_MPA (crush_rib.preload)."""
        return self.ribs * self.rib_mm2 * P.CRUSH_RIB_FLOW_MPA

    def share(self, h: float) -> float:
        """The part of an x-load at h under the root that the root takes, the rest going along the bar: their
        stiffnesses in parallel, the stop's a cantilever from its root with its end's turning held by the bar (guided:
        12 E I / h^3, in series with its shear, 5/6 G A / h), the bar's E A / L along it to the arm past the window. The
        root's held stiffer than it is (a 2D check, scratch, put it at 0.34 of the ear's end's load, 0.46 of the ribs'),
        so its share is high. 1 with no bar."""
        if self.bar_mm2 <= 0.0:
            return 1.0
        bend, shear = 12 * P.LEG_E * self.ly * self.lx ** 3 / 12, 5 / 6 * P.LEG_G * self.lx * self.ly
        root = 1.0 / (h ** 3 / bend + h / shear)
        return root / (root + P.LEG_E * self.bar_mm2 / self.bar_l)


@functools.cache
def stub_root() -> Stub:
    """The rebate's +x stop (`retention`), probed on the solids. Under the plate's top it stands from the rebate's end
    to the plug window, held by its root, the layer plane of the rebate's ceiling (seat.z_top), and, the window closed
    below (FEMUR_PLUG_BAR_T, bar A), joined along its whole +x face to the bar under the window, which runs on into
    the arm past it: the end of the arm's bottom flange, not a stub. Its root along x (the rebate's end to the window)
    and along y (the arm's thickness); its loads' levers under it: the ear's end's (its bearing's centre, measured), the
    plate's +y edge's (the middle of `_arm_h`) and the ear's crush ribs' on its face (their crushed areas' centre, each
    measured on its rib: crush_rib.contact); the bar's section (the femur's at the window's middle, under it) and
    length."""
    seat, c = femur_mod.belly_seat(), P.FIT_SLIP / 2
    ribs = [r for r in femur_mod.belly_ribs() if abs(r.plane.origin.X - seat.rebate[1]) < _FLOAT]
    contacts = [crush_rib.contact(r) for r in ribs]
    area = sum(a for a, _ in contacts)
    x_mid = seat.stops[1] + P.BUS_PLUG_WINDOW[0] / 2
    under = femur_mod.without_ribs() & _box(x_mid - _PROBE_D / 2, x_mid + _PROBE_D / 2, seat.arm_y - _OVER,
                                            seat.out_y + _OVER, seat.z_under - _OVER, 0.0)
    bar = 0.0 if under is None else Part(under.wrapped).volume / _PROBE_D
    return Stub(seat.stops[1] - seat.rebate[1], seat.out_y - seat.arm_y,
                seat.z_top - _end_patch(seat.rebate[1] - c, 1.0, c).center().Z, _arm_h() / 2, len(ribs),
                area / len(ribs), seat.z_top - sum(a * p.Z for a, p in contacts) / area, bar, P.BUS_PLUG_WINDOW[0])


def stub_stress(fx: float, fy: float, preload: float = 0.0, shared: bool = True,
                guided: bool = True) -> tuple[float, float, float]:
    """(tau, sigma, eq) MPa at the rebate's +x stop's root (`stub_root`) under fx along x (the ear's end), fy along y
    (the plate's +y edge) and the crush ribs' preload along x: of each x-load its share (`Stub.share`, at its lever),
    tau the mean shear of their resultant with fy over the root, sigma the bending of their moments at its worst corner
    (across the layers: the root is a layer plane), eq von Mises. Held by the bar, the stop's end doesn't turn, so an
    x-load's moment at the root is its share x half its lever (a guided cantilever); the 2D check put it lower still.
    fy is taken whole, on a free cantilever (the bar carries its own share: `bar_stress`). The bounds (the final
    re-review's): not `shared`, the root takes every x-load, none going along the bar; not `guided`, the stop's end
    turns freely, each x-load's moment its whole lever (as with the window open below)."""
    s = stub_root()
    held = 0.5 if guided and s.bar_mm2 > 0.0 else 1.0
    vx, vp = (s.share(s.hx) * fx, s.share(s.rib_h) * preload) if shared else (fx, preload)
    tau = math.hypot(vx + vp, fy) / (s.lx * s.ly)
    sigma = held * (vx * s.hx + vp * s.rib_h) / (s.ly * s.lx ** 2 / 6) + fy * s.hy / (s.lx * s.ly ** 2 / 6)
    return tau, sigma, math.sqrt(sigma ** 2 + 3 * tau ** 2)


def bar_stress(fx: float, fy: float, preload: float = 0.0) -> float:
    """MPa along the bar under the plug window (`stub_root`), along the layers: the whole of the stop's x-loads (the
    ear's end and the ribs' preload) in compression over its section, as if its root took none, and the plate's +y
    edge's y-bearing on its face, fy spread along it, in bending across its thickness (fixed at both ends:
    w L^2 / 12)."""
    s = stub_root()
    t = s.bar_mm2 / s.ly
    return (fx + preload) / s.bar_mm2 + fy * s.bar_l / 12 / (t * s.ly ** 2 / 6)


def retention() -> Retention:
    """The box's shear flow at LC3 (the leg redesign's ruling 5): the largest torque of the LC3 cases about the femur's
    axis over the anchored span (cad.stiffness.section_loads), Bredt's q = T / 2 A_m round the closed cell, so each of
    the plate's edges carries q along the span's length, one edge one way along x, the other the other way.
    - x: the -y edge hands it to the femur through the lip's ends on the groove's stops (line to line), the +y edge
      through the ear's ends on the rebate's (once their crush ribs crush through the FIT_SLIP / 2 between); either end
      of each, as the torque's sign goes. Each end's bearing face is measured on the solids (`_end_bearing`).
    - The two edges' reactions, opposite along x and lever_y apart in y, make an in-plane couple. The ear's rebate is
      open in y, so it is taken as y-bearing either side of the screw, each patch at one pressure: the plate's -y edge
      on the plate wall (the faces square to y: the keys' and the lip's on the groove's floor, the plate's on the wall
      over the groove, and on the groove's +x stop's face; the 45 deg hinge faces, which bear too, are left out) on one
      side, its +y edge on the arm on the other: on the arm-side pad's face, the rebate's +x stop's and the arm's past
      the plug window, to the plate's end, each measured on the solids (`arm_faces`). Each face stands FIT_SLIP / 2 off
      the plate's edge, and the couple turns the plate (with any slide in y), so of a side's faces one further from the
      screw closes no later than one nearer: the arm past the window before or with the rebate's stop, so the stop
      takes no more than its area's share; on the lip side the groove's +x stop's face closes first, so it is taken
      under its side's whole force (`groove_face`, a bearing).
    - The +x stops (the -x ones are the far-end wall and the arm-side pad, far bigger), each under its end's x-bearing
      and, in that sign of the torque, its face's y-bearing (the ear on its +x stop pairs with the arm past the screw,
      the lip on its own with the lip side past it): the groove's, a plug of the wall held on three planes (the
      groove's floor, top and hinge face run on to the hub slot), shears out on them under the x-load; its y-load
      presses it into the wall behind it, a bearing. The rebate's is the end of the bar under the plug window
      (`stub_root`): the ear's end's x-load and the ear's crush ribs' standing preload on its face, at full flow
      pressure (unrelaxed: `Stub.preload`), go part into its root, part along the bar, by their stiffnesses
      (`Stub.share`); its root under its share of them and its face's y-bearing, in shear and bending
      (`stub_stress`), and, the share being a hand stiffness model, under all of them too (`Stop.bound`; the ribs crush
      BELLY_EAR_CRUSH, light, so it holds). Each is judged by von Mises across the layers. The bar takes the x-loads
      whole along the layers, and its own face's y-bearing in bending (`bar_stress`), against the allowable along them.
    - The screw's clamp friction alone, which acts at the ear only (the +y edge), is set beside them.
    The neck, past the span, isn't anchored."""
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
    allowable = loads.allowable_mpa("LC3", along=True)
    across = loads.allowable_mpa("LC3", along=False)

    def bearing(where: str, mm2: float, n: float = edge) -> Bearing:
        return Bearing(where, mm2, n / mm2)
    ends = (bearing("lip -x end", _end_bearing(seat.x0, -1.0, 0.0)),
            bearing("lip +x end", _end_bearing(seat.x1, 1.0, 0.0)),
            bearing("ear -x end", _end_bearing(seat.rebate[0] + c, -1.0, c)),
            bearing("ear +x end", _end_bearing(seat.rebate[1] - c, 1.0, c)))
    # the couple: the lip's bearing (its part in the groove) and the ear's (on the arm's end) apart in y
    yl = seat.groove_floor + c
    lever_y = (seat.arm_y + seat.out_y) / 2 - (yl + seat.wall_y) / 2
    couple = edge * lever_y
    floor = (seat.hinge - seat.groove_floor, seat.key_top)                # the groove's floor, z
    key = _overlap((seat.hinge - yl, seat.z_top), floor)
    low = (_overlap((seat.hinge - yl, seat.groove_top - P.BELLY_LIP_PLAY), floor)
           + _overlap((seat.hinge - (seat.wall_y + c), seat.z_top), (seat.groove_top, seat.z_top)))
    wall = _overlap((seat.hinge - (seat.wall_y + c), seat.z_top), (seat.z_under, seat.z_top))  # past the groove
    groove_stop = f"groove's +x stop ({seat.stops[0] - seat.x1:g} mm before the hub slot)"
    lip_faces = [YFace(w, x0, x1, (x1 - x0) * h, (x0 + x1) / 2) for w, x0, x1, h in (
        ("the keys", seat.x0, seat.low[0] - c, key), ("the lip", seat.low[0] - c, seat.low[1] + c, low),
        ("the keys", seat.low[1] + c, seat.x1, key), (f"the {groove_stop}", seat.x1, seat.stops[0], wall))]
    xs, far = seat.insert[0], 2 * P.FEMUR_LEN
    couples = []
    for where, lip_x, arm_x in (("the lip side past the screw, the pad short of it", (xs, far), (-far, xs)),
                                ("the lip side short of the screw, the arm past it", (-far, xs), (xs, far))):
        (al, xl, pl), (aa, xa, pa) = _patch(lip_faces, *lip_x), _patch(list(arm_faces()), *arm_x)
        n = couple / abs(xl - xa)
        shares: dict[str, float] = {}
        for w, f in [(w, n * a / al) for w, a in pl] + [(w, n * a / aa) for w, a in pa]:
            shares[w] = shares.get(w, 0.0) + f
        couples.append(Couple(where, abs(xl - xa), n, bearing("lip side", al, n), bearing("arm side", aa, n),
                              tuple(shares.items())))
    depth = seat.wall_y - seat.groove_floor
    groove = (seat.stops[0] - seat.x1) * ((seat.key_top - (seat.hinge - seat.groove_floor)) + depth
                                          + depth * math.sqrt(2))      # its shear planes: floor, top, hinge face
    fy_groove = couples[0].newtons                         # its face closes first: its side's whole y-bearing
    groove_face = bearing(f"the {groove_stop}'s face", (seat.stops[0] - seat.x1) * wall, fy_groove)
    tau = edge / groove                                                    # its y-load bears into the wall behind it
    shares = dict(couples[1].shares)
    fy_rebate, stub = shares[f"the {_rebate_stop()}"], stub_root()
    bar = Bearing(_BAR, stub.bar_mm2, bar_stress(edge, shares[_BAR], stub.preload))
    stops = (Stop(groove_stop, edge, fy_groove, 0.0, groove, tau, 0.0, math.sqrt(3) * tau, math.sqrt(3) * tau),
             Stop(_rebate_stop(), edge, fy_rebate, stub.preload, stub.lx * stub.ly,
                  *stub_stress(edge, fy_rebate, stub.preload),
                  stub_stress(edge, fy_rebate, stub.preload, shared=False)[2]))
    return Retention(name, t, area, q, span, edge, ends, stops, groove_face, bar, lever_y, couple, tuple(couples),
                     P.BELLY_SCREW_PRELOAD_N * P.BELLY_FRICTION, allowable, across)
