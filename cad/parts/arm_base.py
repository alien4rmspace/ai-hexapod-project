"""Arm base: the SO-101's pan STS3215 on the arm pad (spec D2), with cad.parts.arm_base_collar round its output end.

Torso (body) frame. The pan servo stands output up on the pan axis over the pad centre, its horn face on the
official shoulder frame (the pan output, cad.arm.pan_output, ARM_BASE_PAN_Z over the pad) and its far end toward the
rear (cad.arm.pan_servo_location: the official sts3215_03a_v1 pose on the base body). Servo x below is the arm's -x.
- Flange (ARM_BASE_FLANGE_T) on the pad's top face, from the arm keep-out's rear edge (ARM_BASE_REAR_X) to
  ARM_PAD_HALF ahead of the pad centre and ARM_PAD_HALF either side: four M3 down through it into the pad's nuts
  (body_top.arm_holes, `pad_holes`), heads counterbored flush. All of it lies under the shoulder bracket's swept
  lower arm, which ARM_BASE_PAN_Z keeps ARM_SWEEP_CLEAR over it (cad.arm's sweep).
- Tower behind the servo's far end, from ARM_TOWER_FRONT behind the pan axis to the rear face, inside the bracket's
  open side over the whole pan range. It seats the far end's flat underside (servo x past ARM_PAN_SEAT_X +
  SERVO_CLEAR, at the bottom case holes' mouths) and steps down SERVO_CLEAR under the bottom cover ahead of it. The
  two far-end bottom case screws (R13: the supplied self-tappers, not in the BOM) come up through it from the
  flange's underside, their heads SERVO_SCREW_GRIP under the seat in counterbores: they go in before the base goes on
  the pad. Its side walls rise beside the servo, and its rear wall behind it, to the collar's underside
  (ARM_COLLAR_Z[0]), SERVO_CLEAR off the housing (ARM_PAN_HOUSING).
- Crush ribs on those walls (G1, `ribs`, cad.parts.crush_rib): two on each side wall (ARM_TOWER_RIB_X) and four on the
  rear wall beside the bus lead's slot (ARM_TOWER_RIB_Y), from the tower's top (their lead-in, CRUSH_RIB_LEAD) down to
  ARM_PAN_BOTTOM_CHAMFER above the seat (below it the housing's chamfer stands clear of them), standing FIT_CRUSH into
  the housing's flat faces. The servo flattens them going in, so its far end is held with no play
  and the arm's tipping goes into the walls, not into the two self-tappers. A named MIN_WALL exception (G1):
  CRUSH_RIB_W across, crushed by design.
- The collar's two through-bolts (M3, heads on the collar's top, ARM_COLLAR_BOLT_Y either side) come down the side
  walls into side-loaded nut slots below the step, so the nuts' walls clear the servo; the slots' channels open out
  of the rear face.
- The pan servo's bus lead lays in a slot (BUS_CABLE_W) along the tower's middle, open at its top and out of the
  rear face toward the arm's URT-2 on the deck: the lead plugs into the servo's underside and lays in, then the servo
  goes on and closes the slot's top, and the collar over it. Off its plug the lead turns toward the tower
  (BUS_LEAD_BEND_R) and runs over the flange to the slot's mouth, then along the slot's floor (cad.arm.pan_lead_route:
  the shoulder sweep holds it ARM_SWEEP_CLEAR off the shoulder link).
Print pose: on the flange; the counterbores' and nut slots' roofs are short bridges, and so are the ribs' lower ends:
CRUSH_RIB_H ledges. The ribs' lead-ins face up.
"""
from __future__ import annotations

import functools

from build123d import Location, Part, Plane

from cad import arm
from cad import params as P
from cad.fasteners import NutSlot, clearance_hole, counterbore, nut_slot, screw_length
from cad.part import BuiltPart, Probe, ring
from cad.parts import body_top, crush_rib
from cad.parts.coxa_bracket import _zcyl
from cad.parts.femur import _EPS, _OVER, _at, _box


def pad_holes() -> list[tuple[float, float]]:
    """The flange's holes (body x, y): the arm pad's, body_top.arm_holes."""
    return list(body_top.arm_holes())


def case_screws() -> list[tuple[float, float, float]]:
    """The pan servo's case holes the tower uses (servo frame): the far-end pair on its underside."""
    bottom = [h for h in P.STS3215_GEOM.case_holes if h[2] < -P.STS3215_GEOM.body[2] / 2]
    far = max(h[0] for h in bottom)
    return [h for h in bottom if h[0] == far]


def tower_x() -> tuple[float, float]:
    """The tower's servo x span: ARM_TOWER_FRONT to the base's rear face."""
    return P.ARM_TOWER_FRONT, P.ARM_PAD_X - P.ARM_BASE_REAR_X


def _arm_z(pan_z: float, z: float) -> float:
    """Arm frame z (on the pan output) as body z."""
    return arm.pan_output(pan_z).position.Z + z


def _step_z(pan_z: float) -> float:
    """The tower's top under the servo's bottom cover (body z): ARM_PAN_COVER_DEPTH + SERVO_CLEAR under the housing."""
    return _at(arm.pan_servo_location(pan_z), 0, 0, -P.ARM_PAN_COVER_DEPTH - P.SERVO_CLEAR).Z


def _seat_z(pan_z: float) -> float:
    """The seat (body z): the servo's far-end underside, at its bottom case holes' mouths."""
    return _at(arm.pan_servo_location(pan_z), 0, 0, case_screws()[0][2]).Z


def ribs(pan_z: float) -> list[crush_rib.Rib]:
    """The tower's crush ribs (G1, cad.parts.crush_rib), on the pocket's walls round the servo's far end: two on each
    side wall at ARM_TOWER_RIB_X (servo x) and four on the rear wall at ARM_TOWER_RIB_Y, beside the bus lead's slot.
    Each runs from the tower's top, where the servo enters (the lead-in), down to ARM_PAN_BOTTOM_CHAMFER above the
    seat: the housing's faces are flat only from there up."""
    top, end = _arm_z(pan_z, P.ARM_COLLAR_Z[0]), _seat_z(pan_z) + P.ARM_PAN_BOTTOM_CHAMFER
    down, side = (0, 0, -1), P.ARM_PAN_HOUSING[1] + P.SERVO_CLEAR   # side: the side walls' faces (y +-)
    rear = P.ARM_PAD_X - P.ARM_PAN_HOUSING[0] - P.SERVO_CLEAR       # the rear wall's face (body x); the servo is ahead
    out = [crush_rib.Rib(f"arm_base {face} x {x:g}",
                         Plane(origin=(P.ARM_PAD_X - x, s * side, top), x_dir=down, z_dir=(0, -s, 0)), top - end)
           for s, face in ((1, "+y"), (-1, "-y")) for x in P.ARM_TOWER_RIB_X]
    out += [crush_rib.Rib(f"arm_base rear y {y:+g}", Plane(origin=(rear, y, top), x_dir=down, z_dir=(1, 0, 0)),
                          top - end) for y in P.ARM_TOWER_RIB_Y]
    return out


def collar_bolts(pan_z: float | None = None) -> list[NutSlot]:
    """The collar bolts' nut slots (cad.fasteners.NutSlot, body frame), one each side: in the side walls midway along
    the tower, their walls' tops (M3_NUT_WALL over the nut) on the step's level, so the walls reach in under the
    servo's footprint clear of it; their channels open out of the rear face."""
    pan_z = arm._pan_z(pan_z)
    x0, x1 = tower_x()
    x = P.ARM_PAD_X - (x0 + x1) / 2
    z = _step_z(pan_z) - P.M3_NUT_WALL - P.M3_NUT_DEPTH
    return [NutSlot(Plane(origin=(x, s * P.ARM_COLLAR_BOLT_Y, z), x_dir=(-1, 0, 0), z_dir=(0, 0, 1)))
            for s in (1, -1)]


def collar_bolt_grip() -> float:
    """The collar bolt's grip: the collar's top (its head) down to its nut's bearing face (the slot's top face)."""
    bearing = _step_z(0.0) - _arm_z(0.0, 0.0) - P.M3_NUT_WALL     # arm z
    return P.ARM_COLLAR_Z[1] - bearing


@functools.lru_cache(maxsize=16)
def make(pan_z: float) -> BuiltPart:
    """The base for the pan output pan_z over the pad (build(): ARM_BASE_PAN_Z)."""
    servo = arm.pan_servo_location(pan_z)
    far, half = P.ARM_PAN_HOUSING
    pocket = half + P.SERVO_CLEAR
    z0, z1 = P.BODY_TOP_Z, P.BODY_TOP_Z + P.ARM_BASE_FLANGE_T
    top = _arm_z(pan_z, P.ARM_COLLAR_Z[0])
    mouth = _seat_z(pan_z)                                          # the seat: the far end's underside
    sx0, sx1 = tower_x()
    tx0, tx1 = P.ARM_PAD_X - sx1, P.ARM_PAD_X - sx0                 # body x of the tower's rear and front faces
    wall = P.ARM_COLLAR_BOLT_Y + P.M3_NUT_AF / 2 + P.M3_NUT_WALL    # the side walls' outer faces (y +-)
    slots = collar_bolts(pan_z)
    if slots[0].position.Z - P.M3_NUT_WALL < z0 or mouth - P.SERVO_SCREW_GRIP < z1:
        raise ValueError(f"pan z {pan_z:g}: too low for the tower's nut slots and case-screw counterbores")

    a = P.ARM_PAD_HALF
    solid = _box(P.ARM_BASE_REAR_X, P.ARM_PAD_X + a, -a, a, z0, z1)
    solid += _box(tx0, tx1, -wall, wall, z1 - _EPS, top)
    # the servo's pocket: SERVO_CLEAR round the housing down to the seat, and under the cover to the step
    px = P.ARM_PAD_X - far - P.SERVO_CLEAR
    solid -= _box(px, tx1 + _OVER, -pocket, pocket, mouth, top + _OVER)
    solid -= _box(P.ARM_PAD_X - P.ARM_PAN_SEAT_X - P.SERVO_CLEAR, tx1 + _OVER, -pocket, pocket, _step_z(pan_z),
                  top + _OVER)
    # the crush ribs on its walls (G1), before the cuts below: one of those cutting into a rib would show in its volume
    for r in ribs(pan_z):
        solid += crush_rib.solid(r)
    # the bus lead's lay-in slot, along the middle and out of the rear face
    c = P.BUS_CABLE_W / 2
    solid -= _box(tx0 - _OVER, tx1 + _OVER, -c, c, z1, top + _OVER)
    # the far-end case screws, up from the flange's underside
    for h in case_screws():
        p = _at(servo, *h)
        solid -= _zcyl(P.SERVO_SCREW_CLEAR / 2, z0 - _OVER, p.Z + _EPS, p.X, p.Y)
        solid -= _zcyl(P.SERVO_SCREW_CBORE_D / 2, z0 - _OVER, p.Z - P.SERVO_SCREW_GRIP, p.X, p.Y)
    # the pad's four M3, heads counterbored flush into the flange
    for x, y in pad_holes():
        solid -= clearance_hole(P.ARM_BASE_FLANGE_T + 2 * _OVER).moved(Location((x, y, z0 - _OVER)))
        solid -= counterbore(P.M3_HEAD_H + _OVER).moved(Location((x, y, z1 - P.M3_HEAD_H)))
    # the collar's two through-bolts: their nut slots, and their holes from the tower's top past the screw's end
    bolt = screw_length(collar_bolt_grip())
    for slot in slots:
        o = slot.position
        solid -= nut_slot(o.X - P.ARM_BASE_REAR_X + _OVER).moved(slot)
        end = top + (P.ARM_COLLAR_Z[1] - P.ARM_COLLAR_Z[0]) - bolt - _OVER
        solid -= _zcyl(P.M3_CLEAR / 2, end, top + _OVER, o.X, o.Y)
    solid = Part(solid.wrapped)

    bb = solid.bounding_box()
    pad_grip = P.ARM_BASE_FLANGE_T - P.M3_HEAD_H + P.ARM_PAD_T - P.M3_NUT_DEPTH   # flange under head, pad on the nut
    return BuiltPart(
        name="arm_base", solid=solid, material="PETG", print_class="frame",
        print_location=Location((-bb.min.X, -bb.min.Y, -bb.min.Z)),
        datums={"pan_servo": servo, "pan_output": arm.pan_output(pan_z)},
        screws=[screw_length(pad_grip)] * len(pad_holes()) + [bolt] * len(slots), nuts=len(slots),
        nut_pockets=list(slots),
    )


def build() -> BuiltPart:
    return make(P.ARM_BASE_PAN_Z)


_PROBE_IN = 0.25      # wall probes sit this far inside the wall they check (not a part dimension)


def wall_probes() -> list[Probe]:
    """MIN_WALL round the case screws' counterbores, the collar bolts' holes in the side walls and the pad screws'
    counterbores (material probes MIN_WALL less _PROBE_IN out), each hole open on its axis."""
    part, pan_z = build(), P.ARM_BASE_PAN_Z
    servo = part.datums["pan_servo"]
    out = []
    z0, z1 = P.BODY_TOP_Z, P.BODY_TOP_Z + P.ARM_BASE_FLANGE_T
    for h in case_screws():
        p = _at(servo, *h)
        c = Location((p.X, p.Y, (z0 + p.Z - P.SERVO_SCREW_GRIP) / 2))
        out += ring(f"case screw counterbore y {p.Y:+.2f}", c, P.SERVO_SCREW_CBORE_D / 2 + P.MIN_WALL - _PROBE_IN)
        out.append(Probe(f"case screw counterbore y {p.Y:+.2f} open", c.position, False))
    top = _arm_z(pan_z, P.ARM_COLLAR_Z[0])
    for slot in collar_bolts(pan_z):
        o = slot.position
        c = Location((o.X, o.Y, (top + o.Z + P.M3_NUT_DEPTH + P.M3_NUT_WALL) / 2))
        out += ring(f"collar bolt y {o.Y:+.1f}", c, P.M3_CLEAR / 2 + P.MIN_WALL - _PROBE_IN)
        out.append(Probe(f"collar bolt y {o.Y:+.1f} open", c.position, False))
    for x, y in pad_holes():
        c = Location((x, y, z1 - P.M3_HEAD_H / 2))
        out += ring(f"pad screw ({x:g}, {y:g})", c, (P.M3_HEAD_D + P.FIT_SLIP) / 2 + P.MIN_WALL - _PROBE_IN)
        out.append(Probe(f"pad screw ({x:g}, {y:g}) open", c.position, False))
    return out
