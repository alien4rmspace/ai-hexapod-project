"""The turntable unit's servo carrier (spec 5.3, rulings R5): it sits in the arm pad's window and hangs the pan STS3215,
output up on the pan axis, under the housing's flange (cad.parts.arm_pan_housing).

Built in the servo's frame (cad.turntable.servo_location: x to the far end, z 0 on the housing's top; the layout is
cad.turntable.carrier_layout) and placed in the arm frame (cad.turntable.ARM_FRAME) by the `servo` datum.
- Holds the servo by its far pair of top case screws only (R5: STS3215_GEOM.case_holes[2:4], the supplied self-tappers,
  R13), as the coxa servos hang from the top plate: a pad round each bears on the top's shoulder (z -1.1) outside the
  raised strip (TT_SERVO_STRIP_HALF_W), under a plate MIN_WALL thick, SERVO_CLEAR over the strip. The screws go in from
  above, their heads SERVO_SCREW_GRIP over the shoulder in counterbores. The near pair's heads would sit in the
  coupling's room; nothing of the carrier enters it, less TT_RUN_CLEAR (the plate stops at that radius round the horn,
  the side walls at the pad's top face inside it and ahead of the axis).
- Side walls (MIN_WALL) SERVO_CLEAR off the housing's flat sides, from its output end to the rear face, down to the
  lugs' underside; two crush ribs on each (TT_CARRIER_RIB_X, cad.parts.crush_rib, FIT_CRUSH into the flats), from the
  walls' lower edge (their lead-in, where the servo comes up into the carrier) to CRADLE_RIB_Z, so the case can't rock
  on its two screws under the pan's torque. No wall across the output end: the bare servo passes the window there.
- A rear block behind the far end, SERVO_CLEAR off it, from the walls' foot to the plate, with the leads' slot
  (BUS_CABLE_W) up through it on the servo's centre plane: both bus leads come off their plugs under the servo, run back
  under it and up the slot, out above the flange (cad.turntable.lead_route).
- A lug outside each wall at the rear, its top on the flange's underside: an M3 (TT_CARRIER_SCREW) up through it from
  below into a nut in the flange (TT_CARRIER_BOLT), its head on the lug's underside.
- The rear face is the torso plane x = TT_CARRIER_REAR_X, FIT_SLIP ahead of the window's rear edge.
The servo's fit (fit_problems: the ribs, SERVO_CLEAR, the pads) is the build's hard row cad.checks.TT_CARRIER_ROW.
Print pose: on the rear face (torso -x down). Everything rises from it or faces up; the ribs, lying down on walls the
servo's yaw tilts, skew TT_RIB_SKEW toward print-up; the holes across the print are under PRINT_TEARDROP_MIN_D.
"""
from __future__ import annotations

import functools

from build123d import Location, Part, Plane, Shape

from cad import params as P
from cad import turntable, vendor_parts
from cad.fasteners import screw_length
from cad.part import BuiltPart
from cad.parts import crush_rib
from cad.parts.femur import _OVER, _box, _zcyl
from cad.paths import hits

_GAP_TOL = 1e-6      # mm: float noise on a measured gap (not a dimension)
_SEAT_PROBE = 0.05   # mm: the servo lifted this far toward the pads must meet them (they bear on it, as seated)


def servo_datum() -> Location:
    """The pan servo's frame in the arm frame (turntable.servo_location less arm.pan_output's offset)."""
    return Location((0.0, 0.0, P.TT_SERVO_TOP_Z - P.BODY_TOP_Z - P.ARM_BASE_PAN_Z),
                    (0.0, 0.0, 180.0 - P.TT_SERVO_YAW_DEG))


def _beyond() -> float:
    """A servo x past the rear face across the carrier's width: its pieces run out to it; the rear cut trims them."""
    lay = turntable.carrier_layout()
    return max(turntable.carrier_rear_x(y) for y in (-lay.lug_y, lay.lug_y)) + _OVER


def _rib_plane(x: float, s: float) -> Plane:
    """Servo frame: the rib at servo x on the side wall at sign s of y, its origin on the wall's inner face at the
    walls' lower edge (the lead-in), running up (+z), out of the wall toward the servo."""
    lay = turntable.carrier_layout()
    return Plane(origin=(x, s * lay.inner, lay.bottom), x_dir=(0, 0, 1), z_dir=(0, -s, 0))


def _to_arm(plane: Plane) -> Plane:
    """A servo-frame plane in the arm frame (servo_datum)."""
    loc = servo_datum()

    def turned(v):
        return (loc * Location(tuple(v))).position - loc.position

    return Plane(origin=(loc * Location(tuple(plane.origin))).position, x_dir=turned(plane.x_dir),
                 z_dir=turned(plane.z_dir))


def ribs() -> list[crush_rib.Rib]:
    """The side walls' crush ribs (G1), arm frame: two on each wall at TT_CARRIER_RIB_X, from the walls' lower edge
    (the lead-in, CRUSH_RIB_LEAD) up to CRADLE_RIB_Z, below the top's edge, on the housing's flat sides. Each skews
    TT_RIB_SKEW toward print-up (servo -x; the plane's y is -s servo x)."""
    lay = turntable.carrier_layout()
    return [crush_rib.Rib(f"arm_pan_carrier {face} x {x:g}", _to_arm(_rib_plane(x, s)), P.CRADLE_RIB_Z - lay.bottom,
                          skew=s * P.TT_RIB_SKEW)
            for s, face in ((1, "+y"), (-1, "-y")) for x in P.TT_CARRIER_RIB_X]


def _pads_servo() -> Part:
    """The far case screws' pads, servo frame: from MIN_WALL ahead of their counterbores back to the rear, on the top's
    shoulders (the top case holes' mouths) outside the raised strip, up to the plate."""
    lay = turntable.carrier_layout()
    x0 = P.STS3215_GEOM.case_holes[2][0] - P.SERVO_SCREW_CBORE_D / 2 - P.MIN_WALL
    z0 = P.STS3215_GEOM.case_holes[2][2]
    y0 = P.TT_SERVO_STRIP_HALF_W + P.SERVO_CLEAR
    return _box(x0, _beyond(), y0, lay.inner, z0, P.SERVO_CLEAR) + _box(x0, _beyond(), -lay.inner, -y0, z0,
                                                                         P.SERVO_CLEAR)


def screw_pads() -> Part:
    """The far case screws' pads (arm frame), where the carrier bears on the servo: the tests take them out of the
    SERVO_CLEAR check."""
    return Part(_pads_servo().moved(servo_datum()).wrapped)


def _servo(at: Location | None = None) -> Shape:
    """The pan servo's STEP (cad/vendor/STS3215_03a.step) at `at`, arm frame; seated (the `servo` datum) by default."""
    return vendor_parts.load("sts3215").solid.moved(build().datums["servo"] if at is None else at)


def _gap(servo: Shape) -> float:
    """The carrier less its crush ribs and its case screws' pads, to the servo, mm."""
    bare = build().solid - screw_pads()
    for r in ribs():
        bare = bare - crush_rib.solid(r)
    return bare.distance_to(servo)


@functools.cache
def servo_gap() -> float:
    """The seated servo's closest gap to the carrier less its ribs and pads (SERVO_CLEAR by design), mm."""
    return _gap(_servo())


def fit_problems(at: Location | None = None) -> list[str]:
    """The pan servo in the carrier, against its STEP, seated (its `servo` datum) or at `at` (arm frame), as the other
    servo holders' fit rows: the crush ribs crush it as designed and the carrier less its ribs clears it
    (crush_rib.crush_problems); the carrier less its ribs and its far case screws' pads stands SERVO_CLEAR or more off
    it; and the pads bear on its top's shoulders (R5), touching it, not in it. What fails, if anything. The ribs and
    pads are set against the STEP's measured housing, so checks.tt_carrier_row asks for the STEP first."""
    servo = _servo(at)
    out = crush_rib.crush_problems(ribs(), servo, build().solid)
    if (gap := servo_gap() if at is None else _gap(servo)) < P.SERVO_CLEAR - _GAP_TOL:
        out.append(f"the carrier less its ribs and pads: {gap:.3f} mm from the servo (SERVO_CLEAR {P.SERVO_CLEAR:g})")
    pads = screw_pads()
    if (v := hits(pads, servo)) >= P.CLEAR_VOL:
        out.append(f"the case screws' pads: {v:.3f} mm^3 in the servo (CLEAR_VOL {P.CLEAR_VOL:g})")
    elif hits(pads, servo.moved(Location((0.0, 0.0, _SEAT_PROBE)))) < P.CLEAR_VOL:
        out.append(f"the case screws' pads don't bear on the servo's shoulders: it can rise {_SEAT_PROBE:g} mm or "
                   "more")
    return out


def _rear_cut() -> Part:
    """Arm frame: everything behind the rear face (torso x TT_CARRIER_REAR_X)."""
    x = P.TT_CARRIER_REAR_X - P.ARM_PAD_X
    return _box(x - 100.0, x, -100.0, 100.0, -100.0, 100.0)


@functools.cache
def build() -> BuiltPart:
    lay = turntable.carrier_layout()
    back = _beyond()
    room = turntable.coupling_room().r + P.TT_RUN_CLEAR
    solid = _box(lay.near, back, lay.inner, lay.outer, lay.bottom, lay.top)                       # the side walls
    solid += _box(lay.near, back, -lay.outer, -lay.inner, lay.bottom, lay.top)
    solid += _box(0.0, back, -lay.outer, lay.outer, P.SERVO_CLEAR, lay.top)                       # the plate
    # out of the coupling's room (R5): nothing over the pad's top face inside its reach or ahead of the axis
    solid -= _zcyl(room, lay.cut, lay.top + _OVER)
    solid -= _box(lay.near - _OVER, 0.0, -lay.outer - _OVER, lay.outer + _OVER, lay.cut, lay.top + _OVER)
    solid += _pads_servo()
    solid += _box(lay.far, back, -lay.outer, lay.outer, lay.bottom, lay.top)                      # the rear block
    slot = P.BUS_CABLE_W / 2
    solid -= _box(lay.far - _OVER, back + _OVER, -slot, slot, lay.bottom - _OVER, P.SERVO_CLEAR)  # the leads' slot
    for s in (1, -1):                                                                              # the lugs
        solid += _box(lay.lug_x, back, s * lay.outer, s * lay.lug_y, lay.bottom, lay.cut)
    for x, y, z in P.STS3215_GEOM.case_holes[2:4]:                                                 # R5: the far pair
        solid -= _zcyl(P.SERVO_SCREW_CLEAR / 2, z - _OVER, lay.top + _OVER, x, y)
        solid -= _zcyl(P.SERVO_SCREW_CBORE_D / 2, z + P.SERVO_SCREW_GRIP, lay.top + _OVER, x, y)
    bx, by = P.TT_CARRIER_BOLT
    for s in (1, -1):
        solid -= _zcyl(P.M3_CLEAR / 2, lay.bottom - _OVER, lay.cut + _OVER, bx, s * by)
    solid = solid.moved(servo_datum())
    # up through the plate the slot ends ahead on a torso plane (at or ahead of the rear block's front face across it),
    # so its end prints as a flat bridge BUS_CABLE_W long, not a face the servo's yaw tips 5 deg past flat
    x_f = max(turntable.servo_to_torso(lay.far, s * slot)[0] for s in (1, -1)) - P.ARM_PAD_X
    notch = _box(lay.far - _OVER, back + _OVER, -slot, slot, P.SERVO_CLEAR - _OVER, lay.top + _OVER)
    solid -= notch.moved(servo_datum()) & _box(x_f - 100.0, x_f, -100.0, 100.0, -100.0, 100.0)
    for r in ribs():
        solid += crush_rib.solid(r)
    solid = Part((solid - _rear_cut()).wrapped)

    up = Location((0.0, 0.0, 0.0), (0.0, -90.0, 0.0))            # torso +x up: the rear face on the bed
    bb = solid.moved(up).bounding_box()
    nut_face = P.BODY_TOP_Z + P.TT_HOUSING_FLANGE_T - P.M3_NUT_DEPTH
    lug = lay.bottom + P.TT_SERVO_TOP_Z
    return BuiltPart(
        name="arm_pan_carrier", solid=solid, material=P.ARM_MATERIAL, print_class="link",
        print_location=Location((-bb.min.X, -bb.min.Y, -bb.min.Z)) * up,
        datums={"servo": servo_datum()},
        screws=[screw_length(nut_face - lug)] * 2, nuts=0, nut_pockets=[])
