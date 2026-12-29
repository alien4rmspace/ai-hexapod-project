"""The turntable unit's housing (spec 5.3): the fixed part that drops through the arm pad's window and bolts down by
its flange, holding the two 6808s' outer races, with the servo's carrier (cad.parts.arm_pan_carrier) hung under it.

Arm frame (cad.turntable.ARM_FRAME: origin on the pan output, torso axes); arm.pan_output() places it in the torso.
"Servo" x, y below are the pan servo's frame (cad.turntable.servo_location), turned 180 - TT_SERVO_YAW_DEG about the
pan axis.
- Flange (TT_HOUSING_FLANGE_T) on the pad's top face, its outline cad.turntable.flange_outline(): six M3s
  (TT_FLANGE_BOLTS) down through it into the pad's nuts, heads counterbored flush (R7: the precise grip, M3 x 12).
- Tube (TT_HOUSING_WALL) round two outer-race seats on the pan axis, each the race's OD + FIT_PRESS (R6, as
  fasteners.bearing_seat), the races TT_BEARING_Z apart. A ledge on the gap's side of each: under the upper race a flat
  ring at its bottom; over the lower race a 45 deg cone that meets its top outer corner (a flat ledge there would face
  the bed). Between them the bore is TT_LEDGE_D, so the ledges bear on the outer races alone. The lower race presses in
  from below, through the flange, the upper from the top; the upper seat's top is the housing's top. The lower seat's
  bore opens on the flange's underside, the bed face, where the first layer flares, and the lower race starts there
  and is pushed up 18.2 mm to its seat: its mouth has a TT_BED_CHAMFER 45 deg lead-in, as the hub's bed edge has (the
  final review's F3). It stands 4.2 mm off the flange's bolt holes at the closest, (90, +-33), and further off the
  carrier's holes and nut pockets (MIN_WALL 3).
- A throat through the flange for the carrier's top (its walls and plate, which rise above the pad's top face round
  the servo), FIT_SLIP round it: the bore, and behind the axis a band the carrier's width, out through the flange's
  rear edge. Where the band crosses the tube it is a doorway under a 45 deg hip roof, its eaves FIT_SLIP over the
  carrier's plate, so the tube's rear prints without support.
- Two nut pockets (M3_NUT_DEPTH, open on the flange's top) for the carrier's M3s (TT_CARRIER_BOLT), which come up from
  below through the carrier's lugs; their flats face the throat, their walls 0.4 outside it.
Print pose: on the flange, everything over it at 45 deg or steeper; the nut pockets and counterbores open upward.
"""
from __future__ import annotations

import functools
import math

from build123d import Align, Cone, Location, Part, Plane, Polygon, extrude

from cad import params as P
from cad import turntable
from cad.fasteners import clearance_hole, counterbore, nut_pocket, screw_length
from cad.part import BuiltPart
from cad.parts.femur import _OVER, _box, _zcyl


def _pan_z() -> float:
    """The arm frame's origin, torso z."""
    return P.BODY_TOP_Z + P.ARM_BASE_PAN_Z


def _servo_axes() -> Location:
    """The servo frame's turn about the pan axis, in the arm frame (no offset)."""
    return Location((0.0, 0.0, 0.0), (0.0, 0.0, 180.0 - P.TT_SERVO_YAW_DEG))


def _plane_prism(pts: list[tuple[float, float]], plane: Plane, depth: float) -> Part:
    """A prism on a polygon drawn in `plane`'s x, y, `depth` along its normal."""
    face = Polygon(*pts, align=None).moved(plane.location)
    return Part(extrude(face, amount=depth, dir=plane.z_dir).wrapped)


def _prism(pts: list[tuple[float, float]], z0: float, z1: float) -> Part:
    """A vertical prism on a plan polygon (arm xy), z0..z1."""
    return _plane_prism(pts, Plane(origin=(0, 0, z0), x_dir=(1, 0, 0), z_dir=(0, 0, 1)), z1 - z0)


def _mouth(r: float, z0: float) -> Part:
    """Cutter for a TT_BED_CHAMFER 45 deg lead-in round a bore of radius r at its bottom edge z0 (the bed face): r +
    TT_BED_CHAMFER across at z0, back to r TT_BED_CHAMFER up. It runs _OVER past both ends, at 45 deg."""
    c = P.TT_BED_CHAMFER
    return Part(Cone(r + c + _OVER, r - _OVER, c + 2 * _OVER, align=(Align.CENTER, Align.CENTER, Align.MIN)).moved(
        Location((0.0, 0.0, z0 - _OVER))).wrapped)


def _throat(z0: float, z_top: float, r_out: float) -> Part:
    """The throat for the carrier's top, servo-aligned (x to the far end), z in the arm frame: the band behind the axis
    through the flange, outside the tube; and under the tube's hip roof, inside it."""
    lay = turntable.carrier_layout()
    half = lay.outer + P.FIT_SLIP
    eaves = lay.top + P.TT_SERVO_TOP_Z - _pan_z() + P.FIT_SLIP       # the roof's lowest edge, arm z
    far = max(math.hypot(x - P.ARM_PAD_X, y) for x, y in turntable.flange_outline()) + _OVER
    band = _box(0.0, far, -half, half, z0 - _OVER, z_top + _OVER) - _zcyl(r_out, z0 - _OVER, z_top + _OVER)
    low = z0 - _OVER
    # the roof: z <= eaves + (half - |y|) (a gable along x) and z <= eaves + (r_out - x) (its hip, rising inward from
    # the tube's outer face), both 45 deg
    gable = _plane_prism([(-half, low), (half, low), (half, eaves), (0.0, eaves + half), (-half, eaves)],
                         Plane(origin=(0, 0, 0), x_dir=(0, 1, 0), z_dir=(1, 0, 0)), r_out + _OVER)
    hip = _plane_prism([(0.0, low), (eaves + r_out - low, low), (0.0, eaves + r_out)],
                       Plane(origin=(0, half + _OVER, 0), x_dir=(1, 0, 0), z_dir=(0, -1, 0)), 2 * (half + _OVER))
    return Part((band + (gable & hip)).wrapped)


@functools.cache
def build() -> BuiltPart:
    pz = _pan_z()
    z0 = P.BODY_TOP_Z - pz                                    # the flange's underside, arm z
    z_top = z0 + P.TT_HOUSING_FLANGE_T                        # its top
    d, D, w = P.BEARING_6808
    bore = (D + P.FIT_PRESS) / 2
    r_out = bore + P.TT_HOUSING_WALL
    lo, up = (z - pz for z in P.TT_BEARING_Z)                 # the races' bottoms
    top = up + w                                              # the upper seat's top: the housing's
    ledge = P.TT_LEDGE_D / 2
    cone_z = lo + w - P.FIT_PRESS / 2                         # the cone leaves the bore: through the race's top corner

    flange = _prism([(x - P.ARM_PAD_X, y) for x, y in turntable.flange_outline()], z0, z_top)
    solid = flange + _zcyl(r_out, z0, top)
    solid -= _zcyl(bore, z0 - _OVER, cone_z)                                      # the lower seat, open below
    solid -= _mouth(bore, z0)                                                     # its lead-in, on the bed face
    solid -= Cone(bore, ledge, bore - ledge, align=(Align.CENTER, Align.CENTER, Align.MIN)).moved(
        Location((0, 0, cone_z)))                                                 # the lower ledge, 45 deg
    solid -= _zcyl(ledge, cone_z, up)                                             # between the ledges
    solid -= _zcyl(bore, up, top + _OVER)                                         # the upper seat, open above
    solid -= _throat(z0, z_top, r_out).moved(_servo_axes())

    grip = P.TT_HOUSING_FLANGE_T - P.M3_HEAD_H + P.ARM_PAD_T - P.M3_NUT_DEPTH    # R7: head to the pad's nut
    for x, y in turntable.flange_bolts():
        at = Location((x - P.ARM_PAD_X, y, z0 - _OVER))
        solid -= clearance_hole(P.TT_HOUSING_FLANGE_T + 2 * _OVER).moved(at)
        solid -= counterbore(P.M3_HEAD_H + _OVER).moved(Location((x - P.ARM_PAD_X, y, z_top - P.M3_HEAD_H)))
    pockets = []
    for x, y in turntable.carrier_bolts():
        # origin on the flange's top, +z down into the pocket, its x (flats square to it) across the throat (servo y)
        loc = (Location((x - P.ARM_PAD_X, y, z_top)) * Location((0, 0, 0), (0, 0, 270.0 - P.TT_SERVO_YAW_DEG))
               * Location((0, 0, 0), (180, 0, 0)))
        solid -= nut_pocket().moved(loc)
        solid -= clearance_hole(P.TT_HOUSING_FLANGE_T + _OVER).moved(Location((x - P.ARM_PAD_X, y, z0 - _OVER)))
        pockets.append(loc)

    solid = Part(solid.wrapped)
    bb = solid.bounding_box()
    return BuiltPart(
        name="arm_pan_housing", solid=solid, material=P.ARM_MATERIAL, print_class="link",
        print_location=Location((-bb.min.X, -bb.min.Y, -bb.min.Z)),
        datums={"pan_output": Location(), "seat_lower": Location((0.0, 0.0, lo)),        # each outer race's bottom
                "seat_upper": Location((0.0, 0.0, up))},
        screws=[screw_length(grip)] * len(turntable.flange_bolts()), nuts=len(pockets), nut_pockets=pockets)
