"""The turntable's clamp ring (spec 5.4, R8): a printed ring over the upper bearing's inner race, round the hub's top
(cad.parts.arm_pan_hub). It stands FIT_CRUSH proud of the hub's top face, so the new bracket's flange squeezes it
onto the race on the hub's bolts. No fasteners of its own.

Arm frame (cad.turntable.ARM_FRAME); heights below are torso z.
- Bore TT_CLAMP_BORE_D: FIT_SLIP over the hub's seat.
- Foot, TT_RUN_CLEAR tall, on the inner race's face from the bore out to TT_RACE_FACE_D. That is TT_RUN_CLEAR inside
  the outer ring, which doesn't turn. At the outer race's top it steps out to TT_CLAMP_D (MIN_WALL round the bore),
  TT_RUN_CLEAR over the outer race and the housing's top, up to TT_CLAMP_T + FIT_CRUSH over the race.

The foot is the part's one exception to MIN_WALL: (TT_RACE_FACE_D - TT_CLAMP_BORE_D) / 2 = 1.95 mm wide. Inside it is
the hub, outside it the outer ring, and only the inner race's face lies between, less the running clearance. Over the
outer race the ring widens to MIN_WALL.

Print pose: upside down, on its top face, so the step faces up. The bore's bed edge has a TT_BED_CHAMFER lead-in, so
the first layer's flare stays off the slip fit.
"""
from __future__ import annotations

import functools

from build123d import Align, Cone, Location, Part

from cad import params as P
from cad.part import BuiltPart
from cad.parts.femur import _OVER, _zcyl


def _pan_z() -> float:
    """The arm frame's origin, torso z."""
    return P.BODY_TOP_Z + P.ARM_BASE_PAN_Z


@functools.cache
def build() -> BuiltPart:
    pz = _pan_z()
    z_race = P.TT_BEARING_Z[1] + P.BEARING_6808[2] - pz      # the upper inner race's top: the foot's underside
    z_step = z_race + P.TT_RUN_CLEAR                          # over the outer race's (and the housing's) top
    z_top = P.TT_HUB_TOP_Z + P.FIT_CRUSH - pz
    r_bore, c = P.TT_CLAMP_BORE_D / 2, P.TT_BED_CHAMFER

    solid = _zcyl(P.TT_RACE_FACE_D / 2, z_race, z_step) + _zcyl(P.TT_CLAMP_D / 2, z_step, z_top)
    solid -= _zcyl(r_bore, z_race - _OVER, z_top + _OVER)
    solid -= Cone(r_bore, r_bore + c + _OVER, c + _OVER, align=(Align.CENTER, Align.CENTER, Align.MIN)).moved(
        Location((0.0, 0.0, z_top - c)))                     # the bed edge's lead-in

    solid = Part(solid.wrapped)
    flip = Location((0.0, 0.0, 0.0), (180.0, 0.0, 0.0))       # upside down: the top face on the bed
    bb = solid.moved(flip).bounding_box()
    return BuiltPart(
        name="arm_pan_clamp", solid=solid, material="PETG", print_class="link",
        print_location=Location((-bb.min.X, -bb.min.Y, -bb.min.Z)) * flip,
        datums={"pan_output": Location(), "race_upper": Location((0.0, 0.0, z_race))},   # the upper inner race's top
        screws=[], nuts=0, nut_pockets=[])
