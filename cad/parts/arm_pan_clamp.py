"""The turntable's clamp ring (spec 5.4, R8, R13): a printed ring over the upper bearing's inner race, round the hub's
top (cad.parts.arm_pan_hub). The new bracket's flange stops on the hub's top face, the hard stop. The ring's top lies
TT_CLAMP_GAP under that face, and radial crush ribs on it (cad.parts.crush_rib's form, the repo's CRUSH_RIB_H) stand
FIT_CRUSH proud of it. The flange flattens them on the hub's bolts, and their flow force is the upper race's clamp.
No fasteners of its own.

The clamp: TT_CLAMP_RIB_DEG's six ribs at CRUSH_RIB_FLOW_MPA on their crushed area (`clamp_n`), about 100 N in all, an
estimate before creep relaxes it. A flat ring standing FIT_CRUSH proud would take kN to flatten (its 1.35 mm foot
alone, 177 mm^2, flows at about 9 kN), more than three M3s give. The flange would then bear on the ring instead of the
hub, and the bolts' tension would load the bearings through the upper race.

Arm frame (cad.turntable.ARM_FRAME); heights below are torso z.
- Bore TT_CLAMP_BORE_D: FIT_SLIP over the hub's seat.
- Foot, TT_RUN_CLEAR tall, on the inner race's face from the bore out to TT_RACE_FACE_D (43), the inner ring's
  abutment (R17): the 2RS seal lies outside it. The land is unverified: measure the inner ring's shoulder on the
  bearings in hand. Past the foot the ring stands TT_RUN_CLEAR or more over the bearing's face, seal and outer ring
  alike: it steps out at 45 deg to TT_CLAMP_D at its top face, clear of the outer race and the housing's top by
  TT_RUN_CLEAR or more.

The part's exceptions to MIN_WALL are both R17's (the second ruled R19):
- the foot, (TT_RACE_FACE_D - TT_CLAMP_BORE_D) / 2 = 1.35 mm wide. It is narrow because the hub is inside it and the
  seal outside, with only the inner ring's land between;
- the ring's top face, (TT_CLAMP_D - TT_CLAMP_BORE_D) / 2 = 2.85, 0.15 under MIN_WALL. The step from the 43 mm foot at
  PRINT_OVERHANG_DEG reaches only 46.0 in the 1.5 mm from TT_RUN_CLEAR over the race to the top face, which is set by
  the hub's top less TT_CLAMP_GAP.
Both stand because the ring carries only the ribs' clamp, about 100 N, in compression.

Print pose: foot down. The step's face overhangs at PRINT_OVERHANG_DEG, and the ribs' flanks face up. The bore has
no bed chamfer: it is a slip fit, not a press, and a chamfer there would eat the foot's narrow bearing face.
"""
from __future__ import annotations

import functools
import math

from build123d import Align, Cone, Location, Part, Plane

from cad import params as P
from cad.part import BuiltPart
from cad.parts import crush_rib
from cad.parts.femur import _OVER, _zcyl


def _pan_z() -> float:
    """The arm frame's origin, torso z."""
    return P.BODY_TOP_Z + P.ARM_BASE_PAN_Z


def ribs() -> list[crush_rib.Rib]:
    """The clamp ring's crush ribs, arm frame: radial on its top face across its width (from the bore out), at
    TT_CLAMP_RIB_DEG, each standing across TT_CLAMP_GAP to the hub's top and FIT_CRUSH past it."""
    z = P.TT_HUB_TOP_Z - P.TT_CLAMP_GAP - _pan_z()
    r0, r1 = P.TT_CLAMP_BORE_D / 2, P.TT_CLAMP_D / 2
    out = []
    for a in P.TT_CLAMP_RIB_DEG:
        c, s = math.cos(math.radians(a)), math.sin(math.radians(a))
        plane = Plane(origin=(r0 * c, r0 * s, z), x_dir=(c, s, 0.0), z_dir=(0.0, 0.0, 1.0))
        out.append(crush_rib.Rib(f"clamp rib {a:g}", plane, r1 - r0, gap=P.TT_CLAMP_GAP, crush=P.FIT_CRUSH))
    return out


def clamp_n() -> float:
    """N, the upper race's clamp: the ribs' standing preload once the flange has flattened them (crush_rib.preload)."""
    return sum(crush_rib.preload(r) for r in ribs())


@functools.cache
def build() -> BuiltPart:
    pz = _pan_z()
    z_race = P.TT_BEARING_Z[1] + P.BEARING_6808[2] - pz      # the upper inner race's top: the foot's underside
    z_step = z_race + P.TT_RUN_CLEAR                          # over the outer race's (and the housing's) top
    z_top = P.TT_HUB_TOP_Z - P.TT_CLAMP_GAP - pz
    r_foot, r_out = P.TT_RACE_FACE_D / 2, P.TT_CLAMP_D / 2
    rise = min(r_out - r_foot, z_top - z_step)                # the 45 deg step: at TT_RACE_FACE_D 43, it is the top's

    solid = _zcyl(r_foot, z_race, z_step)
    solid += Cone(r_foot, r_foot + rise, rise, align=(Align.CENTER, Align.CENTER, Align.MIN)).moved(
        Location((0, 0, z_step)))
    if z_top - z_step - rise > _OVER:
        solid += _zcyl(r_out, z_step + rise, z_top)
    for r in ribs():
        solid += crush_rib.solid(r)
    solid -= _zcyl(P.TT_CLAMP_BORE_D / 2, z_race - _OVER, z_top + P.CRUSH_RIB_H + _OVER)

    solid = Part(solid.wrapped)
    bb = solid.bounding_box()
    return BuiltPart(
        name="arm_pan_clamp", solid=solid, material=P.ARM_MATERIAL, print_class="link",
        print_location=Location((-bb.min.X, -bb.min.Y, -bb.min.Z)),             # foot down
        datums={"pan_output": Location(), "race_upper": Location((0.0, 0.0, z_race))},   # the upper inner race's top
        screws=[], nuts=0, nut_pockets=[])
