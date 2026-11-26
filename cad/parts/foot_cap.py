"""TPU foot cap on the tibia's spigot, built in the tibia frame.

A sleeve of radius FOOT_R from the tibia's shoulder down to the foot centre, closed by a
hemispherical tip of radius FOOT_R centred on it (the sim's foot sphere). Its socket is the
tibia's spigot grown by FIT_PRESS (diametral; `tibia.spigot_solid`), so it presses on and its rim
butts on the shoulder; TPU walls are FOOT_R - TIBIA_SPIGOT_R - FIT_PRESS / 2 = 2.9 round the
socket. One M3 cross-bolt retains it: the head passes a hole through the sleeve and bears on the
spigot (PETG), the TPU round the head holding the cap; the nut sits in the spigot. The tibia owns
that screw and nut: nuts never sit in TPU.

Print pose: mouth down on the bed, tip up. The socket's ceiling is the spigot's 45 deg end cone
(PRINT_OVERHANG_DEG), its front flat stands about 2 deg off vertical, and the head hole along y
is under PRINT_TEARDROP_MIN_D: no supports.
"""
from __future__ import annotations

import functools
import math

from build123d import Align, Cylinder, Location, Part, Sphere, Vector

from cad import params as P
from cad.part import BuiltPart, Probe
from cad.parts import tibia as tibia_mod
from cad.parts.femur import _OVER, _ycyl


@functools.cache
def build() -> BuiltPart:
    zc, z_sh = tibia_mod.foot_centre_z(), tibia_mod.shoulder_z()
    if P.FOOT_R - P.TIBIA_SPIGOT_R - P.FIT_PRESS / 2 < P.FOOT_CAP_WALL_MIN:
        raise ValueError(f"the cap's TPU walls round the spigot must be at least {P.FOOT_CAP_WALL_MIN} mm")
    sleeve = Cylinder(P.FOOT_R, z_sh - zc, align=(Align.CENTER, Align.CENTER, Align.MIN)).moved(Location((0, 0, zc)))
    body = Part(sleeve.wrapped) + Part(Sphere(P.FOOT_R).moved(Location((0, 0, zc))).wrapped)
    body -= tibia_mod.spigot_solid(grow=P.FIT_PRESS / 2, above=_OVER)
    # the cross-bolt's head passes the sleeve to its seat on the spigot (a counterbore's diameter)
    zb = tibia_mod.bolt_z()
    body -= _ycyl((P.M3_HEAD_D + P.FIT_SLIP) / 2, -(P.FOOT_R + _OVER), -P.TIBIA_CAP_BOLT_SEAT, 0.0, zb)
    solid = Part(body.wrapped)

    # print pose: mouth down (turn half a revolution about x)
    turn = Location((0, 0, 0), (180, 0, 0))
    bb = solid.moved(turn).bounding_box()
    print_location = Location((-bb.min.X, -bb.min.Y, -bb.min.Z)) * turn

    return BuiltPart(
        name="foot_cap", solid=solid, material="TPU", print_class="foot",
        print_location=print_location, datums={"foot_centre": Vector(0, 0, zc)},
        screws=[], nuts=0, nut_pockets=[],
    )


def wall_probes() -> list[Probe]:
    """Along rays from the foot axis: TPU from the outer surface to FOOT_CAP_WALL_MIN in, round the tip (every 20 deg
    from the axis, eight ways round) and the sleeve (eight ways round, just above the foot centre and just under the
    shoulder, clear of the cross-bolt's head hole). The cap tests and cad.checks.run_all check them."""
    c = build().datums["foot_centre"]
    rays = []
    round_ = [math.radians(45 * k) for k in range(8)]
    for deg in range(0, 81, 20):
        a = math.radians(deg)
        rays += [(c, Vector(math.sin(a) * math.cos(b), math.sin(a) * math.sin(b), -math.cos(a))) for b in round_]
    for z in (c.Z + 2.0, tibia_mod.shoulder_z() - 1.0):
        rays += [(Vector(0, 0, z), Vector(math.cos(b), math.sin(b), 0)) for b in round_]
    return [Probe(f"wall {i} at {depth:.2f}", o + d * (P.FOOT_R - depth), True)
            for i, (o, d) in enumerate(rays) for depth in (0.2, P.FOOT_CAP_WALL_MIN / 2, P.FOOT_CAP_WALL_MIN - 0.1)]
