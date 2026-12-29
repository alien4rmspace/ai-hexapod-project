"""TPU foot cap on the tibia shank's spigot, built in the tibia frame.

A sleeve of radius FOOT_R from the shoulder down to the foot centre, closed by a hemispherical tip of radius FOOT_R
centred on it (the sim's foot sphere). Its socket is the shank's spigot grown by FIT_PRESS (diametral;
`tibia_shank.spigot_solid`), so it presses on and its rim butts on the shoulder; its TPU walls are
tibia_shank.cap_wall_min() (2.49) at the thinnest, round the spigot's bed-side hull, and 5.9 under the tip, where the
foot lands: the spigot's point is cut flat (R72). It prints solid (the "foot" class).

One M3 cross-bolt retains it, along the shank's bed normal: the head passes a hole through the sleeve on the print-up
side (+y) and bears on the spigot (PETG), the TPU round the head holding the cap; the nut sits in the spigot, its
slot's channel out the back (-x), which the cap closes. The shank owns that screw and nut: nuts never sit in TPU.

Print pose: mouth down on the bed, tip up. The socket's ceiling is the spigot's 45 deg end cone and its hull's 45 deg
flanks (PRINT_OVERHANG_DEG), closed by a level bridge about 6 mm across over the tip's flat; its bed-side flat stands
about 4 deg off vertical, and the head hole is under PRINT_TEARDROP_MIN_D: no supports.
"""
from __future__ import annotations

import functools
import math

from build123d import Align, Box, Cylinder, Location, Part, Sphere, Vector

from cad import params as P
from cad.fasteners import counterbore
from cad.part import BuiltPart, Probe
from cad.paths import hits
from cad.parts import tibia as tibia_mod
from cad.parts import tibia_shank
from cad.parts.femur import _OVER, _at, _frame


@functools.cache
def build() -> BuiltPart:
    zc, z_sh = tibia_mod.foot_centre_z(), tibia_mod.shoulder_z()
    if tibia_shank.cap_wall_min() < P.FOOT_CAP_WALL_MIN:
        raise ValueError(f"the cap's TPU walls round the spigot must be at least {P.FOOT_CAP_WALL_MIN} mm")
    sleeve = Cylinder(P.FOOT_R, z_sh - zc, align=(Align.CENTER, Align.CENTER, Align.MIN)).moved(Location((0, 0, zc)))
    body = Part(sleeve.wrapped) + Part(Sphere(P.FOOT_R).moved(Location((0, 0, zc))).wrapped)
    body -= tibia_shank.spigot_solid(grow=P.FIT_PRESS / 2, above=_OVER)
    # the cross-bolt's head passes the sleeve to its seat on the spigot (a counterbore's diameter)
    head = tibia_shank.build().datums["cap_bolt"]
    body -= counterbore(P.FOOT_R + _OVER).moved(_frame(tuple(head.position), tuple(-head.z_axis.direction)))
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


def tibia_overlap() -> float:
    """mm^3 the cap and the tibia's shank share, the cap pressed home on the spigot (it must stay under COLLISION_VOL).
    The cap tests and cad.checks.run_all call it."""
    return hits(tibia_shank.build().solid, build().solid)


def fit_problems() -> list[str]:
    """The cap on the shank: its socket is the spigot grown by FIT_PRESS (diametral), a press fit once printed, round
    the spigot's +y side and both x sides (its bed side is the hull's, flat on the bed plane); the cross-bolt's head
    has its room (neither part fills it) with TPU round it; and the bolt's nut, slid back out along its channel, runs
    into the cap, so the fitted cap keeps it in. What fails, if anything."""
    shank, cap = tibia_shank.build(), build()
    out = []
    o, r = Vector(0, 0, tibia_mod.shoulder_z() - 2.0), P.TIBIA_SPIGOT_R
    for d in (Vector(0, 1, 0), Vector(1, 0, 0), Vector(-1, 0, 0)):
        side = tuple(round(v) for v in d)
        if not shank.solid.is_inside(o + d * (r - 0.05)):
            out.append(f"no spigot at {side}")
        mid = o + d * (r + P.FIT_PRESS / 4)
        if shank.solid.is_inside(mid) or cap.solid.is_inside(mid):
            out.append(f"the socket isn't the spigot grown by FIT_PRESS at {side}")
        if not cap.solid.is_inside(o + d * (r + P.FIT_PRESS / 2 + 0.05)):
            out.append(f"no cap round the spigot at {side}")
    head, nut = shank.datums["cap_bolt"], shank.nut_pockets[0]
    r_seat = (P.M3_CLEAR + P.M3_HEAD_D) / 4                              # under the head, beside the shank
    for z in (-0.2, -P.M3_HEAD_H + 0.2):
        p = _at(head, r_seat, 0, z)
        if shank.solid.is_inside(p) or cap.solid.is_inside(p):
            out.append(f"the bolt head's room is filled at {z:.1f}")
    if not cap.solid.is_inside(_at(head, (P.M3_HEAD_D + P.FIT_SLIP) / 2 + 0.5, 0, -P.M3_HEAD_H + 0.5)):
        out.append("no TPU round the bolt head")
    path = Box(3 * P.TIBIA_SPIGOT_R, P.M3_NUT_AF, P.M3_NUT_DEPTH, align=(Align.MIN, Align.CENTER, Align.MIN))
    if hits(path.moved(nut), cap.solid) <= P.COLLISION_VOL:
        out.append("the cap doesn't close the nut's channel")
    return out
