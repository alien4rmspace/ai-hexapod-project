"""Jaw A of the twin-jaw gripper (the 2026-12-03 twin-jaw design, spec G4): the jaw on the gripper STS3215's shaft,
where the stock moving jaw sits today. It keeps the stock jaw's pivot, takes jaw A's gear sector in the gear band and
holds its TPU claw (cad.parts.gripper_claw, at P.TWIN_CLAW_POSES; spec K2 of the 2026-12-06 claw design). Built in
the jaws' mesh frame (cad.twin_jaw), whose z axis is the hinge; the band, on the servo's far side, is mesh z 18 to 24.

The solid (cad.twin_jaw makes each piece):
- the hub: the stock moving jaw (Moving_Jaw_SO101.step) from P.TWIN_HUB_CUT_Y up, its U's two side plates: the horn
  seat (mesh z under 0) whole, and of the back plate only the pivot (HORN_SEAT_MM about the hinge), which the band
  replaces;
- the claw's carrier: the block carrier_extent gives, from the hub cut down, cut by mount_cuts (the claw's slot
  between the two ears and the screws' bores, P.CLAW_MOUNT and twin_jaw.claw_bores);
- the shoulder: solid jaw outside the near ear, from the slot's roof up to the hub cut, which joins the horn plate to
  the carrier. The horn plate (mesh z -22 to -17.7) lies wholly outside the near ear's face (z -15.5), so without it
  the two meet only along an edge, 0.14 to 1.2 mm thick, and the servo's whole torque crosses there;
- in the band: the gear sector (sector_solid), and the web (band_web) that backs its inner edge over all its bearings
  (S22) with the arm that joins the carrier to it, from the slot's roof up to the hinge's y; both stop short of the
  hub's horn-screw holes (WEB_R_IN), so inside that radius the jaw is the stock hub;
- less the peg relief (S19) on all but the hub, and less, on the hub outside its pivot, the room the servo sweeps
  through over the travel below the band (servo_keepout, R14): the stock jaw's inner thickenings. The carrier clears
  the servo on its own over the travel (S24), so it keeps its full section (MIN_WALL above the slot's roof).

It prints on the band's outer face (mesh z 24), so the teeth print in-layer (spec G6). Two M3 hold the claw
(twin_jaw.claw_screw_length, plan P2), each from its head on the near ear through the claw's root into the far ear's
tapped bore: no nuts. Not in cad.parts.PART_COUNTS (plan D1: it
needs the fetched STEPs, and build_all must work on a fresh clone).
"""
from __future__ import annotations

import functools

from build123d import Axis, Location, Part

from cad import arm, mesh_geom, twin_jaw
from cad import params as P
from cad.part import BuiltPart

NAME = twin_jaw.JAWS[0]
WEB_R_IN = 9.8             # mm: the band web's and arm's inner radius about the hinge: past the hub's four horn-screw
                           # holes' counterbores (r 2.7 at 7 from the hinge, so out to 9.7, in Moving_Jaw_SO101.step)
                           # and inside its back disc's rim (r 10), so they fuse to the disc and leave the holes open
FAR = 100.0                # mm: past anything of the jaw, for the cuts' boxes
SCREWS = [twin_jaw.claw_screw_length()] * 2  # the claw's two M3, through the near ear and its root into the far ear
SHOULDER_Z = -21.0         # mm: the shoulder's outer face, the Fin-Ray carrier's (whose near ear reached it, and which
                           # cleared everything over the travel). The horn plate's is at -21.9 there


def shoulder():
    """What joins the horn plate to the claw's carrier, in the mesh frame: the carrier's width, from the slot's roof
    (0.75 clear of the claw screws' heads) up to the hub cut, and from the near ear's face out to SHOULDER_Z. Jaw A's
    alone: cad.parts.gripper_jaw_b leaves it out."""
    half, _, near, _ = twin_jaw.carrier_extent()
    return twin_jaw.box(-half, half, P.CLAW_MOUNT["roof"], P.TWIN_HUB_CUT_Y, SHOULDER_Z, near)


@functools.cache
def build() -> BuiltPart:
    stock = arm.step_solid(twin_jaw.MOVING_MESH)
    seat = mesh_geom.HORN_SEAT_MM
    half, least, z_lo, z_hi = twin_jaw.carrier_extent()
    band_lo, band_hi = twin_jaw.band_mesh_z()
    cut_y = P.TWIN_HUB_CUT_Y

    # the hub: the stock jaw from the cut up, its back plate (mesh z over 0) only within the pivot
    hub = ((stock & twin_jaw.box(-FAR, FAR, cut_y, FAR, -FAR, FAR))
           - (twin_jaw.box(-FAR, FAR, -FAR, FAR, 0.0, FAR) - twin_jaw.about_z(seat, -1.0, FAR + 1)))
    carrier = twin_jaw.box(-half, half, least, cut_y, z_lo, z_hi)
    band = (twin_jaw.band_web(NAME, WEB_R_IN)
            - twin_jaw.about_z(WEB_R_IN, band_lo - 1, band_hi + 1))     # the hub's holes stay open
    mine = twin_jaw.relieved(NAME, carrier + band + twin_jaw.sector_solid(NAME))
    jaw = ((hub - twin_jaw.servo_keepout(NAME)) + mine + shoulder()   # the carrier and the shoulder uncarved (S24)
           - twin_jaw.mount_cuts())
    solid = Part(jaw.wrapped)

    turn = Location((0, 0, 0), (180, 0, 0))                    # the band's outer face (mesh +z) down
    bb = solid.moved(turn).bounding_box()
    return BuiltPart(
        name=NAME, solid=solid, material="PETG", print_class="link",   # not ASA: the teeth's root stress
        print_location=Location((-bb.min.X, -bb.min.Y, -bb.min.Z)) * turn,
        datums={"hinge": Axis((0, 0, 0), (0, 0, 1))},
        screws=list(SCREWS), nuts=0, nut_pockets=[])
