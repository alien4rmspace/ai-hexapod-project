"""Jaw B of the twin-jaw gripper (the 2026-12-03 twin-jaw design, spec G1, G4): the jaw on the M3 pin in the palm,
2 TWIN_PITCH_R along -x from the servo's shaft, which the gear sectors turn by jaw A's angle the other way. Away from
its hub and its gear band it is jaw A mirrored (cad.twin_jaw.mirror_solid: the mesh x negated; R5) but for jaw A's
shoulder (gripper_jaw_a.shoulder: jaw B has no horn plate to join, and it would meet the palm), and it holds the same
TPU claw as jaw A, turned a half turn about the mesh y, which is jaw A's mirrored (P.TWIN_CLAW_POSES; plan P1).
Built in the jaws' mesh frame (cad.twin_jaw), whose z axis is its pin; the band, on the servo's far side, is mesh z 18
to 24.

The solid:
- below P.TWIN_HUB_CUT_Y, from the near ear's face to the band: jaw A's there, mirrored: its claw's carrier, cut for
  the claw's mount (P.CLAW_MOUNT). It starts 15 mm from the pin, so it clears the servo on its own over the travel and needs no
  keep-out (twin_jaw.servo_keepout is jaw A's alone);
- in the band: its own gear sector (sector_solid: no peg relief, the pegs are 26.5 mm and more from the pin), the hub
  disc (HUB_R) about the pin, and the band web (band_web) that backs the sector's inner edge over all its bearings
  (S22) with the arm down to the carrier, and the carrier's own part in the band (its +z ear, the far one, with the
  claw screws' tapped bores), as jaw A has;
- less the pin's bore (P.TWIN_PIN_BORE) through the hub, and the mount's slot and bores (mount_cuts: symmetric in x,
  so jaw A's serve).

It turns on the pin between the palm's two bosses, a washer each side (R9): nothing of the stock jaw's hub, whose horn
seat is jaw A's. It prints on the band's outer face (mesh z 24), as jaw A does, so the teeth print in-layer (spec G6).
Two M3 hold the claw, as jaw A's: no nuts. Not in cad.parts.PART_COUNTS (plan D1: it is built from jaw A,
which needs the fetched STEPs).
"""
from __future__ import annotations

import functools

from build123d import Axis, Location, Part

from cad import mesh_geom, twin_jaw
from cad import params as P
from cad.part import BuiltPart
from cad.parts import gripper_jaw_a

NAME = twin_jaw.JAWS[1]
HUB_R = mesh_geom.HORN_SEAT_MM  # mm, 11: the hub disc's radius about the pin, jaw A's pivot's (the stock hub's), so
                                 # the two hubs take the same room in the band
WEB_R_IN = HUB_R - 1.0     # mm: the band web's inner radius about the pin, inside the hub disc, so the two fuse
SCREWS = gripper_jaw_a.SCREWS  # the claw's two M3, through the near ear and its root into the far ear, as jaw A's


@functools.cache
def build() -> BuiltPart:
    half, least, near, z_hi = twin_jaw.carrier_extent()
    band_lo, band_hi = twin_jaw.band_mesh_z()
    cut_y = P.TWIN_HUB_CUT_Y

    # jaw A's carrier up to the band (cut for the mount), without its shoulder, which lies outside the near ear, mirrored
    below = twin_jaw.box(-half, half, least, cut_y, near, band_lo)
    mirrored = twin_jaw.mirror_solid(gripper_jaw_a.build().solid & below)
    slab = twin_jaw.box(-half, half, least, cut_y, band_lo, z_hi)  # the carrier in the band: its +z ear's top
    hub = twin_jaw.about_z(HUB_R, band_lo, band_hi)
    mine = slab + hub + twin_jaw.band_web(NAME, WEB_R_IN) + twin_jaw.sector_solid(NAME)
    bore = twin_jaw.about_z(P.TWIN_PIN_BORE / 2, band_lo - 1, band_hi + 1)
    jaw = (mirrored + mine) - twin_jaw.mount_cuts() - bore
    solid = Part(jaw.wrapped)

    turn = Location((0, 0, 0), (180, 0, 0))                    # the band's outer face (mesh +z) down
    bb = solid.moved(turn).bounding_box()
    return BuiltPart(
        name=NAME, solid=solid, material="PETG", print_class="link",   # not ASA: the teeth's root stress
        print_location=Location((-bb.min.X, -bb.min.Y, -bb.min.Z)) * turn,
        datums={"hinge": Axis((0, 0, 0), (0, 0, 1))},
        screws=list(SCREWS), nuts=0, nut_pockets=[])
