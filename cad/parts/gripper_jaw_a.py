"""Jaw A of the twin-jaw gripper (the 2026-12-03 twin-jaw design, spec G4): the jaw on the gripper STS3215's shaft,
where the stock moving jaw sits today. It keeps the stock jaw's pivot, takes jaw A's gear sector in the gear band and
holds two Fin-Ray blades at the Fin-Ray moving jaw's poses (R10). Built in the jaws' mesh frame (cad.twin_jaw), whose
z axis is the hinge; the band, on the servo's far side, is mesh z 18 to 24.

The solid (cad.twin_jaw makes each piece):
- the hub: the stock moving jaw (Moving_Jaw_SO101.step) from P.TWIN_HUB_CUT_Y up, its U's two side plates: the horn
  seat (mesh z under 0) whole, and of the back plate only the pivot (HORN_SEAT_MM about the hinge), which the band
  replaces;
- the blade carrier: the block carrier_extent gives, from the hub cut down, cut by mount_cuts (the two plate slots
  and the six bores, P.FINRAY_BLADE_MOUNT);
- in the band: the gear sector (sector_solid), the web that backs its inner edge over all its bearings (S22) and the
  arm that joins the carrier to the web, from the slots' roof up to the hinge's y; both stop short of the hub's
  horn-screw holes (WEB_R_IN), so inside that radius the jaw is the stock hub;
- less the peg relief (S19) on all but the hub, and less, on the hub outside its pivot, the room the servo sweeps
  through over the travel below the band (servo_keepout, R14): the stock jaw's inner thickenings. The carrier clears
  the servo on its own over the travel (S24), so it keeps its full section (MIN_WALL above the slots' roof).

It prints on the band's outer face (mesh z 24), so the teeth print in-layer (spec G6). Four M3x20 hold the two
blades, through the ears into the centre rib's tapped holes: no nuts. Not in cad.parts.PART_COUNTS (plan D1: it
needs the fetched STEPs, and build_all must work on a fresh clone).
"""
from __future__ import annotations

import functools
import math

import numpy as np
from build123d import Axis, Location, Part, Polyline, extrude, make_face

from cad import arm, finray_fit, twin_jaw
from cad import params as P
from cad.part import BuiltPart

NAME = twin_jaw.JAWS[0]
WEB_R_IN = 9.8             # mm: the band web's and arm's inner radius about the hinge: past the hub's four horn-screw
                           # holes' counterbores (r 2.7 at 7 from the hinge, so out to 9.7, in Moving_Jaw_SO101.step)
                           # and inside its back disc's rim (r 10), so they fuse to the disc and leave the holes open
WEB_INTO_SECTOR = 0.3      # mm: the web runs this far past the sector's inner edge (rf - 2 m), under its inner arc's
                           # chords, so the two fuse
WEB_ARC_POINTS = 200       # the web's arcs, as polylines of this many points
FAR = 100.0                # mm: past anything of the jaw, for the cuts' boxes
SCREWS = [20, 20, 20, 20]  # the blades' four M3x20 (two each), into the centre rib's tapped holes


def _web_face():
    """The band web's outline across the hinge: the annulus from WEB_R_IN to the sector's inner edge and
    WEB_INTO_SECTOR on, over the sector's bearings (S22)."""
    r_in = WEB_R_IN
    r_out = twin_jaw.gear_radii()["rf"] - 2 * P.TWIN_MODULE + WEB_INTO_SECTOR
    lo, hi = (math.radians(b) for b in twin_jaw.sector_bearings_deg(NAME))
    b = np.linspace(lo, hi, WEB_ARC_POINTS)
    pts = [*zip(r_out * np.cos(b), r_out * np.sin(b)), *zip(r_in * np.cos(b[::-1]), r_in * np.sin(b[::-1]))]
    return make_face(Polyline(*pts, close=True))


def _arm_face(half: float):
    """The band arm's outline across the hinge: the carrier's width, from the slots' roof (where the ears' screw heads
    end) up to the hinge's y. build() takes WEB_R_IN about the hinge out of it, as out of the web."""
    roof = P.FINRAY_BLADE_MOUNT["roof"]
    return make_face(Polyline((-half, roof), (half, roof), (half, 0.0), (-half, 0.0), close=True))


@functools.cache
def build() -> BuiltPart:
    stock = arm.step_solid(twin_jaw.MOVING_MESH)
    seat = finray_fit.HORN_SEAT_MM
    half, least, z_lo, z_hi = twin_jaw.carrier_extent()
    band_lo, band_hi = twin_jaw.band_mesh_z()
    cut_y = P.TWIN_HUB_CUT_Y

    # the hub: the stock jaw from the cut up, its back plate (mesh z over 0) only within the pivot
    hub = ((stock & twin_jaw._box(-FAR, FAR, cut_y, FAR, -FAR, FAR))
           - (twin_jaw._box(-FAR, FAR, -FAR, FAR, 0.0, FAR) - twin_jaw._about_z(seat, -1.0, FAR + 1)))
    carrier = twin_jaw._box(-half, half, least, cut_y, z_lo, z_hi)
    band = (extrude(_web_face() + _arm_face(half), amount=band_hi - band_lo).moved(Location((0, 0, band_lo)))
            - twin_jaw._about_z(WEB_R_IN, band_lo - 1, band_hi + 1))     # the hub's holes stay open
    mine = twin_jaw._relieved(NAME, carrier + band + twin_jaw.sector_solid(NAME))
    jaw = ((hub - twin_jaw.servo_keepout()) + mine) - twin_jaw.mount_cuts()   # the carrier uncarved (S24)
    solid = Part(jaw.wrapped)

    turn = Location((0, 0, 0), (180, 0, 0))                    # the band's outer face (mesh +z) down
    bb = solid.moved(turn).bounding_box()
    return BuiltPart(
        name=NAME, solid=solid, material="PETG", print_class="link",
        print_location=Location((-bb.min.X, -bb.min.Y, -bb.min.Z)) * turn,
        datums={"hinge": Axis((0, 0, 0), (0, 0, 1))},
        screws=list(SCREWS), nuts=0, nut_pockets=[])
