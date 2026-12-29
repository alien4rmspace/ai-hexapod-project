"""The turntable housing's fit test: a ring cut from the housing itself (cad.parts.arm_pan_housing), its upper bearing
seat with MIN_WALL of the ledge under it. Print it in the housing's material and settings, as it lies, and press a 6808
in from the top, before the housing is printed: the housing's lower seat is the same bore (the race's OD + FIT_PRESS).

SLOTS slots through the floor open under the outer race, so a flat tool pushes the bearing back out by that race and not
through its balls. They leave the seat's bore and its wall as the housing has them."""
from __future__ import annotations

import functools
from pathlib import Path

from build123d import Align, Box, Location, Part, export_step

from cad import params as P
from cad.part import BuiltPart
from cad.parts import arm_pan_housing
from cad.parts.femur import _zcyl

NAME = "turntable_housing_fit_test"
SLOTS = 3                       # the push-out slots, evenly round (a test piece's, not a part dimension)
SLOT_W = 8.0                    # mm: their width, for a flat screwdriver's blade
_OVER = 0.5                     # mm: a cutter's overshoot


@functools.cache
def build() -> BuiltPart:
    """The ring, its underside at z 0, its axis the pan axis; the datum `seat` is where the race's bottom sits."""
    housing = arm_pan_housing.build()
    seat = housing.datums["seat_upper"].position.Z
    top = housing.solid.bounding_box().max.Z
    r = P.BEARING_6808[1]                                        # past the tube's outside, well inside the flange's
    solid = (housing.solid & _zcyl(r, seat - P.MIN_WALL, top + _OVER)).moved(Location((0, 0, P.MIN_WALL - seat)))
    bore = (P.BEARING_6808[1] + P.FIT_PRESS) / 2
    slots = Part()
    for k in range(SLOTS):
        slots += Box(bore, SLOT_W, P.MIN_WALL + _OVER, align=(Align.MIN, Align.CENTER, Align.MIN)).moved(
            Location((0, 0, -_OVER), (0, 0, 360.0 / SLOTS * k)))
    solid = Part((solid - (slots & _zcyl(bore, -_OVER, P.MIN_WALL))).wrapped)
    bb = solid.bounding_box()
    return BuiltPart(name=NAME, solid=solid, material=housing.material, print_class=housing.print_class,
                     print_location=Location((-bb.min.X, -bb.min.Y, -bb.min.Z)),
                     datums={"seat": Location((0, 0, P.MIN_WALL))}, screws=[], nuts=0, nut_pockets=[])


def write_step(out_dir: Path) -> Path:
    """out_dir/NAME.step, in its print pose."""
    path = Path(out_dir) / f"{NAME}.step"
    path.parent.mkdir(parents=True, exist_ok=True)
    part = build()
    solid = part.solid.moved(part.print_location)
    solid.label = NAME
    if not export_step(solid, path):
        raise OSError(f"couldn't write {path}")
    return path
