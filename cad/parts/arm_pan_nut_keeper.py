"""The pan coupling's A-nut keeper (R18; cad.pan_coupling's assembly order): it holds the two A nuts on the lower
flexure disc's flat top (cad.parts.arm_pan_disc), so the A screws can come up into them from below once the lower disc
is in the hub's bore, where no hand reaches.

Arm frame (cad.turntable.ARM_FRAME); arm.pan_output() places it in the torso. It is on the servo half of the coupling
(cad.turntable.FIXED_COUPLING), with the A nuts it holds.
- A plate M3_NUT_H thick, lying on the lower disc's flat top. Its top is level with the nuts' tops, TT_DISC_BOSS_H
  under the spacer's underside. Its outline is a bar along the A axes (TT_COUPLING_DEG and + 180, on TT_DISCS[0]),
  as wide as a nut slot's walled hex (M3_NUT_AF + 2 M3_NUT_WALL), clipped to the coupling's room.
- A hex pocket (M3_NUT_AF) through the plate on each A axis, its corners radial. A nut turned a few degrees meets the
  pocket's flats with its corners, so the pocket stops it turning; the two outer flats stop it sliding outward.
- A square peg under the plate's middle. It fills the lower disc's open centre, inside the links' inner edges, to
  FIT_SLIP / 2 a side, and goes down through the disc's thickness. It holds the plate on the disc's centre and stops
  it turning (by under 2.5 deg), so the nuts stay over the disc's A holes until the A screws come up.

The keeper rests its weight on the disc's top, on the links' roots beside the A bosses, which move with the A bosses
to within a tenth of a millimetre. It isn't clamped: the A screws clamp the nuts, not the keeper.

Deliberate exceptions to M3_NUT_WALL, both where the room's radius cuts the walled hex: each pocket's two outer flats
have from about 1.3 mm of wall at their inner ends to none at the radial corner, which opens 0.1 mm past the room's
radius (the nut's own corner stays 0.07 inside it). The other four flats have M3_NUT_WALL.

Hardware booked here: the two A nuts (loose: dropped into the pockets, no press). The horn adapter books the A screws.

Print pose: on its top face, the peg up. The pockets go straight through, so nothing overhangs.
"""
from __future__ import annotations

import functools
import math

from build123d import Location, Part

from cad import params as P
from cad import turntable
from cad.fasteners import _hex
from cad.part import BuiltPart
from cad.parts.femur import _OVER, _box, _zcyl


def a_axes() -> list[tuple[float, float, float]]:
    """(x, y, angle) of the coupling's A axes, arm frame, on TT_DISCS[0]."""
    R = P.TT_DISCS[0]
    return [(R * math.cos(math.radians(a)), R * math.sin(math.radians(a)), a)
            for a in (P.TT_COUPLING_DEG, P.TT_COUPLING_DEG + 180.0)]


def centre_half() -> float:
    """Half the side of the lower disc's open centre, inside its links' inner edges (cad.parts.arm_pan_disc)."""
    R, b, _, _ = P.TT_DISCS
    return R / math.sqrt(2) - b / 2


def frame_deg() -> float:
    """Arm-frame angle of the lower disc's links' frame: its sides run along this and + 90 (the disc's frame is turned
    45 deg in its own frame, and the disc is placed at cad.turntable.disc_locations()[0])."""
    return turntable.disc_locations()[0].orientation.Z + 45.0


def heights() -> dict[str, float]:
    """Arm z: the lower disc's flat top (the keeper's underside), the keeper's top, and the peg's bottom (the disc's
    underside under its links)."""
    t = P.TT_DISCS[2]
    top = turntable.disc_locations()[0].position.Z + t / 2
    return {"bottom": top, "top": top + P.M3_NUT_H, "peg_bottom": top - t}


@functools.cache
def build() -> BuiltPart:
    h = heights()
    room = turntable.coupling_room()
    half = centre_half() - P.FIT_SLIP / 2
    if half <= 0:
        raise ValueError(f"the lower disc has no open centre for the keeper's peg: {centre_half():.2f}")
    R = P.TT_DISCS[0]
    w = P.M3_NUT_AF + 2 * P.M3_NUT_WALL
    bar = _box(-R, R, -w / 2, w / 2, h["bottom"], h["top"]).moved(Location((0, 0, 0), (0, 0, P.TT_COUPLING_DEG)))
    solid = bar
    for x, y, a in a_axes():
        solid += _hex(w, h["top"] - h["bottom"], corners_on_y=False, z0=h["bottom"]).moved(
            Location((x, y, 0), (0, 0, a)))
    solid &= _zcyl(room.r, h["bottom"], h["top"])
    peg = _box(-half, half, -half, half, h["peg_bottom"], h["top"])    # up through the plate: its corners pass the bar
    solid += peg.moved(Location((0, 0, 0), (0, 0, frame_deg())))
    for x, y, a in a_axes():
        solid -= _hex(P.M3_NUT_AF, h["top"] - h["bottom"] + 2 * _OVER, corners_on_y=False,
                      z0=h["bottom"] - _OVER).moved(Location((x, y, 0), (0, 0, a)))
    solid = Part(solid.wrapped)
    flip = Location((0, 0, 0), (180.0, 0, 0)) * Location((0, 0, 0), (0, 0, -P.TT_COUPLING_DEG))   # the top down
    bb = solid.moved(flip).bounding_box()
    return BuiltPart(
        name="arm_pan_nut_keeper", solid=solid, material=P.ARM_MATERIAL, print_class="link",
        print_location=Location((-bb.min.X, -bb.min.Y, -bb.min.Z)) * flip,
        datums={"bottom": Location((0, 0, h["bottom"])), "top": Location((0, 0, h["top"]))},
        screws=[], nuts=0, nut_pockets=[], loose_nuts=len(a_axes()))
