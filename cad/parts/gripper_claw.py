"""The claw gripper's TPU claw (the 2026-12-06 claw design, spec K1): one per twin jaw, in place of its two Fin-Ray
blades. Built in jaw A's mesh frame (cad.twin_jaw), whose z axis is the hinge, from the params alone (cad.claw.profile:
the stock moving jaw's side outline as recorded in P.CLAW_STOCK_OUTLINE, stretched to the tip corner and grown toward
the other claw, a ribbed shell over a root block with two screw bores), extruded P.CLAW_WIDTH along z, centred on the
mesh frame's z 0, so the claw is its own mirror image through its mid-width. Jaw B carries the same part turned a half
turn about its mesh y axis, which mirrors it in x (plan P1): one STL, printed twice.

It prints lying on its side, the hinge vertical: every face of the extruded profile is vertical or flat, so no
supports. Its root seats in the jaw's slot (P.CLAW_MOUNT); the jaw lists the two M3 screws that run along z through
the near ear and the root's bores into the far ear's tapped holes, so this part lists none. TPU 95A, at its own print
class (P.PRINT_SETTINGS["claw"]).
"""
from __future__ import annotations

import functools

from build123d import Axis, Location, Part, extrude

from cad import claw
from cad import params as P
from cad.part import BuiltPart

NAME = "gripper_claw"


@functools.cache
def build() -> BuiltPart:
    solid = Part(extrude(claw.profile(), amount=P.CLAW_WIDTH / 2, both=True).wrapped)
    bb = solid.bounding_box()
    return BuiltPart(
        name=NAME, solid=solid, material="TPU", print_class="claw",
        print_location=Location((-bb.min.X, -bb.min.Y, -bb.min.Z)),     # on its side: the hinge (mesh z) vertical
        datums={"hinge": Axis((0, 0, 0), (0, 0, 1))},
        screws=[], nuts=0, nut_pockets=[])
