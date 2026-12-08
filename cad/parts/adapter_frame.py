"""The adapter frame: the arm's URT-2 held over the legs' (ASA, one part).

Body frame (cad.body), built in place. The arm's URT-2 sits ADAPTER_STACK_GAP over the legs' board, one hole pitch
behind it, so its two front holes are the legs' board's two rear holes and the boards share those bolts (spec
2026-12-06; one printed frame, not four loose spacers: a 6 mm tube alone stands on under PRINT_FIRST_LAYER_MIN).
- A tube ADAPTER_FRAME_D across round each of the arm board's four holes, from its foot (a nut's height, M3_NUT_H, over
  the deck's top, or over the legs' board's PCB top where the hole is one of that board's: the tube stands in the room
  its envelope keeps round the hole, URT2_HOLE_KEEP) up to the rails.
- Two rails ADAPTER_FRAME_D wide and MIN_WALL thick along the arm board's hole lines, their top at its underside, and
  a bar across under its rear holes joining them.
- An M3 x 25 up from under the deck (its head in the room DECK_Z keeps over the pack) through each tube and the arm
  board, with two hex nuts, loose (no pocket): eight. One under the tube, run down onto the deck's top (or the legs'
  board's PCB) on the bench, clamps the deck and the legs' board and holds the bolt in the deck while the frame and
  the arm board are off; one on the arm board's top.
Order (cad.body.post_screw_problems, DECK_AFTER_POSTS): on the bench, the legs' URT-2 and its own bolts, then the
frame's four bolts up through the deck with their lower nuts; the deck onto the body, its four post M3s driven from
above; last, the frame over the four bolt tips and the arm's URT-2 on it (the frame's outer rail and the board both
cover the (-42, -80) post's head), nuts on top.
Print pose: on the rails' top face; the tubes stand up.
"""
from __future__ import annotations

import functools
import math

from build123d import Location, Part

from cad import body
from cad import params as P
from cad.fasteners import clearance_hole, screw_length
from cad.part import BuiltPart
from cad.parts.coxa_bracket import _zcyl
from cad.parts.femur import _EPS, _OVER, _box


@functools.cache
def build() -> BuiltPart:
    arm, legs = body.board_holes("urt2_arm"), body.board_holes("urt2_legs")
    deck_top = P.DECK_Z + P.DECK_T
    legs_pcb = body.component_location("urt2_legs").position.Z + P.URT2_PCB_T
    z1 = body.component_location("urt2_arm").position.Z               # the arm board's underside: the rails' top
    z0 = z1 - P.MIN_WALL
    r = P.ADAPTER_FRAME_D / 2
    xs, ys = sorted({x for x, _ in arm}), sorted({y for _, y in arm})
    solid = _box(xs[0] - r, xs[0] + r, ys[0], ys[-1], z0, z1)           # the bar under the rear holes
    for y in ys:                                                        # the rails along the hole lines
        solid += _box(xs[0] - r, xs[-1] + r, y - r, y + r, z0, z1)
    for x, y in arm:                                                    # each foot on its lower nut
        shared = any(math.dist((x, y), h) < 1e-6 for h in legs)
        solid += _zcyl(r, (legs_pcb if shared else deck_top) + P.M3_NUT_H, z0 + _EPS, x, y)
    for x, y in arm:
        solid -= clearance_hole(z1 - deck_top + 2 * _OVER).moved(Location((x, y, deck_top - _OVER)))
    solid = Part(solid.wrapped)

    turn = Location((0, 0, 0), (180, 0, 0))                           # print pose: on the rails' top face
    bb = solid.moved(turn).bounding_box()
    grip = z1 + P.URT2_PCB_T - P.DECK_Z                                 # the deck's underside to the arm board's top
    return BuiltPart(
        name="adapter_frame", solid=solid, material=P.BODY_MATERIAL, print_class="frame",
        print_location=Location((-bb.min.X, -bb.min.Y, -bb.min.Z)) * turn,
        datums={"top": Location((0, 0, z1))},
        screws=[screw_length(grip)] * len(arm), nuts=0, nut_pockets=[], loose_nuts=2 * len(arm),   # under and on top
    )
