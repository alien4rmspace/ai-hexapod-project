"""A deck post: a printed tube from the top plate up to the deck's underside (ASA, four of them).

Body frame (cad.body), built at (0, 0); `body_parts` places one at each DECK_POSTS centre. DECK_POST_D across with an
M3_CLEAR bore, from BODY_TOP_Z to DECK_Z. The deck's M3 x 40 (cad.parts.deck.post_screw) runs through it, the top
plate and into its column's nut under the plate. Separate from the deck so the deck prints on its flat underside.
Print pose: standing on its lower end.
"""
from __future__ import annotations

import functools

from build123d import Location, Part

from cad import params as P
from cad.fasteners import clearance_hole
from cad.part import BuiltPart
from cad.parts.coxa_bracket import _zcyl
from cad.parts.femur import _OVER


@functools.cache
def build() -> BuiltPart:
    solid = _zcyl(P.DECK_POST_D / 2, P.BODY_TOP_Z, P.DECK_Z)
    solid -= clearance_hole(P.DECK_Z - P.BODY_TOP_Z + 2 * _OVER).moved(Location((0, 0, P.BODY_TOP_Z - _OVER)))
    solid = Part(solid.wrapped)
    bb = solid.bounding_box()
    return BuiltPart(
        name="deck_post", solid=solid, material=P.BODY_MATERIAL, print_class="frame",
        print_location=Location((-bb.min.X, -bb.min.Y, -bb.min.Z)),
        datums={"top": Location((0, 0, P.DECK_Z))},
        screws=[], nuts=0, nut_pockets=[],
    )
