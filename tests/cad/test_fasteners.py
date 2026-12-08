import math

import pytest
from build123d import Align, Box, Location

from cad import params as P
from cad.fasteners import (
    NutSlot,
    bearing_seat,
    clearance_hole,
    counterbore,
    countersink,
    nut_pocket,
    nut_slot,
    nut_wall_violations,
    screw_length,
)


def test_screw_length():
    assert screw_length(5.0) == 8 and screw_length(10.0) == 16
    with pytest.raises(ValueError):
        screw_length(40.0)
    # a grip that needs exactly a stocked length takes it, despite float noise in the stack sums
    exact = 10 - P.M3_NUT_H - P.M3_PROTRUDE
    assert screw_length(exact + 1e-12) == 10 and screw_length(-42.9 + 50.0) == 10


def test_nut_pocket_size():
    bb = nut_pocket().bounding_box()
    assert sorted([bb.size.X, bb.size.Y]) == pytest.approx([5.8, 5.8 / math.cos(math.radians(30))], abs=0.01)
    assert bb.size.Z == pytest.approx(2.8)
    assert bb.size.X == pytest.approx(5.8, abs=0.01)  # flats perpendicular to x
    assert bb.min.Z == pytest.approx(0.0)


def test_bearing_seat_diameter():
    assert bearing_seat().bounding_box().size.X == pytest.approx(10.2)
    assert bearing_seat().bounding_box().size.Z == pytest.approx(4.0)


def test_holes_and_slot():
    h = clearance_hole(7.0).bounding_box()
    assert h.size.X == pytest.approx(3.4) and h.size.Z == pytest.approx(7.0) and h.min.Z == pytest.approx(0.0)
    c = counterbore(3.0).bounding_box()
    assert c.size.X == pytest.approx(5.8) and c.size.Z == pytest.approx(3.0)
    s = nut_slot(12.0).bounding_box()
    assert s.max.X == pytest.approx(12.0) and s.size.Z == pytest.approx(2.8)
    assert s.size.Y >= 5.8 - 0.01


def test_countersink_is_a_90_degree_cone():
    """An ISO 10642 M3's flush seat: the M3_CLEAR hole up to `depth` and a 90 deg cone from Ø(M3_CSK_D + FIT_SLIP)
    at its top down to the hole. At the head's radius it is open just under the top and closed 1 mm lower."""
    depth = 3.0
    c = countersink(depth)
    bb = c.bounding_box()
    assert bb.min.Z == pytest.approx(0.0) and bb.max.Z == pytest.approx(depth)
    assert bb.size.X == pytest.approx(P.M3_CSK_D + P.FIT_SLIP)
    r = P.M3_CSK_D / 2
    assert c.is_inside(Location((r, 0, depth - 0.1)).position)
    assert not c.is_inside(Location((r, 0, depth - 1.1)).position)
    assert c.is_inside(Location((P.M3_CLEAR / 2 - 0.1, 0, 0.1)).position)          # the hole under it


def test_nut_wall_check():
    block = Box(20, 20, 10, align=(Align.CENTER, Align.CENTER, Align.MIN))
    centred = Location((0, 0, 0))
    near_edge = Location((10 - 1 - 2.9, 0, 0))   # 1 mm of wall left
    assert nut_wall_violations(block - nut_pocket().moved(centred), [centred]) == []
    assert nut_wall_violations(block - nut_pocket().moved(near_edge), [near_edge]) == [0]


def test_nut_wall_check_ignores_coaxial_bolt_hole():
    block = Box(20, 20, 10, align=(Align.CENTER, Align.CENTER, Align.MIN))
    centred = Location((0, 0, 0))
    near_edge = Location((10 - 1 - 2.9, 0, 0))
    for loc, expected in ((centred, []), (near_edge, [0])):
        cut = block - nut_pocket().moved(loc) - clearance_hole(10.0).moved(loc)
        assert nut_wall_violations(cut, [loc]) == expected


def _slotted_block(face_wall: float, side_wall: float, slot: NutSlot, far_wall: float | None = None):
    """A block holding a side-loaded nut slot (channel along +x out of the block, the slot's own depth) and its bolt
    hole, with `face_wall` of material on each face of the slot (`far_wall` on its far face, if given) and
    `side_wall` beside the channel."""
    d, af = slot.depth, P.M3_NUT_AF
    far = face_wall if far_wall is None else far_wall
    block = Box(20, af + 2 * side_wall, d + face_wall + far, align=(Align.MAX, Align.CENTER, Align.MIN))
    block = block.moved(Location((8, 0, -face_wall)))
    bolt = clearance_hole(d + face_wall + far + 2).moved(Location((0, 0, -face_wall - 1)))
    return block - nut_slot(10.0, d).moved(slot) - bolt


def test_nut_slot_wall_check():
    """R21: a slot needs M3_NUT_WALL on both faces and beside its channel; its channel is open."""
    slot = NutSlot(Location((0, 0, 0)))
    w = P.M3_NUT_WALL
    assert P.M3_NUT_DEPTH >= P.M3_NUT_H + P.FIT_SLIP                      # the nut slides in
    assert nut_wall_violations(_slotted_block(w + 0.1, w + 0.1, slot), [slot]) == []
    assert nut_wall_violations(_slotted_block(w - 0.5, w + 0.1, slot), [slot]) == [0]   # thin face
    assert nut_wall_violations(_slotted_block(w + 0.1, w - 0.5, slot), [slot]) == [0]   # thin side
    # judged as a plain pocket, the same slot fails: its channel side is open
    plain = Location((0, 0, 0))
    assert nut_wall_violations(_slotted_block(w + 0.1, w + 0.1, slot), [plain]) == [0]


def test_nut_slot_marks_a_location():
    base = Location((1, 2, 3), (0, 90, 0))
    slot = NutSlot(base)
    assert isinstance(slot, Location)
    assert tuple(slot.position) == pytest.approx(tuple(base.position))
    assert tuple(slot.z_axis.direction) == pytest.approx(tuple(base.z_axis.direction))
    assert slot.depth == P.M3_NUT_DEPTH                                     # a plain nut's, unless given


def test_deeper_slot_is_probed_at_its_own_depth():
    """Ruling S3: a nyloc's slot (M3_NYLOC_H + FIT_SLIP = 4.3 thick, jaw B's pin) is cut and probed at its NutSlot's
    depth. Walled on both faces at that depth it passes; probed as a plain nut's 2.8 slot, its extra 1.5 reads as a
    missing far wall; a far wall thinned under M3_NUT_WALL at its own depth fails."""
    deep = P.M3_NYLOC_H + P.FIT_SLIP
    assert deep == pytest.approx(4.3)
    assert nut_slot(12.0, deep).bounding_box().size.Z == pytest.approx(deep)
    slot = NutSlot(Location((0, 0, 0)), depth=deep)
    assert slot.depth == deep
    w = P.M3_NUT_WALL
    good = _slotted_block(w + 0.1, w + 0.1, slot)
    assert nut_wall_violations(good, [slot]) == []
    assert nut_wall_violations(good, [NutSlot(Location((0, 0, 0)))]) == [0]     # at 2.8: the slot's rest is a hole
    assert nut_wall_violations(_slotted_block(w + 0.1, w + 0.1, slot, far_wall=w - 0.5), [slot]) == [0]
