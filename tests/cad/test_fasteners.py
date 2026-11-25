import math

import pytest
from build123d import Align, Box, Location

from cad.fasteners import (
    bearing_seat,
    clearance_hole,
    counterbore,
    nut_pocket,
    nut_slot,
    nut_wall_violations,
    screw_length,
)


def test_screw_length():
    assert screw_length(5.0) == 8 and screw_length(10.0) == 16
    with pytest.raises(ValueError):
        screw_length(40.0)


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
