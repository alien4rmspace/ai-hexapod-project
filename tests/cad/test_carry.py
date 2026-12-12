"""Task 1 of the 2026-12-11 arm-carry plan: the carried items, placed in the jaws."""
import math

import numpy as np
import pytest

from cad import carry
from cad import params as P
from hexapod import arm as harm


def test_items_and_which_are_required():
    assert [i.name for i in carry.ITEMS] == ["box", "can", "bottle", "can standing", "bottle standing"]
    assert [i.name for i in carry.required_items()] == ["box", "can", "bottle"]


def test_centres_of_standing_items_hang_past_the_grasp_point():
    assert carry.centre_offset_mm(carry.item("can")) == 0.0
    assert carry.centre_offset_mm(carry.item("can standing")) == pytest.approx(41.0)
    assert carry.centre_offset_mm(carry.item("bottle standing")) == pytest.approx(82.5)


@pytest.mark.parametrize("name, lo, hi", [
    ("box", (-20, -30, -20), (20, 30, 20)),
    ("can", (-33, -61, -33), (33, 61, 33)),
    ("bottle", (-32.5, -102.5, -32.5), (32.5, 102.5, 32.5)),
    ("can standing", (-20, -33, -33), (102, 33, 33)),
    ("bottle standing", (-20, -32.5, -32.5), (185, 32.5, 32.5))])
def test_items_in_the_tool_frame(name, lo, hi):
    """Review Focus 1: a lying cylinder's length runs along the tool frame's y (the jaws' hinges)."""
    pts = carry.item_tris_tool(carry.item(name)).reshape(-1, 3)
    assert pts.min(0) == pytest.approx(lo, abs=0.6) and pts.max(0) == pytest.approx(hi, abs=0.6)


def test_item_placed_at_the_tool_point():
    q = P.ARM_STOW_DEG
    t = harm.tool_transform(np.radians(q))
    for it in carry.ITEMS:
        want = t[:3, 3] + carry.centre_offset_mm(it) / 1000 * t[:3, 0]
        assert carry.item_centre(it, q) == pytest.approx(want, abs=1e-9)
        bb = carry.item_solid(it, q).bounding_box()
        assert np.array(tuple(bb.center())) / 1000 == pytest.approx(want, abs=1e-3)


def test_can_solid_volume():
    assert carry.item_solid(carry.item("can"), P.ARM_STOW_DEG).volume == pytest.approx(
        math.pi * 33 ** 2 * 122, rel=1e-3)
