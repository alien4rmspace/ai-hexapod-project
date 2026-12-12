"""Task 1 of the 2026-12-11 arm-carry plan: the carried items, placed in the jaws."""
import math

import numpy as np
import pytest

from cad import arm, arm_rest, carry, so101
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


# --- Task 2: where the claws touch each item, and the grip's lever ---

needs_steps = pytest.mark.skipif(not so101.steps_present(), reason=arm.steps_missing())


def test_gripper_frame_mapping_matches_the_tool_transform():
    """The tool frame in the gripper frame (approach = -z, closing = +x, y = y, tool point P.TWIN_TOOL_POS) puts an
    item's points where hexapod.arm's tool_transform puts them, at several joint angles."""
    for q in (P.ARM_STOW_DEG, (10.0, -30.0, 40.0, 20.0, -15.0, 25.0)):
        rad = np.radians(q)
        t_tool = harm.tool_transform(rad)
        body = harm._site()[0]
        t_grip = harm.link_transforms(rad)[body]
        for it in carry.ITEMS:
            tool_pts = carry.item_tris_tool(it).reshape(-1, 3)
            want = tool_pts @ t_tool[:3, :3].T + t_tool[:3, 3] * 1000
            grip_pts = carry.item_tris_gripper(it).reshape(-1, 3)
            got = grip_pts @ t_grip[:3, :3].T + t_grip[:3, 3] * 1000
            assert got == pytest.approx(want, abs=0.05), it.name


@needs_steps
@pytest.mark.parametrize("name", [i.name for i in carry.ITEMS])
def test_claws_touch_at_the_contact_angle(name):
    """Review Focus 2: just open of the contact the claws clear the item; just closed of it their surfaces cross."""
    it = carry.item(name)
    deg = carry.contact_deg(it)
    assert carry.claw_gap_mm(it, deg + 0.5) > carry.CONTACT_TOL
    assert carry.claw_gap_mm(it, deg - 0.5) == 0.0


@needs_steps
def test_contact_angles_in_the_expected_band():
    assert 10.0 <= carry.contact_deg(carry.item("box")) <= 18.0     # the pick closes to about 13-14 deg
    assert 15.0 <= carry.contact_deg(carry.item("can")) <= 25.0     # the builder check's hand figure: about 19
    assert carry.contact_deg(carry.item("can")) > carry.contact_deg(carry.item("box"))


@needs_steps
@pytest.mark.slow
def test_contact_angles_and_lever_are_measured():
    for it in carry.ITEMS:
        assert P.ARM_CARRY_CONTACT_DEG[it.name] == pytest.approx(carry.contact_deg(it), abs=0.01), it.name
    assert P.ARM_CARRY_GRIP_LEVER_MM == pytest.approx(
        max(carry.grip_lever_mm(it) for it in carry.required_items()), abs=0.1)


@needs_steps
def test_lever_inside_the_claw():
    for it in carry.required_items():
        assert 40.0 <= carry.grip_lever_mm(it) <= 90.4 + 0.5    # the claw's full reach, cad.claw.lever_mm


# --- Task 4: the carry's exact rules ---

@needs_steps
def test_only_the_jaws_and_the_item_may_hide():
    """Review Focus 3: the allowed blockers are the item and the jaw links' parts, never the palm or the camera's."""
    names = carry.allowed_blocker_names(P.ARM_STOW_DEG, carry.item("bottle"))
    assert names and all(n.startswith("item ") or n.split(" ")[0] in so101.JAW_LINKS for n in names)


@needs_steps
def test_carry_look_at_the_stow():
    """At the stow (the jaws at the bottle's contact angle), the robot hides nothing and the bottle hides some."""
    look = carry.carry_look(P.ARM_STOW_DEG, carry.item("bottle"))
    assert look.robot_blocked == 0 and look.out_of_view == 0 and look.hidden > 0.0 and look.points == 112


@needs_steps
def test_standing_bottle_breaks_the_front_reach_at_the_stow():
    assert any("item bottle standing" in p and "ARM_STOW_FRONT_REACH" in p
               for p in carry.carry_box_problems(P.ARM_STOW_DEG, carry.item("bottle standing")))


@needs_steps
def test_item_not_paired_with_what_holds_it():
    pairs = carry.carry_pairs(P.ARM_STOW_DEG, carry.item("can"))
    held = [b if a.part == "item" else a for a, b in pairs if "item" in (a.part, b.part)]
    assert held and not any(o.part in so101.GRIPPER_LINKS for o in held)


def test_carry_hold_uses_the_carry_caps_and_the_item_centre():
    it, q = carry.item("bottle standing"), P.ARM_STOW_DEG
    h = carry.carry_hold(q, it)
    want = arm_rest.rest_hold(carry.item_q(q, it), 0.150, caps=harm.carry_torque_limits(),
                              item_point=carry.item_centre(it, q))
    assert h.at_seat == pytest.approx(want.at_seat)


def test_grip_holds():
    holds, need, cap = carry.grip_reading()
    assert holds and need <= cap and need == pytest.approx(harm.grip_need_nm())


# --- Task 5: the screen, the ranking and the search ---

def _pose(hidden, load, z=0.0, tag=0.0):
    return carry.CarryPose(hidden, load, z, (0.0, tag, 0.0, 0.0, 0.0, 0.0))


def test_ranking_takes_the_easiest_within_the_tolerance():
    a, b, c = _pose(0.10, 0.9, tag=1), _pose(0.13, 0.5, tag=2), _pose(0.20, 0.1, tag=3)
    assert carry._pick([a, b, c], lambda q: True) == b.q


def test_ranking_least_is_the_first_that_passes():
    a, b, c = _pose(0.10, 0.9, tag=1), _pose(0.13, 0.5, tag=2), _pose(0.17, 0.1, tag=3)
    assert carry._pick([a, b, c], lambda q: q != a.q) == c.q      # least 0.13, band to 0.18


def test_ranking_none_when_nothing_passes():
    assert carry._pick([_pose(0.1, 0.1)], lambda q: False) is None


def test_rolls():
    rolls = carry.carry_rolls_deg()
    assert len(rolls) == 13 and np.diff(rolls) == pytest.approx(15.0)


@needs_steps
@pytest.mark.slow
def test_carry_is_the_search_result():
    assert carry.carry_search() == pytest.approx(P.ARM_CARRY_DEG, abs=0.5)


@needs_steps
def test_carry_pose_passes_every_rule():
    assert carry.carry_passes(P.ARM_CARRY_DEG)


@needs_steps
def test_fold_clearance_counts_the_pad_off_the_seat():
    """Ruling R11 (the raised carry): off the seat nothing holds the forearm on its pad, so the carry's fold clearance
    holds it ARM_STOW_CLEAR from the pad too. At 87 deg, 1.28 deg open of the seat, the forearm's wrist motor holder
    comes ~2 mm from the pad: the stow's fold clearance (no pad) passes there and the carry's fails. On the seat the
    carry's is the stow's."""
    near = (*P.ARM_STOW_DEG[:2], 87.0, *P.ARM_STOW_DEG[3:])
    assert arm_rest.fold_clearance(near).mm >= P.ARM_STOW_CLEAR
    gap = carry.carry_fold_clearance(near)
    assert gap.mm < P.ARM_STOW_CLEAR and "arm_rest_pad" in gap.b
    assert carry.carry_fold_clearance(P.ARM_STOW_DEG).mm == pytest.approx(arm_rest.fold_clearance(P.ARM_STOW_DEG).mm)


def test_search_picks_by_the_ranking_or_stops(monkeypatch):
    """carry_search on a stubbed screen (no STEPs): the ranking's pick (_pick with carry_passes), or the hard stop
    (_no_carry's text) when the screen keeps nothing."""
    a, b = _pose(0.10, 0.9, tag=1), _pose(0.12, 0.5, tag=2)
    monkeypatch.setattr(arm, "_need_steps", lambda: None)
    monkeypatch.setattr(carry, "carry_passes", lambda q: True)
    monkeypatch.setattr(carry, "carry_screen", lambda: (a, b))
    carry.carry_search.cache_clear()
    try:
        assert carry.carry_search() == b.q
        carry.carry_search.cache_clear()
        monkeypatch.setattr(carry, "carry_screen", lambda: ())
        with pytest.raises(ValueError, match="keeps none of the grid's"):
            carry.carry_search()
    finally:
        carry.carry_search.cache_clear()


@needs_steps
def test_carry_footprint_inside_the_rgb_view():
    """The bottle's and the jaws' corners in the RGB view at ARM_CARRY_DEG lie inside the lens's field of view, as
    angles from the optical axis (width, then height)."""
    w0, w1, h0, h1 = carry.carry_footprint(P.ARM_CARRY_DEG, carry.item("bottle"))
    half_w, half_h = (a / 2 for a in P.CAMERA_RGB_FOV_DEG)
    assert -half_w <= w0 < w1 <= half_w and -half_h <= h0 < h1 <= half_h
