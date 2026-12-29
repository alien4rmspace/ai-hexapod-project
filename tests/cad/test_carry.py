"""Task 1 of the 2026-12-11 arm-carry plan: the carried items, placed in the jaws."""
import math

import numpy as np
import pytest

from cad import arm, arm_rest, carry, so101, wrist_camera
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


@pytest.mark.parametrize("name", [i.name for i in carry.ITEMS])
def test_item_solid_lies_as_its_triangles(name):
    """T1 of the final review: item_solid_tool's bounding box (what rules 1 and 3 read) is item_tris_tool's extents
    (what the look and the footprint read), item by item, to 0.01 mm: a wrong Rot would quietly stand a lying cylinder
    up for rules 1 and 3 alone. A cylinder's facets reach its radius on both cross axes (CYLINDER_SEGMENTS is a
    multiple of 4)."""
    it = carry.item(name)
    bb = carry.item_solid_tool(it).bounding_box()
    pts = carry.item_tris_tool(it).reshape(-1, 3)
    assert (bb.min.X, bb.min.Y, bb.min.Z) == pytest.approx(tuple(pts.min(0)), abs=0.01)
    assert (bb.max.X, bb.max.Y, bb.max.Z) == pytest.approx(tuple(pts.max(0)), abs=0.01)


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
    """ARM_CARRY_DEG is the search's pick, or ties with it on the ranking's hidden share and load. Trading the lift for
    the elbow at the same sum (-85, -10 for -90, -5) turns the gripper the same way, so the wrist flex, the most loaded,
    holds the same torque: such poses differ only by rounding (1e-16), which the masses of 2026-12-28 tipped to
    (-90, -5). The user approved (-85, -10), so it stays; a pose that hides less or loads less fails here."""
    def ranked(q):
        items = carry.required_items()
        return max(carry.carry_look(q, it).hidden for it in items), max(carry._load(q, it) for it in items)
    assert ranked(P.ARM_CARRY_DEG) == pytest.approx(ranked(carry.carry_search()), abs=1e-9)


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


FOOTPRINT_GRID = 40      # the footprint test samples each of the item's triangles on this barycentric grid (861 points)
AXIS_SAMPLES = 201       # and the item's centre line at this many points
ANGLE_TOL = 1e-6         # deg: a sample on the footprint's edge may read this far past it in floating point


def _view_angles(points, lens, axes):
    """deg: the points (any shape (..., 3), torso frame, mm) in the RGB lens's view (wrist_camera.in_view), each as its
    angle from the optical axis across the image (camera x) and up/down it (camera y)."""
    d = (np.asarray(points, dtype=float).reshape(-1, 3) - lens) @ axes
    d = d[wrist_camera.in_view(d, P.CAMERA_RGB_FOV_DEG)]
    return np.degrees(np.arctan2(d[:, 0], d[:, 2])), np.degrees(np.arctan2(d[:, 1], d[:, 2]))


@needs_steps
@pytest.mark.parametrize("name", [i.name for i in carry.required_items()])
def test_carry_footprint_bounds_what_the_camera_sees(name):
    """I2 of the final review: carry_footprint bounds every point of the held item and the jaws that the RGB lens sees
    at ARM_CARRY_DEG, not only the triangles' corners in view (a lying cylinder's corners all lie on its end caps, both
    out of view, so the bottle had none). Points sampled along the item's centre line (the tool frame's y through the
    tool point, over the item's length), over its surface (each triangle of item_tris on a FOOTPRINT_GRID barycentric
    grid) and at every jaw link part's triangles' centroids (cad.carry._jaw_parts), those in view, lie inside the
    footprint as angles from the optical axis; each set has some in view."""
    it = carry.item(name)
    w0, w1, h0, h1 = carry.carry_footprint(P.ARM_CARRY_DEG, it)
    lens, axes = arm._look_frame(carry.item_q(P.ARM_CARRY_DEG, it))
    tool = harm.tool_transform(np.radians(P.ARM_CARRY_DEG))
    half = carry.item_tris_tool(it)[..., 1].max()
    line = tool[:3, 3] * 1000 + np.linspace(-half, half, AXIS_SAMPLES)[:, None] * tool[:3, 1]
    tris, n = carry.item_tris(it, P.ARM_CARRY_DEG), FOOTPRINT_GRID
    w = np.array([(i / n, j / n) for i in range(n + 1) for j in range(n + 1 - i)])
    surface = tris[:, :1] + w[None, :, :1] * (tris[:, 1:2] - tris[:, :1]) + w[None, :, 1:] * (tris[:, 2:] - tris[:, :1])

    def inside(what, pts):
        across, up = _view_angles(pts, lens, axes)
        assert len(across), what
        assert w0 - ANGLE_TOL <= across.min() and across.max() <= w1 + ANGLE_TOL, (what, across.min(), across.max())
        assert h0 - ANGLE_TOL <= up.min() and up.max() <= h1 + ANGLE_TOL, (what, up.min(), up.max())
    inside("centre line", line)
    inside("surface", surface)
    inside("jaws", np.concatenate([t.mean(axis=1) for _, t in carry._jaw_parts(carry.item_q(P.ARM_CARRY_DEG, it))]))
