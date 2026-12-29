"""Task 4 (spec D5, D6, D8; D4, the lidar's shadow, is retired): the real SO-101 in the CAD: the stowed pose and its
search, the pick poses against the robot and the arm's mass. The arm on the pan turntable unit (the 2026-12-10
turntable spec 5.7, 5.9, 5.11; Task 6 moved these from tests/cad/test_arm_base.py with the stock base's retirement):
the unit as the arm's base, the shoulder sweep against it, the pan lead up its channel and the plugs. The tests that
need the SO-101 STEPs skip without them; the statics, the reach, the CoM margins and the mass numbers don't need
them."""
import math
import struct
import xml.etree.ElementTree as ET
from pathlib import Path

import numpy as np
import pytest
from build123d import Location

from types import SimpleNamespace

from cad import arm, arm_screen, assembly, checks, mass_report, so101, turntable, vendor_parts, wrist_camera
from cad import params as P
from hexapod import arm as harm
from hexapod.cad_props import load_mass_properties
from hexapod.config import arm_servos

needs_steps = pytest.mark.skipif(not so101.steps_present(), reason=arm.steps_missing())
needs_official_steps = pytest.mark.skipif(not so101.official_steps_present(), reason=arm.official_steps_missing())
needs_meshes = pytest.mark.skipif(not so101.assets_present(), reason=so101.assets_missing())
needs_servo_step = pytest.mark.skipif(not vendor_parts.load("sts3215").from_step,
                                      reason="cad/vendor/STS3215_03a.step isn't here")

SUSTAINED = np.array([s.sustained_fraction * s.stall_torque for s in arm_servos()])
FOLDED = (0.0, -60.0, 90.0, 90.0, 0.0, P.TWIN_GRIPPER_RANGE_DEG[0])   # the forearm folded back over the upper arm,
                                                # the wrist flexed down: the wrist meets the shoulder-lift servo (links
                                                # that share no joint); the gripper at the twin range's closed end


def _solids(q_deg):
    """Every turning link's solids at q (deg), torso frame, by "<link> <label>" (link_solids' labels: a mesh placed
    again on a link "<mesh>_2"), every one of them: no two share a key."""
    locs = arm.link_locations(np.radians(q_deg))
    items = [(f"{link} {label}", s.moved(locs[link])) for link, labelled in arm.link_solids().items()
             for label, s in labelled]
    out = dict(items)
    assert len(out) == len(items), [name for name, _ in items]
    return out


# --- a mimic link (twin-jaw G9) ---

def test_link_joints_follow_a_mimic():
    """item_torques poses each link by the joints its frame depends on: jaw B's are the moving jaw's, all six,
    since its own joint follows the gripper's."""
    assert arm._link_joints()["jaw_b"] == arm._link_joints()["moving_jaw_so101_v1"] == (0, 1, 2, 3, 4, 5)
    assert arm._link_joints()["gripper"] == (0, 1, 2, 3, 4)


# --- the stowed pose (D5) ---

@needs_steps
@pytest.mark.slow
def test_stow_is_the_search_result():
    assert arm.stow_search() == pytest.approx(P.ARM_STOW_DEG, abs=0.5)


@needs_steps
def test_stow_clear_and_boxed():
    """The stowed arm clears the robot (the body, deck, Jetson, the arm base, the legs over the walk gait at
    every coxa angle) and itself by ARM_STOW_CLEAR, and keeps its box (rule 4, F1), solid by solid: above the top
    plate; the gripper links' (so101.GRIPPER_LINKS) at most ARM_STOW_FRONT_REACH past the front feet, the others'
    behind them; the jaw links' (so101.JAW_LINKS) within ARM_STOW_JAW_HALF_Y of the centre line, and past
    ARM_STOW_HALF_Y only with their lowest z at the legs' top + ARM_STOW_CLEAR or above; the others' within
    ARM_STOW_HALF_Y."""
    from cad import body
    r = arm.stow_report(P.ARM_STOW_DEG)
    assert arm.sweep_clears(r, P.ARM_STOW_CLEAR), r
    front, above_legs = harm.front_feet_x() * 1000, body.leg_max_z() + P.ARM_STOW_CLEAR
    for name, s in _solids(P.ARM_STOW_DEG).items():
        link, bb = name.split(" ")[0], s.bounding_box()
        wide = max(-bb.min.Y, bb.max.Y)
        assert bb.min.Z >= P.BODY_TOP_Z, name
        assert bb.max.X <= front + (P.ARM_STOW_FRONT_REACH if link in so101.GRIPPER_LINKS else 0.0), name
        if link in so101.JAW_LINKS:
            assert wide <= P.ARM_STOW_JAW_HALF_Y, name
            assert wide <= P.ARM_STOW_HALF_Y or bb.min.Z >= above_legs, name
        else:
            assert wide <= P.ARM_STOW_HALF_Y, name
    assert arm.stow_box_problems(P.ARM_STOW_DEG) == []


@needs_steps
def test_stow_box_problems_name_the_broken_bound():
    """Poses that break the box (rule 4) are reported, each pose's bound among its problems (these poses break two or
    three: the gripper's reach, and the camera's |y| at roll 0): reaching out ahead (the gripper past
    ARM_STOW_FRONT_REACH, or another part ahead of the front feet), swung sideways past ARM_STOW_HALF_Y, and (reaching
    down) under the top plate."""
    ahead = arm.stow_box_problems((0.0, 0.0, 0.0, 0.0, 0.0, -10.0))
    assert any("ARM_STOW_FRONT_REACH" in p or "ahead of the front feet" in p for p in ahead), ahead
    aside = arm.stow_box_problems((90.0, *P.ARM_STOW_DEG[1:]))
    assert any("ARM_STOW_HALF_Y" in p for p in aside), aside
    down = arm.stow_box_problems((0.0, 40.0, 0.0, 0.0, 0.0, -10.0))
    assert any("under the top plate" in p for p in down), down


def test_gripper_links():
    """F14: the gripper link and the links it carries, defined once (so101, links() order), and the jaw links among
    them: both jaws, each with its claw (the palm, the camera and its bracket ride on the gripper link)."""
    assert so101.GRIPPER_LINKS == ("gripper", "moving_jaw_so101_v1", "jaw_b")
    assert [l.name for l in so101.links() if l.name in so101.GRIPPER_LINKS] == list(so101.GRIPPER_LINKS)
    assert so101.JAW_LINKS == so101.GRIPPER_LINKS[1:]
    assert not hasattr(wrist_camera, "_GRIPPER_LINKS")


def _boxed(**keys):
    """stow_extents' values with every bound kept (rule 4), but the keys given."""
    front = arm.stow_front_x()
    e = {"min_z": (P.BODY_TOP_Z + 10.0, "a low solid"), "max_x": (front - 10.0, "a front solid"),
         "gripper_max_x": (front + 10.0, "a gripper solid"), "max_abs_y": (40.0, "a wide solid"),
         "jaw_max_abs_y": (40.0, "a jaw solid"), "jaw_wide_min_z": None}
    return {**e, **keys}


def test_box_lets_the_gripper_reach(monkeypatch):
    """Rule 4: the gripper links reach up to ARM_STOW_FRONT_REACH past the front feet; every other part stays behind
    them. Each broken bound is one problem, naming it."""
    front = arm.stow_front_x()

    def problems(**keys):
        monkeypatch.setattr(arm, "stow_extents", lambda q: _boxed(**keys))
        return arm.stow_box_problems(P.ARM_STOW_DEG)
    assert problems() == []
    assert problems(gripper_max_x=(front + 79.9, "gripper gemini_336")) == []
    reach = problems(gripper_max_x=(front + 80.1, "gripper gemini_336"))
    assert len(reach) == 1 and "ARM_STOW_FRONT_REACH" in reach[0] and "gripper gemini_336" in reach[0], reach
    ahead = problems(max_x=(front + 0.1, "wrist wrist_roll_pitch_so101_v2"))
    assert len(ahead) == 1 and "ahead of the front feet" in ahead[0], ahead


def test_box_lets_the_open_jaws_out_above_the_legs(monkeypatch):
    """F1 (the user's decision of 2026-12-06): the jaw links may stand past ARM_STOW_HALF_Y, but only with their
    lowest z at the legs' top + ARM_STOW_CLEAR or above, and within ARM_STOW_JAW_HALF_Y; every other part keeps
    ARM_STOW_HALF_Y. Inside it the legs' height doesn't apply. The legs' top is patched: no solids needed."""
    from cad import body
    monkeypatch.setattr(body, "leg_max_z", lambda: 128.79)
    above = 128.79 + P.ARM_STOW_CLEAR

    def problems(**keys):
        monkeypatch.setattr(arm, "stow_extents", lambda q: _boxed(**keys))
        return arm.stow_box_problems(P.ARM_STOW_DEG)
    jaw = (111.9, "jaw_b gripper_claw")
    assert problems(jaw_max_abs_y=jaw, jaw_wide_min_z=(above + 0.1, "jaw_b gripper_claw")) == []
    low = problems(jaw_max_abs_y=jaw, jaw_wide_min_z=(above - 0.1, "jaw_b gripper_claw"))
    assert len(low) == 1 and "the legs' top" in low[0], low
    wide = problems(jaw_max_abs_y=(120.1, "jaw_b gripper_claw"), jaw_wide_min_z=(above + 0.1, "jaw_b gripper_claw"))
    assert len(wide) == 1 and "ARM_STOW_JAW_HALF_Y" in wide[0], wide
    assert problems(jaw_max_abs_y=(55.0, "jaw_b gripper_claw"), jaw_wide_min_z=None) == []
    camera = problems(max_abs_y=(60.1, "gripper gemini_336"))
    assert len(camera) == 1 and "ARM_STOW_HALF_Y" in camera[0] and "ARM_STOW_JAW_HALF_Y" not in camera[0], camera


def test_forward_rule():
    """Rule 2: the approach axis points down and, in plan view, within ARM_STOW_APPROACH_YAW_DEG (15) of +x, at any
    pitch. Float noise at level isn't down (F3)."""
    t14, t16 = math.radians(14.0), math.radians(16.0)
    assert arm.forward_ok(np.array([math.cos(t14), math.sin(t14), -0.5]))
    assert not arm.forward_ok(np.array([math.cos(t16), math.sin(t16), -0.5]))
    assert not arm.forward_ok(np.array([1.0, 0.0, 0.01]))
    assert not arm.forward_ok(np.array([1.0, 0.0, -7.5e-16]))
    assert arm.forward_ok(np.array([math.cos(t14), -math.sin(t14), -0.9]))


def test_forward_rule_at_the_level_pose():
    """F3: with the lift, the seat and the wrist flex summing to 0 the approach axis is level, its z float noise, and
    it doesn't point down."""
    q = (0.0, -80.0, P.ARM_REST_SEAT_DEG, 80.0 - P.ARM_REST_SEAT_DEG, -90.0, arm.open_gripper_deg())
    axis = arm.approach_axis(q)
    assert abs(axis[2]) < 1e-9
    assert not arm.forward_ok(axis)


def test_approach_axis_is_the_tool_sites_x():
    """The approach axis (the gripper link's -z) is the tool site's x axis (gripperframe: so101.site, placed by
    hexapod.arm.link_transforms), at 5 random poses within the joint ranges."""
    lim = np.degrees(harm.joint_limits())
    body, _, quat = so101.site("gripperframe")
    for q in lim[:, 0] + np.random.default_rng(0).random((5, len(harm.ARM_JOINTS))) * (lim[:, 1] - lim[:, 0]):
        want = harm.link_transforms(np.radians(q))[body][:3, :3] @ harm._quat_matrix(quat)[:, 0]
        assert np.abs(arm.approach_axis(q) - want).max() <= 1e-9, q


def test_look_pitch(monkeypatch):
    """The camera's pitch is its optical axis's angle below horizontal, deg (down positive)."""
    t = math.radians(15.0)
    monkeypatch.setattr(arm, "look_axis", lambda q: np.array([math.cos(t), 0.0, -math.sin(t)]))
    assert arm.look_pitch_deg(P.ARM_STOW_DEG) == pytest.approx(15.0, abs=1e-9)


def test_camera_box_counts_against_the_rest():
    """Review Focus 5: the camera rides raised on the gripper's +y face, so a wrist rolled +-90 can put it beside the
    forearm or the pad. Neither shares a joint with the gripper, so the screen holds each of the camera's two boxes
    (the last two of ARM_COLLISION["gripper"]) to each of the pad's two (the last two of ARM_COLLISION["upper_arm"])
    and to each of the forearm's (lower_arm)."""
    links = [b[0] for b in arm_screen.collision_boxes()]
    at = {link: [i for i, name in enumerate(links) if name == link] for link in set(links)}
    camera = at["gripper"][-len(P.CAMERA_COLLISION):]
    pad = at[P.ARM_REST_LINK][-len(P.ARM_REST_COLLISION):]
    assert len(camera) == 2 and len(pad) == 2 and at["lower_arm"]
    pairs = {frozenset((int(i), int(j))) for i, j in zip(*arm_screen.self_pairs())}
    for c in camera:
        for other in pad + at["lower_arm"]:
            assert frozenset((c, other)) in pairs, (c, links[other])


def test_sustained_torques_follow_each_joints_servo():
    assert arm.sustained_torques() == pytest.approx(SUSTAINED)
    assert arm.sustained_torques()[harm.ARM_JOINTS.index("shoulder_lift")] == pytest.approx(1.568)
    assert arm.sustained_torques()[harm.ARM_JOINTS.index("elbow_flex")] == pytest.approx(0.9702)


def test_stow_holding_torque():
    """Rule 5 (S3): the stow's holding torque with the rest. It fails until S5 (the search's stow has the elbow at the
    seat); today's has it at 45."""
    from cad import arm_rest
    assert arm_rest.rest_hold(P.ARM_STOW_DEG).ok


def test_stowed_gripper_is_a_stow_opening():
    """Ruling SR10: the stowed gripper is one of the search's openings (stow_gripper_degs: fully open, or closed when
    no open pose passes)."""
    assert len(P.ARM_STOW_DEG) == len(harm.ARM_JOINTS)
    assert P.ARM_STOW_DEG[-1] in arm.stow_gripper_degs()
    assert harm.stow_pose() == pytest.approx(np.radians(P.ARM_STOW_DEG))


def test_stow_gripper_degs():
    """Ruling SR10: the search's openings, fully open first, then closed."""
    assert arm.stow_gripper_degs() == (arm.open_gripper_deg(), arm.closed_gripper_deg())


@needs_steps
def test_closed_end_of_the_gripper_range():
    """The arm's gripper joint closes at the twin range's closed end, -4.5 deg: jaw A's claw touches jaw B's just past
    it (the tips meet at -4.54, cad.claw.meet_deg), and is a hair apart at it (twin_jaw.finger_gap_mm, 0.123 mm),
    opening as the gripper does."""
    from cad.twin_jaw import finger_gap_mm as gap
    closed = math.degrees(harm.joint_limits()[-1, 0])
    assert closed == pytest.approx(P.TWIN_GRIPPER_RANGE_DEG[0]) == pytest.approx(-4.5)
    assert gap(closed - 0.1) == pytest.approx(0.0, abs=1e-6)
    assert 0 < gap(closed) <= 0.2
    assert gap(closed) < gap(closed + 1) < gap(closed + 10)


def test_open_gripper_deg():
    """The stowed gripper's open end (ruling SR10): the gripper joint's open end (hexapod.arm.joint_limits) rounded down
    to 0.1 deg, inside the range, and above closed_gripper_deg()."""
    lo, hi = np.degrees(harm.joint_limits()[-1])
    got = arm.open_gripper_deg()
    assert got == math.floor(hi * 10 + 1e-9) / 10 == pytest.approx(P.TWIN_GRIPPER_RANGE_DEG[1])
    assert round(got * 10) == pytest.approx(got * 10, abs=1e-9)                     # on the 0.1 deg grid
    assert lo - 1e-9 <= got <= hi + 1e-9 and hi - got < 0.1
    assert got > arm.closed_gripper_deg()


@needs_steps
def test_link_solids_carry_the_camera():
    """The gripper's solids end with the wrist camera's (spec C6): the Gemini 336 (the hull of its STL) and its bracket
    (cad.parts.wrist_cam_bracket)."""
    labels = [m for m, _ in arm.link_solids()["gripper"]]
    assert labels[-2:] == ["gemini_336", "wrist_cam_bracket"]
    assert not any(m in so101.CAMERA_MESHES for link, items in arm.link_solids().items() if link != "gripper"
                   for m, _ in items)


@needs_steps
def test_link_solids_carry_the_twin_parts():
    """The gripper link's solids are its STS3215 (the STEP) and the palm; jaw A's link, jaw A and its claw; jaw B's,
    jaw B and its claw: the twin parts built from the STEPs (cad.parts), the claw from the params, where links()
    places them."""
    from cad.parts import gripper_claw
    solids = arm.link_solids()
    assert [m for m, _ in solids["gripper"]] == ["sts3215_03a_v1", "gripper_palm", "gemini_336", "wrist_cam_bracket"]
    assert [m for m, _ in solids["moving_jaw_so101_v1"]] == ["gripper_jaw_a", "gripper_claw"]
    assert [m for m, _ in solids["jaw_b"]] == ["gripper_jaw_b", "gripper_claw"]
    assert arm.JAW_MESHES == ("gripper_jaw_a", "gripper_jaw_b", "gripper_claw")
    links = {l.name: l for l in so101.links()}
    for link, jaw in (("moving_jaw_so101_v1", "gripper_jaw_a"), ("jaw_b", "gripper_jaw_b")):
        assert [arm.label_mesh(link, label) for label, _ in solids[link]] == [jaw, "gripper_claw"]
        # the jaw and its claw stay exempt from the ground in the pick sweep (its items are "<link> <label>")
        assert all(arm._mesh(f"{link} {label}") in arm.JAW_MESHES for label, _ in solids[link])
        entries = [m for m in links[link].meshes if not m.collision]
        assert len(entries) == len(solids[link]) == 2, link
        for m, (label, s) in zip(entries, solids[link]):
            assert arm.label_mesh(link, label) == m.name
            want = arm.mesh_solid(m.name).moved(arm.frame(m.pos, m.quat)).bounding_box()
            got = s.bounding_box()
            assert (got.min - want.min).length < 1e-6 and (got.max - want.max).length < 1e-6, (link, label)
    assert arm._mesh("gripper gripper_palm") not in arm.JAW_MESHES                   # the palm isn't a finger
    assert arm.mesh_solid("gripper_claw") is gripper_claw.build().solid
    assert arm.mesh_solid("sts3215_03a_v1") is arm.step_solid("sts3215_03a_v1")


@needs_steps
def test_stow_report_is_not_blind():
    """The upper arm laid back over the Jetson meets it."""
    back = arm.stow_report((0.0, -100.0, 0.0, 0.0, 0.0, -10.0))
    assert back.collisions and any("jetson" in c.b for c in back.collisions), back
    assert not arm.sweep_clears(back, P.ARM_STOW_CLEAR)


def _self_hits(report) -> list:
    """The report's collisions between two of the arm's own solids ("<link> <label>", link_solids' labels)."""
    names = {f"{link} {label}" for link, items in arm.link_solids().items() for label, _ in items}
    return [c for c in report.collisions if c.a in names and c.b in names]


@needs_steps
def test_self_contact_is_caught():
    """At FOLDED (inside the joint ranges) the wrist's solids meet the shoulder-lift servo's: stow_report and
    pick_sweep both report a collision between two arm solids, every such collision between links that share no
    joint, the shoulder and the wrist among them."""
    lim = np.degrees(harm.joint_limits())
    assert all(lo <= v <= hi for v, (lo, hi) in zip(FOLDED, lim))
    for r in (arm.stow_report(FOLDED), arm.pick_sweep([np.radians(FOLDED)])):
        hits = _self_hits(r)
        assert hits, r
        links = [(c.a.split(" ")[0], c.b.split(" ")[0]) for c in hits]
        assert all(not arm._adjacent(a, b) for a, b in links), links
        assert any({a, b} == {"shoulder", "wrist"} for a, b in links), links


def test_screen_drops_self_contact():
    """FOLDED's lift and wrist flex are on the stow screen's grid, and its roll with the screen's level move
    (stow_rolls_deg; its elbow isn't: the screen's is the seat). The
    screen's self test (cad.arm_screen.self_clear, the ARM_COLLISION boxes of links that share no joint) fails it, its
    boxes overlapping, not only nearer than ARM_STOW_CLEAR, and FOLDED with its elbow at the seat too; stow_screen's
    result leaves that out."""
    gridded = (*FOLDED[:4], arm.stow_rolls_deg()[1], FOLDED[5])   # FOLDED at the screen's roll near 0
    seated = (*gridded[:2], P.ARM_REST_SEAT_DEG, *gridded[3:])
    for q in (FOLDED, gridded, seated):
        c, ax, _ = arm_screen.placed_boxes(arm_screen.link_transforms_many(np.radians([q])))
        assert not arm_screen.self_clear(c, ax, P.ARM_STOW_CLEAR)[0], q
        assert not arm_screen.self_clear(c, ax, 0.0)[0], q
    lift, flex = arm.stow_grid()
    assert FOLDED[1] in lift and FOLDED[3] in flex and gridded[4] in arm.stow_rolls_deg()
    assert FOLDED[0] == arm.STOW_PAN_DEG and FOLDED[5] == arm.closed_gripper_deg()
    assert FOLDED[5] in arm.stow_gripper_degs()
    assert seated not in {p.q for p in arm.stow_screen()}


def test_stow_screen_keeps_the_stow():
    """The search's cheap screen (the ARM_COLLISION boxes, every box inside its link's meshes' box) passes the stowed
    pose: the screen only drops poses the exact rules would drop too, or near them."""
    assert tuple(P.ARM_STOW_DEG) in {p.q for p in arm.stow_screen()}


def test_stow_grid():
    """Ruling SR3: the search's grid is the lift every STOW_STEP_DEG (5) and the wrist flex every STOW_FLEX_STEP_DEG (1)
    over their ranges (hexapod.arm.joint_limits); the elbow isn't gridded (it is the seat)."""
    grid = arm.stow_grid()
    assert len(grid) == 2
    lim = np.degrees(harm.joint_limits())
    for g, step, (lo, hi) in zip(grid, (5.0, 1.0), (lim[1], lim[3])):
        assert (np.diff(g) == step).all()
        assert np.array_equal(g / step, np.round(g / step))                      # on the step's multiples
        assert lo - 1e-9 <= g[0] < lo + step and hi - step < g[-1] <= hi + 1e-9      # the range, ends included
    assert (arm.STOW_STEP_DEG, arm.STOW_FLEX_STEP_DEG) == (5.0, 1.0)
    assert {-90.0, 90.0} <= set(arm.STOW_ROLLS_DEG), \
        "the camera (its right-angle plug) keeps D5's |y| band only with the wrist rolled near +-90 deg (ruling P14)"


def test_stow_rolls_are_level():
    """The search's rolls are STOW_ROLLS_DEG moved by the official model's roll offset (its wrist_roll joint's 2.79 deg),
    so at the stow (the user's choice, 2026-12-07) the jaws' closing axis (hexapod.arm.closing_axis) and the camera's
    x (its image's rows) lie level, within the rolls' rounding (STOW_ROLL_DIGITS)."""
    rolls = arm.stow_rolls_deg()
    assert np.subtract(rolls, arm.STOW_ROLLS_DEG) == pytest.approx([2.79] * 3, abs=0.006)
    assert P.ARM_STOW_DEG[4] in rolls
    level = math.sin(math.radians(0.01))
    assert abs(harm.closing_axis(np.radians(P.ARM_STOW_DEG))[2]) < level
    assert abs(arm._look_frame(P.ARM_STOW_DEG)[1][2, 0]) < level


def test_screen_poses_sit_on_the_rest():
    """Every screen pose is a ScreenPose with the pan ahead, the elbow at the seat itself (rest_hold counts the forearm
    seated only within 0.05 deg of it) and the gripper at one of the search's openings; the poses run in _rank_key's
    order, every open pose before every closed one (SR10)."""
    poses = arm.stow_screen()
    assert poses and all(isinstance(p, arm.ScreenPose) for p in poses)
    for p in poses:
        assert p.q[0] == arm.STOW_PAN_DEG and p.q[2] == P.ARM_REST_SEAT_DEG and p.q[-1] in arm.stow_gripper_degs(), p
    assert list(poses) == sorted(poses, key=arm._rank_key)
    openings = [arm.stow_gripper_degs().index(p.q[-1]) for p in poses]
    assert openings == sorted(openings)


def _screen_pose(pitch: float, com: float, gripper: float, k: int, rest_ok: bool = True) -> "arm.ScreenPose":
    """A synthetic ScreenPose at the seat, roll -90, its wrist flex k (each pose its own q)."""
    return arm.ScreenPose(com, (arm.STOW_PAN_DEG, -80.0, P.ARM_REST_SEAT_DEG, float(k), -90.0, gripper), pitch,
                          rest_ok)


def test_rank_key_orders_the_poses(look15):
    """F20, F9: _rank_key ranks by the opening (open first, SR10), then the camera's pitch nearest ARM_STOW_LOOK_DEG,
    then the CoM: an open pose at 20.0 before a closed one at 15.1; within one opening 15.4 before 14.2 before 20.0, and
    of two at 15.4 the lower CoM first, a pitch off by float noise (1e-12) counted as the same pitch."""
    o, c = arm.open_gripper_deg(), arm.closed_gripper_deg()
    closed, far = _screen_pose(15.1, 100.0, c, 1), _screen_pose(20.0, 100.0, o, 2)
    high, low = _screen_pose(15.4, 200.0, o, 3), _screen_pose(15.4, 100.0, o, 4)
    under, noisy = _screen_pose(14.2, 100.0, o, 5), _screen_pose(15.4 + 1e-12, 50.0, o, 6)
    ranked = sorted([closed, far, high, low, under, noisy], key=arm._rank_key)
    assert ranked == [noisy, low, high, under, far, closed]


def test_screen_poses_point_forward():
    """Every screen pose passes rule 2 (forward_ok of its approach axis) and its camera looks ahead (look_axis_ok)."""
    poses = arm.stow_screen()
    assert poses
    for p in poses:
        assert arm.forward_ok(arm.approach_axis(p.q)), p
        assert wrist_camera.look_axis_ok(arm.look_axis(p.q)), p


def test_screen_rest_ok_is_rest_hold(monkeypatch):
    """A screen pose's rest_ok is rule 5 exactly (cad.arm_rest.rest_hold(q).ok) and its pitch look_pitch_deg's: 20
    sampled poses (seed 0), and the first that fails rule 5, if any. The screen's poses may all pass (with the claws
    they do), so the vectorised rule (_rest_ok_many) is also held to rest_hold, row by row, on seated poses with the
    jaws closed at roll -90 that fail each of rule 5's two ways:
    - the push: the lift -15 and the wrist flex 55 to 95 (the approach 51.7 to 11.7 deg down, pointing back), where
      the elbow's push into the rest falls under ARM_STOW_SEAT_MIN_NM from flex 75 on (0.043 N*m there) while some
      F >= 0 keeps every joint within its cap;
    - the caps: pre-flight section 4's case, the lift -80 and the flex -8 to 32 (the approach 0.3 to 40.3 deg down),
      where the blades' wrist went over its cap. The claws' wrist holds 0.90 to 0.96 of it there (the pad's force at
      f_seat), and no seated pose fails on the caps alone (no F >= 0 with the push at ARM_STOW_SEAT_MIN_NM or more:
      none at pan 0 with the lift and the flex every 2.5 deg, the roll every 7 and the gripper every 10). So the rows
      are read twice: at the stow caps, then with ARM_STOW_TORQUE_FRAC patched to 0.2 in this test alone (both
      functions read the caps through hexapod.arm.stow_torque_limits). There the lift -80 rows have no F >= 0 that
      keeps the wrist within its cap, and their push is 0.78 N*m.
    Both kinds must appear: a cap failure (no F >= 0, the push enough) and a push failure (some F, the push short)."""
    from cad import arm_rest

    def held_to_rest_hold(q):
        got = arm._rest_ok_many(q, arm_screen.link_transforms_many(np.radians(q)))
        holds = [arm_rest.rest_hold(row) for row in q]
        assert list(got) == [h.ok for h in holds], (P.ARM_STOW_TORQUE_FRAC, list(got))
        return holds

    poses = arm.stow_screen()
    picked = [poses[k] for k in np.random.default_rng(0).choice(len(poses), size=min(20, len(poses)), replace=False)]
    picked += [p for p in poses if not p.rest_ok][:1]
    for p in picked:
        assert p.rest_ok == arm_rest.rest_hold(p.q).ok, p
        assert p.pitch == pytest.approx(arm.look_pitch_deg(p.q), abs=1e-9), p
    closed = arm.closed_gripper_deg()
    q = np.array([(0.0, -15.0, P.ARM_REST_SEAT_DEG, flex, -90.0, closed) for flex in np.arange(55.0, 96.0, 5.0)]
                 + [(0.0, -80.0, P.ARM_REST_SEAT_DEG, flex, -90.0, closed) for flex in np.arange(-8.0, 33.0, 5.0)])
    holds = held_to_rest_hold(q)
    with monkeypatch.context() as m:
        m.setattr(P, "ARM_STOW_TORQUE_FRAC", 0.2)
        holds += held_to_rest_hold(q)
    cap_fails = [h for h in holds if h.f_range is None and h.push_nm >= P.ARM_STOW_SEAT_MIN_NM]
    push_fails = [h for h in holds if h.f_range is not None and h.push_nm < P.ARM_STOW_SEAT_MIN_NM]
    assert cap_fails and push_fails, (len(cap_fails), len(push_fails))


# --- the look-ahead view (spec C4 of the wrist-camera design) ---

def test_look_axis_rule():
    """The stowed camera's axis points down and, in plan view, within CAMERA_LOOK_YAW_MAX_DEG (15) of +x."""
    t14, t16 = math.radians(14.0), math.radians(16.0)
    assert wrist_camera.look_axis_ok(np.array([math.cos(t14), math.sin(t14), -0.3]))
    assert not wrist_camera.look_axis_ok(np.array([math.cos(t16), math.sin(t16), -0.3]))
    assert not wrist_camera.look_axis_ok(np.array([1.0, 0.0, 0.1]))


def test_look_ground_points():
    """The ground ahead (spec C4): 16 x 7 = 112 points at the walk stance's ground, 0.5 to 2.0 m past the front feet,
    within 0.3 m of the centre line, every CAMERA_LOOK_GRID."""
    pts, front = arm.look_ground_points(), arm.stow_front_x()
    assert pts.shape == (112, 3)
    assert pts[:, 0].min() == pytest.approx(front + 500.0) and pts[:, 0].max() == pytest.approx(front + 2000.0)
    assert len(np.unique(pts[:, 0].round(6))) == 16 and len(np.unique(pts[:, 1].round(6))) == 7
    assert np.abs(pts[:, 1]).max() <= 300.0 + 1e-9
    assert (pts[:, 2] == -P.WALK_HEIGHT).all()


def _no_blockers(q_deg, legs="gait"):
    return np.zeros((0, 3, 3))


@needs_steps
def test_look_ahead_counts_blockers(monkeypatch):
    """With nothing in the way, a pose that looks ahead with every ground point in the RGB view (stow_screen()'s first
    such) passes, no point blocked; a 5 m wall 100 mm ahead of the lens, square to its axis, blocks all 112."""
    monkeypatch.setattr(arm, "_look_blockers", _no_blockers)
    q = next((p.q for p in arm.stow_screen() if arm.look_ahead(p.q).out_of_view == 0), None)
    assert q is not None, "no stow_screen() pose has every ground point in the RGB view"
    assert wrist_camera.look_axis_ok(arm.look_axis(q))
    clear = arm.look_ahead(q)
    assert (clear.points, clear.out_of_view, clear.blocked, clear.worst) == (112, 0, 0, "") and clear.ok
    lens, axes = arm._look_frame(q)
    axis = axes[:, 2]
    u = np.cross(axis, (0.0, 0.0, 1.0))
    u /= np.linalg.norm(u)
    v = np.cross(axis, u)
    a, b, c, d = (lens + 100.0 * axis + 2500.0 * (su * u + sv * v) for su, sv in ((-1, -1), (1, -1), (1, 1), (-1, 1)))
    wall = np.array([[a, b, c], [a, c, d]])
    monkeypatch.setattr(arm, "_look_blockers", lambda q_deg, legs="gait": wall)
    monkeypatch.setattr(arm, "_look_parts", lambda q_deg, legs="gait": (("wall", wall),))
    walled = arm.look_ahead(q)
    assert (walled.out_of_view, walled.blocked, walled.worst) == (0, 112, "wall") and not walled.ok


@needs_steps
def test_look_blockers_cull_nothing_that_hides(monkeypatch):
    """_look_parts keeps only the items whose box a ray crosses: with that cull off (every item kept) the rays to the
    same points are hidden exactly as with it. The items are the arm's solids but the camera's own (its bracket stays a
    blocker) and the robot's non-keep-out ones with the arm base's. The pose: of stow_screen()'s poses with every
    ground point in view, the one with the camera least pitched (the ground lowest in its frame, by the claws: the
    ranking's aim, ARM_STOW_LOOK_DEG, doesn't choose it), its gripper closed, where the closed claws hide some points
    (the stance reading, the legs posed once)."""
    first = min((p for p in arm.stow_screen() if arm._look_rays(p.q)[3].all()), key=lambda p: p.pitch).q
    q = (*first[:5], arm.closed_gripper_deg())
    _, starts, ends, view = arm._look_rays(q)
    culled = arm._look_parts(q, "stance")
    monkeypatch.setattr(arm, "_boxes_crossed", lambda s, e, lo, hi: np.ones(len(lo), dtype=bool))
    whole = arm._look_parts(q, "stance")
    names = [n for n, _ in whole]
    assert "gripper wrist_cam_bracket" in names and "gripper gemini_336" not in names
    robot = [it.name for it in arm._pick_robot() + arm._base_items() if not it.keep_out]
    assert names == [f"{link} {label}" for link, items in arm.link_solids().items() for label, _ in items
                     if label != "gemini_336"] + robot
    s, e = starts[view], ends[view]
    hidden = wrist_camera.segments_hit(s, e, np.concatenate([t for _, t in culled]))
    assert hidden.any()
    assert (hidden == wrist_camera.segments_hit(s, e, np.concatenate([t for _, t in whole]))).all()


STOW_RULES = ("rule 5 torque", "rule 4 box", "rule 2 forward", "rule 3 look-ahead", "rule 1 fold clearance",
              "rule 1 clearance")


def _stub_rules(monkeypatch, calls: list, failing: str = "") -> None:
    """Every stow rule's function stubbed to pass (the rule named `failing` to fail), each logging its rule's name in
    calls when called: nothing is measured on the solids."""
    from cad import arm_rest

    def stub(rule, passing, failed):
        def f(*args, **kwargs):
            calls.append(rule)
            return failed if rule == failing else passing
        return f
    clear = P.ARM_STOW_CLEAR
    monkeypatch.setattr(arm_rest, "rest_hold", stub(STOW_RULES[0], SimpleNamespace(ok=True), SimpleNamespace(ok=False)))
    monkeypatch.setattr(arm, "stow_box_problems", stub(STOW_RULES[1], [], ["a stub problem"]))
    monkeypatch.setattr(arm, "forward_ok", stub(STOW_RULES[2], True, False))
    monkeypatch.setattr(arm, "look_ahead_ok", stub(STOW_RULES[3], True, False))
    monkeypatch.setattr(arm_rest, "fold_clearance", stub(STOW_RULES[4], SimpleNamespace(mm=clear),
                                                         SimpleNamespace(mm=clear - 0.01)))
    monkeypatch.setattr(arm, "stow_report", lambda q, cap=None: "a stub report")
    monkeypatch.setattr(arm, "sweep_clears", stub(STOW_RULES[5], True, False))


def test_stow_passes_needs_each_rule(monkeypatch):
    """F8: the stow's one ordered table of rules (stow_rules), which stow_passes and _stow_rules run in its order,
    stopping at the first that fails. With every rule's function passing (the fold clearance at ARM_STOW_CLEAR exactly)
    both pass; any one rule failing fails both, its own check alone, and the rules after it aren't run. _stow_rules
    takes its look-ahead from its argument."""
    q = (0.0,) * 6
    assert tuple(name for name, _ in arm.stow_rules()) == STOW_RULES
    calls = []
    _stub_rules(monkeypatch, calls)
    assert arm.stow_passes(q) and arm._stow_rules(q, arm.look_ahead_ok)
    assert calls == list(STOW_RULES) * 2
    for k, rule in enumerate(STOW_RULES):
        calls.clear()
        _stub_rules(monkeypatch, calls, failing=rule)
        assert not arm.stow_passes(q), rule
        assert calls == list(STOW_RULES[:k + 1]), rule
        assert not arm._stow_rules(q, arm.look_ahead_ok), rule
        assert [name for name, check in arm.stow_rules() if not check(q)] == [rule]
    calls.clear()
    _stub_rules(monkeypatch, calls, failing="rule 3 look-ahead")
    assert arm._stow_rules(q, lambda q: True)
    assert not arm.stow_passes(q)


def test_screen_poses_look_ahead():
    """stow_screen keeps only poses whose camera axis looks ahead (look_axis_ok), and some."""
    poses = [p.q for p in arm.stow_screen()]
    assert poses
    assert all(wrist_camera.look_axis_ok(arm.look_axis(q)) for q in poses)


@pytest.fixture
def fresh_stow_search():
    """The stow search's cache cleared before and after."""
    arm.stow_search.cache_clear()
    yield
    arm.stow_search.cache_clear()


def _stub_readings(monkeypatch, ok: bool) -> None:
    """Every stow rule's function stubbed with a reading that passes (ok) or fails its rule, as _no_stow's message reads
    them besides the verdicts: nothing is measured on the solids."""
    from cad import arm_rest
    six = np.zeros(len(harm.ARM_JOINTS))
    hold = arm_rest.RestHold(six, six, True, 0.8, 8.9, six, (6.2, 11.5) if ok else None, ok, "wrist_flex")
    gap = checks.Gap(P.ARM_STOW_CLEAR + (0.5 if ok else -0.5), "a stub solid", "another stub solid", "a stub pose")
    monkeypatch.setattr(arm_rest, "rest_hold", lambda q, item_kg=0.0: hold)
    monkeypatch.setattr(arm, "stow_box_problems", lambda q: [] if ok else ["a stub problem"])
    monkeypatch.setattr(arm, "forward_ok", lambda axis: ok)
    monkeypatch.setattr(arm, "look_ahead_ok", lambda q, legs="gait": ok)
    monkeypatch.setattr(arm, "look_ahead", lambda q, legs="gait": arm.LookAhead(ok, 0.0, True, 112, 0, 0 if ok else 3,
                                                                                "" if ok else "a stub item"))
    monkeypatch.setattr(arm_rest, "fold_clearance", lambda q: gap)
    monkeypatch.setattr(arm, "stow_report", lambda q, cap=None: checks.SweepReport(gap, []))
    monkeypatch.setattr(arm, "sweep_clears", lambda report, clear=None: ok)


@needs_steps
def test_stow_search_reports_the_stance_reading(monkeypatch, fresh_stow_search):
    """No pose passing, and the look-ahead passing only on the looser reading (the legs at the walk stance alone, spec
    C4): stow_search's ValueError names the first pose by the ranking (_rank_key) and says how many screen poses pass
    every rule but the look-ahead, how many of them pass on the stance reading and the best of them (the search's
    ranking). The other rules (stow_rules) are stubbed to pass, so nothing is measured on the solids."""
    _stub_readings(monkeypatch, ok=True)
    monkeypatch.setattr(arm, "stow_passes", lambda q: False)
    monkeypatch.setattr(arm, "look_ahead_ok", lambda q, legs="gait": legs == "stance")
    with pytest.raises(ValueError) as e:
        arm.stow_search()
    text, cands = str(e.value), sorted(arm.stow_screen(), key=arm._rank_key)
    assert "stance" in text
    assert f"the first by the ranking, {arm._q_text(cands[0].q)}" in text
    assert f"{len(cands)} pass every rule but the look-ahead" in text
    assert f"{len(cands)} of them pass on the stance reading" in text
    assert f"the best {arm._q_text(next(p.q for p in cands if p.rest_ok))}" in text


@pytest.fixture
def look15(monkeypatch):
    """The synthetic ranking tests' pitches are about the fold design's aim, 15 deg: ARM_STOW_LOOK_DEG pinned there
    (the user's is 30 since 2026-12-07)."""
    monkeypatch.setattr(P, "ARM_STOW_LOOK_DEG", 15.0)


@pytest.fixture
def stubbed_search(monkeypatch, fresh_stow_search):
    """stow_search on a stubbed screen: it needs no STEPs (_need_steps passes)."""
    monkeypatch.setattr(arm, "_need_steps", lambda: None)


def _screened(monkeypatch, *poses) -> dict:
    """stow_screen stubbed to give poses (in that order); the camera's pitch of each pose's q, also look_pitch_deg's."""
    pitch = {p.q: p.pitch for p in poses}
    monkeypatch.setattr(arm, "stow_screen", lambda: tuple(poses))
    monkeypatch.setattr(arm, "look_pitch_deg", lambda q: pitch[tuple(q)])
    return pitch


def test_search_ranks_by_the_camera_pitch(monkeypatch, stubbed_search, look15):
    """F9: of the poses that pass, the search takes the camera's pitch nearest ARM_STOW_LOOK_DEG, whatever the CoM, and
    re-sorts the screen by _rank_key (a stub listed out of rank order): 14.2 passes, 15.4 fails, 20.0 passes."""
    o = arm.open_gripper_deg()
    far, near, under = _screen_pose(20.0, 100.0, o, 1), _screen_pose(15.4, 300.0, o, 2), _screen_pose(14.2, 200.0, o, 3)
    _screened(monkeypatch, far, near, under)
    monkeypatch.setattr(arm, "stow_passes", lambda q: tuple(q) in {far.q, under.q})
    assert arm.stow_search() == under.q


def test_search_falls_back_and_reports_the_gap(monkeypatch, stubbed_search, look15):
    """Review Focus 4 (a heavier gripper later), F9: the pose with the camera at 15.0 fails rule 5 alone, passing with
    38 to 200 g off the tool point (too much off fails rule 5 again: ruling S5-4); the search falls back to the passing
    pose nearest 15 (18.5), and stow_weight_gap gives the grams for the 15.0 pose (the least that passes, to
    WEIGHT_GAP_TOL_G) and the least pitch."""
    from cad import arm_rest
    o = arm.open_gripper_deg()
    at15 = _screen_pose(15.0, 300.0, o, 1, rest_ok=False)
    poses = (at15, _screen_pose(18.5, 200.0, o, 2), _screen_pose(19.5, 100.0, o, 3), _screen_pose(22.0, 50.0, o, 4))
    _stub_rules(monkeypatch, [])
    pitch = _screened(monkeypatch, *poses)
    monkeypatch.setattr(arm_rest, "rest_hold", lambda q, item_kg=0.0: SimpleNamespace(
        ok=abs(pitch[tuple(q)] - 15.0) > 3.0 or 38.0 <= -item_kg * 1000 <= 200.0))
    got = arm.stow_search()
    assert got == poses[1].q
    monkeypatch.setattr(P, "ARM_STOW_DEG", got)
    gap = arm.stow_weight_gap()
    assert gap.grams == pytest.approx(38.0, abs=0.1) and gap.grams >= 38.0
    assert gap.pose == at15.q and gap.least_pitch == 15.0
    row = checks.arm_stow_weight_row()
    assert f"{gap.grams:.1f} g" in row.value and arm._q_text(at15.q) in row.value and not row.ok, row.value


def test_grams_off_finds_the_least_that_passes():
    """Ruling S5-4: rule 5's pass set over the grams taken off the tool point is bounded above (too much off lifts the
    forearm off the rest and turns the wrist past its cap the other way), so _grams_off scans up from 0 before it
    bisects. At a seated closed-jaw pose (roll -90, the lift -15, the wrist flex 75: the approach 31.7 deg down,
    pointing back, because with the claws no forward-pointing pose fails rule 5 the way this test needs: those that
    fail it, the lift 25 and up, fail it more with grams off) rule 5 fails as built (the elbow pushes into the rest
    0.043 N*m, under ARM_STOW_SEAT_MIN_NM) and passes with a few grams off (7.75), though not with WEIGHT_GAP_MAX_G off
    (the wrist and the lift past their caps the other way): the grams found pass, and WEIGHT_GAP_TOL_G twice under them
    doesn't. The blades' case (the lift -80, the approach 23.3 deg down, where their wrist went over its cap) passes as
    built with the claws. Statics alone: no STEPs."""
    from cad import arm_rest
    q = (0.0, -15.0, P.ARM_REST_SEAT_DEG, 75.0, -90.0, arm.closed_gripper_deg())

    def held(grams):
        return arm_rest.rest_hold(q, item_kg=-grams / 1000).ok
    assert not held(0.0) and not held(arm.WEIGHT_GAP_MAX_G)
    grams = arm._grams_off(q)
    assert grams is not None and 0.0 < grams < arm.WEIGHT_GAP_MAX_G
    assert held(grams) and not held(grams - 2 * arm.WEIGHT_GAP_TOL_G)


def test_weight_gap_without_a_15_pose(monkeypatch, look15):
    """F2 (accepted by the user): at roll -90 no screen pose has the camera within STOW_FLEX_STEP_DEG / 2 of 15, so
    there are no grams to give, not an infinite gap: the row says so with the least pitch, the roll and
    CAMERA_TILT_DEG."""
    o = arm.open_gripper_deg()
    poses = (_screen_pose(19.98, 100.0, o, 1), _screen_pose(21.0, 200.0, o, 2))
    _screened(monkeypatch, *poses)
    monkeypatch.setattr(P, "ARM_STOW_DEG", poses[0].q)
    assert arm.stow_weight_gap() == (None, None, 19.98)
    row = checks.arm_stow_weight_row()
    assert row.name == checks.ARM_STOW_WEIGHT_ROW and not row.hard and not row.ok
    for text in ("no 15 deg pose", ">= 20.0 deg down at roll -90", "CAMERA_TILT_DEG 20"):
        assert text in row.value, row.value


def test_weight_gap_is_zero_at_15(monkeypatch, look15):
    """The stow's own camera within STOW_FLEX_STEP_DEG / 2 of 15: no grams to take off."""
    stow = _screen_pose(15.3, 100.0, arm.open_gripper_deg(), 1)
    _screened(monkeypatch, stow, _screen_pose(14.2, 200.0, arm.open_gripper_deg(), 2))
    monkeypatch.setattr(P, "ARM_STOW_DEG", stow.q)
    gap = arm.stow_weight_gap()
    assert (gap.grams, gap.pose, gap.least_pitch) == (0.0, stow.q, 14.2)
    assert checks.arm_stow_weight_row().ok


def test_search_falls_back_to_the_closed_gripper(monkeypatch, stubbed_search, look15):
    """Review Focus 6, SR10: an open pose that passes beats a closed one nearer 15; the closed one is taken only when no
    open pose passes."""
    o, c = arm.open_gripper_deg(), arm.closed_gripper_deg()
    opened, closed = _screen_pose(20.0, 100.0, o, 1), _screen_pose(15.1, 100.0, c, 2)
    _screened(monkeypatch, opened, closed)
    monkeypatch.setattr(arm, "stow_passes", lambda q: True)
    got = arm.stow_search()
    assert got == opened.q and got[-1] == arm.open_gripper_deg()
    arm.stow_search.cache_clear()
    monkeypatch.setattr(arm, "stow_passes", lambda q: tuple(q) == closed.q)
    got = arm.stow_search()
    assert got == closed.q and got[-1] == arm.closed_gripper_deg()


def test_search_names_the_closest_when_nothing_passes(monkeypatch, stubbed_search):
    """The hard stop: no pose passes, and the ValueError names the first pose by the ranking with each rule's verdict
    (stow_rules) and its numbers."""
    o, c = arm.open_gripper_deg(), arm.closed_gripper_deg()
    first = _screen_pose(20.0, 100.0, o, 1)
    _screened(monkeypatch, _screen_pose(15.1, 100.0, c, 2), first)
    _stub_readings(monkeypatch, ok=False)
    with pytest.raises(ValueError) as e:
        arm.stow_search()
    text = str(e.value)
    assert arm._q_text(first.q) in text and "rule 5" in text
    for name, _ in arm.stow_rules():
        assert f"{name} fails" in text, (name, text)
    assert "a stub problem" in text and "0 pass every rule but the look-ahead" in text


# --- the lidar's shadow, retired (D4) ---

def test_lidar_shadow_is_retired():
    """D4 went with the lidar: no shadow function, row or constant is left. The lidar's own place (LIDAR_SCAN_Z,
    LIDAR_XY), which main kept only for the shadow, went at the merge of main (Task 10)."""
    for name in ("shadow_intervals", "lidar_shadow_deg", "pick_shadow", "STOW_SHADOW_TOL_DEG"):
        assert not hasattr(arm, name), name
    for name in ("ARM_STOW_SHADOW_ROW", "PICK_SHADOW_ROW"):
        assert not hasattr(checks, name), name
    assert not hasattr(P, "LIDAR_SHADOW_SLAB")
    assert not hasattr(P, "LIDAR_SCAN_Z") and not hasattr(P, "LIDAR_XY")


# --- the pick (D6) ---

def test_pick_zone_reachable():
    """Every pick pose is the one the scripted pick holds an item in (grasp_ik): the held item's centre on the target,
    the closing axis level and across the item's 40 mm side (along y, either way: the twin jaws are the same turned a
    half turn), the wrist roll inside its window (ruling S31)."""
    poses = arm.pick_poses()
    assert len(poses) == P.ARM_PICK_GRID ** 2 and all(r.ok for _, r in poses)
    lo, hi = np.radians(P.TWIN_WRIST_ROLL_DEG)
    for target, r in poses:
        assert np.linalg.norm(arm.held_item_point(r.q) - target) < 1e-4
        axis = harm.closing_axis(r.q)
        assert abs(axis[2]) < np.sin(np.radians(1.0)) and abs(axis[1]) > np.cos(np.radians(20.0))
        assert lo <= r.q[harm.ARM_JOINTS.index("wrist_roll")] <= hi


@needs_steps
def test_pick_poses_clear():
    """Every pick pose clears the robot at the walk stance (the legs at the stance, every coxa at 0) and itself by
    ARM_SWEEP_CLEAR, and only the jaws come near the ground."""
    r = arm.pick_clearance_report()
    assert arm.sweep_clears(r), r


@needs_steps
def test_pick_report_sees_the_ground():
    """A tool target 65 mm under the ground drives the gripper's servo into it: the pick sweep catches that."""
    ik = harm.solve_ik(np.array([0.28, 0.0, (-P.WALK_HEIGHT - 65.0) / 1000]))
    assert ik.error < 0.002
    r = arm.pick_sweep([ik.q])
    assert any(c.b == "ground" and not any(m in c.a for m in ("gripper_jaw_a", "gripper_jaw_b", "gripper_claw"))
               for c in r.collisions), r


def test_unfold_path_steps():
    """SR7, SR10: the pick's path out of the stow starts at ARM_STOW_DEG (the jaws at the stow's opening), passes the
    unfold waypoint (hexapod.arm.unfold_pose) and ends "above" the zone's centre with the jaws at PICK_OPEN, the grasp
    point PICK_ABOVE over the pick height; no joint steps more than 1 deg between samples."""
    path = arm.unfold_path()
    assert path.shape[1] == len(harm.ARM_JOINTS)
    assert path[0] == pytest.approx(P.ARM_STOW_DEG, abs=1e-9)
    assert np.abs(np.diff(path, axis=0)).max() <= 1.0 + 1e-9
    unfold = np.degrees(harm.unfold_pose())
    assert np.abs(path - unfold).max(1).min() < 1e-9
    assert path[-1][-1] == pytest.approx(math.degrees(harm.PICK_OPEN))
    above = (0.300, 0.0, harm.pick_targets()[0][2] + harm.PICK_ABOVE)
    assert harm.tool_transform(np.radians(path[-1]))[:3, 3] == pytest.approx(above, abs=P.ARM_IK_TOL / 1000)


@needs_steps
def test_unfold_path_clears_the_robot():
    """Review Focus 2 (SR7, S7-1): the pick's path out of the stow and back, stow -> unfold waypoint -> "above" the
    zone's centre, keeps the arm's ARM_COLLISION boxes off the body, the Jetson, the arm base and the legs at the walk
    stance (apart from either of each item's bounding boxes, axis-aligned or oriented), and off each other, at every
    sample. The sim leaves the torso out of contacts, so only this shows it."""
    ok, text = arm.unfold_path_clears()
    assert ok, text


@needs_steps
def test_unfold_path_clears_over_the_zone():
    """Final review I2: the path out of the stow and "above" the item is held at the pick zone's centre and its four
    corners (params' ARM_PICK_X by ARM_PICK_Y, never hard-coded), by either model: the ARM_COLLISION boxes, or where
    they touch, the exact solids. With the 20-tooth gears' narrower jaw B (2026-12-29) the boxes alone clear the zone.
    The closest is the (260, +60) corner's "above" pose, jaw B to the front-left knee lead: 1.03 mm, where the boxes
    touched by 0.47 before and only the exact solids cleared it. test_unfold_falls_back_on_the_exact_solids holds that
    fallback."""
    targets = arm.unfold_targets()
    (x0, x1), (y0, y1) = P.ARM_PICK_X, P.ARM_PICK_Y
    assert targets[0] == ((x0 + x1) / 2, (y0 + y1) / 2)
    assert sorted(targets[1:]) == sorted([(x0, y0), (x0, y1), (x1, y0), (x1, y1)])
    for t in targets:
        ok, text = arm.unfold_path_clears(t)
        assert ok, (t, text)
    _, (mm, _, pair) = arm._path_box_gaps(arm.unfold_path((x0, y1)))
    assert mm > 0.0 and "jaw_b" in pair, (mm, pair)


@needs_steps
def test_unfold_falls_back_on_the_exact_solids():
    """Where the boxes touch, the exact solids decide: 10 mm past the zone's (260, +60) corner, jaw B's box meets the
    front-left knee lead's by 2.4 mm at the "above" pose, and the solids clear it. Should the boxes clear there too,
    this stops exercising the fallback and fails: move the target further out."""
    target = (P.ARM_PICK_X[0], P.ARM_PICK_Y[1] + 10.0)
    _, (mm, _, pair) = arm._path_box_gaps(arm.unfold_path(target))
    assert mm <= 0.0 and "jaw_b" in pair, (mm, pair)          # the boxes alone would fail here: the exact solids pass it
    ok, text = arm.unfold_path_clears(target)
    assert ok and text.count("the exact solids clear them") == 1, text


@needs_steps
def test_unfold_path_that_hits_fails():
    """The S7 ledger's negative case: a sample with the shoulder lift driven into the body and the Jetson fails
    unfold_path_clears on the boxes and on the exact solids."""
    path = arm.unfold_path()
    path[len(path) // 2] = (0.0, 100.0, 100.0, 0.0, -90.0, 0.0)
    ok, text = arm.unfold_path_clears(path=path)
    assert not ok and "the exact solids do not clear them" in text, text


def test_150g_within_sustained_at_every_pick():
    for _, r in arm.pick_poses():
        assert (np.abs(harm.holding_torques(r.q, P.ARM_ITEM_MASS_G / 1000)) <= SUSTAINED).all()


def test_pick_com_margin():
    """The robot at the walk stance with the arm at each pick pose and ARM_ITEM_MASS_G at the tool point: its CoM is
    ARM_PICK_MARGIN or more inside the six feet's support polygon (by hand from the inertials here)."""
    robot = mass_report.robot_inertial()
    worst = math.inf
    for target, r in arm.pick_poses():
        q_deg = np.degrees(r.q)
        item = mass_report.Inertial(P.ARM_ITEM_MASS_G / 1000, tuple(harm.tool_transform(r.q)[:3, 3]), (0.0,) * 6)
        c = mass_report.combine([robot, arm.arm_inertial(q_deg), item]).com
        worst = min(worst, mass_report.support_margin([v * 1000 for v in c]))
    assert worst == pytest.approx(arm.pick_com_margin()[0], abs=1e-9)
    assert worst >= P.ARM_PICK_MARGIN


def test_support_margin_is_the_six_feet_hull():
    """The six-foot polygon at the walk stance: its centre lies inside by the nearest edge's distance; a point past
    the front feet's line is outside."""
    angles = assembly.leg_angles("walk")
    feet = [assembly.foot_centre(n, angles) for n in ("LF", "RF")]
    front_x = feet[0].X
    assert mass_report.support_margin((front_x + 10.0, 0.0, 0.0)) == pytest.approx(-10.0, abs=1e-9)
    assert mass_report.support_margin((front_x - 10.0, 0.0, 0.0)) == pytest.approx(10.0, abs=1e-9)
    assert mass_report.support_margin((0.0, 0.0, 0.0)) > mass_report.tripod_margin((0.0, 0.0, 0.0))


def test_held_item_centre_is_the_tool_point():
    """The held item's centre is the tool point (G8): on the jaws' mirror plane, between the fingertips, where the two
    jaws close on it from either side."""
    for q in (np.radians([0, 0, 0, 0, 0, 0]), np.radians([20, -30, 40, 50, 60, 10])):
        tool = harm.tool_transform(q)
        assert np.array_equal(arm.held_item_point(q), tool[:3, 3])
        frames = harm.link_transforms(q)
        a, b = frames["moving_jaw_so101_v1"][:3, 3], frames["jaw_b"][:3, 3]
        # the jaws' hinges either side of it along the closing axis, 2 TWIN_PITCH_R = 41.4 mm apart (jaw A on +z)
        assert (a - tool[:3, 3]) @ tool[:3, 2] > 0 > (b - tool[:3, 3]) @ tool[:3, 2]
        assert (a - b) @ tool[:3, 2] == pytest.approx(0.0414, abs=1e-6)


def test_item_torques_add_up():
    """item_torques at the tool point is what holding_torques adds for the item; the heaviest item loads the worst
    joint at a far corner to the sustained limit exactly."""
    q = arm.pick_poses()[-1][1].q
    tool = harm.tool_transform(q)[:3, 3]
    assert harm.holding_torques(q) + arm.item_torques(q, 0.2, tool) == pytest.approx(harm.holding_torques(q, 0.2))
    for at_centre in (False, True):
        kg, corner, joint = arm.heaviest_item(at_centre)
        (_, r), = [(t, r) for t, r in arm.pick_poses() if np.allclose(t, corner)]
        point = arm.held_item_point(r.q) if at_centre else harm.tool_transform(r.q)[:3, 3]
        tau = harm.holding_torques(r.q) + arm.item_torques(r.q, kg, point)
        k = harm.ARM_JOINTS.index(joint)
        assert abs(tau[k]) == pytest.approx(SUSTAINED[k], rel=1e-9)
        assert (np.abs(tau) <= SUSTAINED * (1 + 1e-9)).all()


# --- the pan's tipping (the turntable's loads, Task 7, take it from here) ---

def test_pan_tipping_moments():
    mx, my = arm.pan_tipping_moments()
    # A plausibility range on an intermediate, not a limit (the limits are the turntable's load rows). Re-centred on
    # the measured 1.63 N m with the wrist camera's mass (1.32 before); 1.57 N m with the claw gripper.
    assert 1.1 < math.hypot(mx, my) < 1.75 and my > mx > 0     # the pick zone is ahead: mostly pitch


# --- the arm on the pan turntable unit (the 2026-12-10 turntable spec 5.7, 5.9, 5.11) ---

def test_arm_base_is_the_unit():
    """cad.assembly.arm_base_parts is the unit's fixed side, in BASE_LABELS' order: the housing and the carrier, the
    pan STS3215, both bearings' outer rings and the coupling's servo half (the horn adapter, the lower disc and the
    A-nut keeper, turntable.FIXED_COUPLING), each where the unit puts it: a printed part built in the arm frame at
    arm.pan_output(), the servo at turntable.servo_location() (arm.pan_servo_location, whatever pan_z), each outer
    ring at its bearing_locations() (no COMPONENT_POS: the unit places them)."""
    assert [p.label for p in assembly.arm_base_parts()] == list(arm.BASE_LABELS)
    assert {p.kind for p in assembly.arm_base_parts()} >= {"vendor:6808", "vendor:sts3215", "printed:arm_pan_housing"}
    from cad.parts import build_all
    built, out = build_all(), arm.pan_output()
    by = {p.label: p for p in assembly.arm_base_parts()}
    assert all(p.link == "torso" for p in by.values())
    for label in ("arm_pan_housing", "arm_pan_carrier", "arm_pan_horn_adapter", "arm_pan_nut_keeper"):
        assert by[label].kind == f"printed:{label}"
        got, want = by[label].solid.bounding_box(), built[label].solid.moved(out).bounding_box()
        assert tuple(got.min) == pytest.approx(tuple(want.min), abs=1e-9), label
        assert tuple(got.max) == pytest.approx(tuple(want.max), abs=1e-9), label
    assert by["arm_pan_disc_lower"].kind == "printed:arm_pan_disc"
    want = turntable.part_solid("arm_pan_disc_lower").moved(out).bounding_box()
    assert tuple(by["arm_pan_disc_lower"].solid.bounding_box().min) == pytest.approx(tuple(want.min), abs=1e-6)
    servo = vendor_parts.load("sts3215").solid.moved(turntable.servo_location()).bounding_box()
    assert by["arm_pan_servo"].kind == "vendor:sts3215"
    assert tuple(by["arm_pan_servo"].solid.bounding_box().min) == pytest.approx(tuple(servo.min), abs=1e-9)
    want_loc = turntable.servo_location()
    for pan_z in (None, P.ARM_BASE_PAN_Z + 3.0):
        loc = arm.pan_servo_location(pan_z)
        assert tuple(loc.position) == tuple(want_loc.position)
        assert tuple(loc.orientation) == tuple(want_loc.orientation)
    _, outer = turntable.bearing_rings()
    for k, loc in zip(("lower", "upper"), turntable.bearing_locations()):
        p = by[f"arm_pan_bearing_{k}_outer"]
        assert p.kind == "vendor:6808"
        assert tuple(p.solid.bounding_box().min) == pytest.approx(tuple(outer.moved(loc).bounding_box().min), abs=1e-9)


@needs_servo_step
def test_pan_servo_housing_is_measured():
    """ARM_PAN_HOUSING (the carrier's walls, the turntable's layout) is the STS3215 STEP's far end and half-width."""
    assert arm.pan_housing_extent() == pytest.approx(P.ARM_PAN_HOUSING, abs=1e-3)


@needs_official_steps
def test_stock_parts_need_only_the_official_steps(tmp_path, monkeypatch):
    """A clone without the arm's STLs (the camera's here) still checks the stock parts, which need only the official
    STEPs: the stock base and the shoulder (the new bracket cut from the stock one, the stock holder and the
    STS3250) at a pan angle against the unit and the body. The whole arm's solids name the missing STLs."""
    monkeypatch.setattr(so101, "ASSETS_DIR", tmp_path)
    assert arm.official_steps_missing() == "" and so101.CAMERA_FETCH in arm.steps_missing()
    assert set(arm.stock_base()) == {"base_so101_v2", "base_motor_holder_so101_v1", arm.PAN_SERVO}
    assert arm.pan_angle_clears(0.5)


@needs_official_steps
def test_shoulder_sweep_clears():
    """Every 1 deg over ARM_PAN_RANGE_DEG the shoulder link's solids (the new bracket, the stock holder and the
    STS3250; the parts that turn inside the unit, turntable.TURNING_PARTS, are running_gap_problems') clear the unit's
    fixed parts (arm_base_parts), the pan lead up its channel, the body's solids (body_top, the deck, the Jetson ...)
    and every coxa link at all coxa angles (walk) by ARM_SWEEP_CLEAR. No pan-servo housing pair: the stock bracket no
    longer wraps the servo."""
    names = {name for name, _ in arm._shoulder_solids()}
    assert names and not names & set(turntable.TURNING_PARTS) and so101.SHOULDER_BRACKET in names
    items = arm._obstacles(P.ARM_BASE_PAN_Z)
    assert set(arm.BASE_LABELS) <= {it.name for it in items}
    assert not any("housing" in it.name for it in items if it.name.startswith("arm_pan_servo"))
    r = arm.shoulder_sweep_report()
    assert not r.collisions, r.collisions
    assert r.closest.mm >= P.ARM_SWEEP_CLEAR - arm.MM_TOL, r.closest


@needs_official_steps
def test_pan_range_is_a_design_value():
    """ARM_PAN_RANGE_DEG is a design value kept from the stock base (spec 5.9): the sweep clears at it, and the
    measured range (pan_range_that_clears, reported) is at least it."""
    assert arm.sweep_clears(arm.shoulder_sweep().report)
    assert arm.pan_range_that_clears() >= P.ARM_PAN_RANGE_DEG


def test_pan_lead_route():
    """The lead from either plug runs the unit's route (turntable.lead_route: from where its bend off the plug ends,
    under the servo to behind its far end, up the carrier's slot and out above the flange), whatever pan_z (the unit
    doesn't move with it). from_corner starts the run at the bend's corner instead (cad.leg's station, BUS_LEAD_BEND_R
    nearer the connector, at the bend's height); the rest of the route is the same."""
    def pts(route):
        return [(tuple(p), h) for p, h in route]
    for port in arm.LEAD_PORTS:
        route = turntable.lead_route(port)
        assert pts(arm.pan_lead_route(port)) == pts(route) == pts(arm.pan_lead_route(port, P.ARM_BASE_PAN_Z + 3.0))
        corner = arm.pan_lead_route(port, from_corner=True)
        x, y, _, z_run = arm._plug_exit(port)
        start = (turntable.servo_location() * Location((x, y, z_run))).position
        assert tuple(corner[0][0]) == pytest.approx(tuple(start), abs=1e-9) and corner[0][1] == route[0][1]
        assert pts(corner[1:]) == pts(route[1:])


@needs_official_steps
def test_pan_lead_clears():
    """The lead on that route is one of the shoulder sweep's obstacles (the hard row) and clears the shoulder link by
    ARM_SWEEP_CLEAR over the pan range, from either plug."""
    items = arm._obstacles(P.ARM_BASE_PAN_Z)
    assert {f"arm_pan_servo lead (port {p})" for p in arm.LEAD_PORTS} <= {it.name for it in items}
    g = arm.lead_gap()
    assert g.mm >= P.ARM_SWEEP_CLEAR - arm.MM_TOL, g


@needs_official_steps
def test_plug_row_is_reported():
    """The pan servo's plugs (BUS_PLUG, unmeasured) where they now are, under the servo hanging in the body's nose, and
    the lead's bend off them: a reported row naming the estimate, failing while the shoulder touches a plug or comes
    within ARM_SWEEP_CLEAR of the bend; the U that hit them is gone, so it passes."""
    r, s = checks.arm_plug_row(), arm.plug_sweep()
    assert r.name == checks.ARM_PLUG_ROW and not r.hard
    assert "BUS_PLUG" in r.value and "unmeasured" in r.value
    assert r.ok == (s.worst is None and s.bend.mm >= P.ARM_SWEEP_CLEAR - arm.MM_TOL)
    assert len(s.touching) == len(arm.LEAD_PORTS) and all(0 <= k <= len(s.degs) for k in s.touching)
    assert (s.worst is None) == (s.depth == 0.0 and not any(s.touching))
    assert r.ok


def _stl_vertices(path: Path) -> np.ndarray:
    """A binary STL's vertices, (n, 3), in its own units."""
    data = path.read_bytes()
    n = struct.unpack_from("<I", data, 80)[0]
    rec = np.dtype([("n", "<f4", 3), ("v", "<f4", (3, 3)), ("a", "<u2")])
    return np.frombuffer(data, dtype=rec, count=n, offset=84)["v"].reshape(-1, 3).astype(float)


def _mesh_files() -> dict[str, tuple[Path, np.ndarray]]:
    """The XML's meshes: name (MuJoCo's default, the file's stem) -> (file, scale)."""
    out = {}
    for m in ET.parse(so101.XML_PATH).getroot().iter("mesh"):
        if m.get("file") is None:
            continue
        scale = np.array([float(v) for v in m.get("scale", "1 1 1").split()])
        out[m.get("name") or Path(m.get("file")).stem] = (so101.ASSETS_DIR / m.get("file"), scale)
    return out


def _posed(vertices_m: np.ndarray, loc: Location) -> np.ndarray:
    t = loc.wrapped.Transformation()
    r = np.array([[t.Value(i, j) for j in (1, 2, 3)] for i in (1, 2, 3)])
    p = np.array([t.Value(i, 4) for i in (1, 2, 3)])
    return (vertices_m * arm.MM) @ r.T + p


@needs_steps
@needs_meshes
def test_step_alignment_matches_meshes():
    """Each STEP_FOR_MESH solid where cad.arm places it (a turning link's in its link frame, the stock base's in the
    torso frame) has its official mesh's bounding box there, within 0.2 mm; and our STS3215 (its VENDOR STEP and
    align) at the official base's pan servo pose. The stock shoulder bracket, which no link carries now (the
    turntable's bracket is cut from it in its mesh frame), at its official pose on the shoulder."""
    files = _mesh_files()
    placed: list[tuple[str, object, Location]] = []
    for link, items in arm.link_solids().items():
        meshes = {m.name: m for m in next(l for l in so101.links() if l.name == link).meshes}
        # only the STEPs are placed against their meshes here: the rest are built in their frames
        placed += [(name, s, arm.frame(meshes[name].pos, meshes[name].quat)) for name, s in items
                   if name in so101.STEP_FOR_MESH]
    stock = "rotation_pitch_so101_v1"
    bracket = next(m for l in so101.official_links() if l.name == arm.SHOULDER for m in l.meshes if m.name == stock)
    pose = arm.frame(bracket.pos, bracket.quat)
    placed.append((stock, arm.step_solid(stock).moved(pose), pose))
    base = {m.name: m for m in so101.links()[0].meshes}
    mount = arm.mount_location()
    placed += [(name, s, mount * arm.frame(base[name].pos, base[name].quat)) for name, s in arm.stock_base().items()]
    official = mount * arm.frame(base[arm.PAN_SERVO].pos, base[arm.PAN_SERVO].quat)
    servo = vendor_parts.load("sts3215").solid.moved(official * Location(*P.VENDOR["sts3215"].align).inverse())
    placed.append((arm.PAN_SERVO, servo, official))
    assert {name for name, _, _ in placed} == set(so101.STEP_FOR_MESH) - {"wrist_roll_follower_so101_v1",
                                                                          "moving_jaw_so101_v1"}
    for name, solid, loc in placed:
        path, scale = files[name]
        v = _posed(_stl_vertices(path) * scale, loc)
        bb = solid.bounding_box()
        got = np.array([bb.min.X, bb.min.Y, bb.min.Z, bb.max.X, bb.max.Y, bb.max.Z])
        want = np.concatenate([v.min(axis=0), v.max(axis=0)])
        assert np.abs(got - want).max() <= 0.2, (name, got.round(2), want.round(2))


# --- the mass (D8) ---

def test_arm_inertial_is_the_base_and_the_links():
    """The base (the unit's fixed parts, cad.assembly's arm_base_parts, at their densities) and the official link
    inertials posed by the shared FK, in the torso frame."""
    q = np.radians(P.ARM_STOW_DEG)
    frames = harm.link_transforms(q)
    links = []
    for link in so101.links()[1:]:
        r, p = frames[link.name][:3, :3], frames[link.name][:3, 3]
        t = mass_report._tensor(link.inertial.inertia)
        links.append(mass_report.Inertial(link.inertial.mass, tuple(r @ np.array(link.inertial.com) + p),
                                          mass_report._terms(r @ t @ r.T)))
    want = mass_report.combine([mass_report.arm_base_inertial()] + links)
    got = arm.arm_inertial(P.ARM_STOW_DEG)
    assert got.mass == pytest.approx(want.mass, rel=1e-12)
    assert got.com == pytest.approx(want.com, abs=1e-12)
    assert got.inertia == pytest.approx(want.inertia, rel=1e-9, abs=1e-15)
    assert got.mass == pytest.approx(mass_report.arm_base_inertial().mass + sum(l.inertial.mass
                                                                                  for l in so101.links()[1:]))


def test_arm_base_from_its_parts():
    """The arm base's inertial and collision box: the unit's fixed parts (BASE_LABELS) where cad.assembly places them,
    measured part by part (the torso's inertial leaves them out). The box reaches down to the pan servo, which hangs
    under the pad in the body's nose, above BODY_FLOOR."""
    parts = [p for p in assembly.torso() if p.label in arm.BASE_LABELS]
    assert sorted(p.label for p in parts) == sorted(arm.BASE_LABELS)
    want = mass_report.combine([mass_report.solid_inertial(p.solid, mass_report._density(p.kind.split(":", 1)[1]))
                                for p in parts])
    got = mass_report.arm_base_inertial()
    assert got.mass == pytest.approx(want.mass) and got.com == pytest.approx(want.com, abs=1e-12)
    lo, hi = mass_report.arm_base_box()
    for p in parts:
        bb = p.solid.bounding_box()
        assert all(lo[k] <= v + 1e-9 for k, v in enumerate((bb.min.X, bb.min.Y, bb.min.Z)))
        assert all(hi[k] >= v - 1e-9 for k, v in enumerate((bb.max.X, bb.max.Y, bb.max.Z)))
    servo = next(p for p in parts if p.label == "arm_pan_servo").solid.bounding_box()
    assert lo[2] == pytest.approx(servo.min.Z) and P.BODY_FLOOR < lo[2] < P.BODY_TOP_Z


def test_mass_report_uses_the_real_arm():
    rep = mass_report.com_report()
    assert not hasattr(P, "ARM_MASS") and not hasattr(P, "ARM_COM_OFFSET")
    by_hand = mass_report.combine([mass_report.robot_inertial(), arm.arm_inertial(P.ARM_STOW_DEG)])
    assert rep["arm"]["com_mm"] == pytest.approx([v * 1000 for v in by_hand.com], abs=1e-9)
    assert mass_report.robot_inertial(arm=True).mass == pytest.approx(by_hand.mass, rel=1e-12)


def test_json_has_arm_base():
    """The committed JSON has the arm base and its box (R-B); its total_mass is its torso and six legs, without the
    arm (R-C), from its own numbers (a clone without the vendor STEPs computes other link masses: the datasheet
    boxes). The arm base's mass doesn't hang on a STEP (printed parts, and the pan servo's VENDOR mass whatever its
    solid), so it matches this CAD's."""
    mp = load_mass_properties()
    assert mp.arm_base is not None and mp.arm_base.mass > 0
    assert mp.arm_base_box_center is not None and mp.arm_base_box_half is not None
    assert mp.total_mass == pytest.approx(mp.torso.mass + 6 * (mp.coxa.mass + mp.femur.mass + mp.tibia.mass),
                                          rel=1e-9)
    assert mp.arm_base.mass == pytest.approx(mass_report.properties().arm_base.mass, rel=1e-6)


# --- the rows ---

def test_arm_rows():
    """D5 and D6 rows: the stow and pick rules hard, the heaviest item reported; without the STEPs or
    the camera's STLs the rows that need them fail, naming what is missing."""
    rows = {r.name: r for r in checks.arm_stow_checks() + checks.arm_pick_checks()}
    hard = ["arm stowed clear (D5)", "arm stowed inside its box (D5)", "arm stowed points forward (D5)",
            "arm stow holding torque (D5)", "arm stowed camera looks ahead (C4)", "pick zone reachable (D6)",
            "pick poses clear the robot (D6)", checks.PICK_UNFOLD_ROW, "150 g held within sustained torque (D6)", "pick CoM margin (D6)"]
    weight = f"arm stow: grams off the gripper for a {P.ARM_STOW_LOOK_DEG:g} deg camera"
    reported = [weight, "heaviest item at the far corners (D6)"]
    assert sorted(rows) == sorted(hard + reported)
    assert checks.ARM_STOW_FORWARD_ROW == "arm stowed points forward (D5)"
    assert checks.ARM_STOW_WEIGHT_ROW == weight
    assert checks.ARM_STOW_FORWARD_ROW not in checks.ARM_STEP_ROWS     # kinematics alone: it needs no STEPs (F12)
    assert all(rows[n].hard for n in hard) and not any(rows[n].hard for n in reported)
    if missing := arm.steps_missing():
        for n in checks.ARM_STEP_ROWS:
            if n in rows:
                assert not rows[n].ok and missing in rows[n].value
    else:
        assert all(rows[n].ok for n in hard), [rows[n] for n in hard if not rows[n].ok]
        assert "held item's centre" in rows["heaviest item at the far corners (D6)"].value


CARRY_ROWS = [checks.ARM_CARRY_CLEAR_ROW, checks.ARM_CARRY_LOOK_ROW, checks.ARM_CARRY_BOX_ROW,
              checks.ARM_CARRY_TORQUE_ROW, checks.ARM_CARRY_GRIP_ROW, checks.ARM_CARRY_COM_ROW,
              checks.ARM_CARRY_VIEW_ROW, checks.ARM_CARRY_STANDING_ROW]


def test_carry_row_names():
    assert CARRY_ROWS == ["arm carry clear (carry rule 1)", "arm carry camera looks ahead (carry rule 2)",
                          "arm carry inside its box (carry rule 3)", "arm carry holding torque (carry rule 4)",
                          "arm carry grip (carry rule 5)", "arm carry CoM margin (carry rule 6)",
                          "arm carry: what each item hides of the camera's view", "arm carry: standing items"]
    assert checks.arm_carry_checks in checks.CHECKS
    assert checks.CHECKS.index(checks.arm_carry_checks) == checks.CHECKS.index(checks.arm_stow_checks) + 1


@needs_steps
def test_carry_rows():
    """The carry's six hard rows pass at ARM_CARRY_DEG, in order; the view and standing rows are reported, the view
    row's footprints given per item, the standing row's verdicts per rule."""
    rows = checks.arm_carry_checks()
    assert [r.name for r in rows] == CARRY_ROWS
    assert [r.hard for r in rows] == [True] * 6 + [False] * 2
    assert all(r.ok for r in rows[:7]), [r for r in rows if not r.ok]
    by = {r.name: r for r in rows}
    assert "bottle" in by[checks.ARM_CARRY_VIEW_ROW].value and "bottle standing" in by[checks.ARM_CARRY_VIEW_ROW].value
    assert "box" in by[checks.ARM_CARRY_BOX_ROW].value and "worst" in by[checks.ARM_CARRY_TORQUE_ROW].value
    assert "can standing" in by[checks.ARM_CARRY_STANDING_ROW].value


def test_carry_rows_without_steps(monkeypatch):
    """Without the STEPs the clear, look, box, view and standing rows fail carrying what is missing; the torque, grip
    and CoM rows need none."""
    monkeypatch.setattr(arm, "steps_missing", lambda: "the STEPs aren't here (test)")
    rows = {r.name: r for r in checks.arm_carry_checks()}
    assert list(rows) == CARRY_ROWS
    for n in (checks.ARM_CARRY_CLEAR_ROW, checks.ARM_CARRY_LOOK_ROW, checks.ARM_CARRY_BOX_ROW,
              checks.ARM_CARRY_VIEW_ROW, checks.ARM_CARRY_STANDING_ROW):
        assert not rows[n].ok and rows[n].value == "the STEPs aren't here (test)"
    for n in (checks.ARM_CARRY_TORQUE_ROW, checks.ARM_CARRY_GRIP_ROW, checks.ARM_CARRY_COM_ROW):
        assert rows[n].ok and rows[n].hard, rows[n]


def test_weight_row_raising_keeps_the_other_stow_rows(monkeypatch):
    """Final review I1: the weight row is reported, so stow_weight_gap's ValueError (the screen holds no pose at
    ARM_STOW_DEG's gripper, as when TWIN_GRIPPER_RANGE_DEG is re-measured before ARM_STOW_DEG is re-searched) gives that
    row, not OK, carrying the message: the five hard stow rows are still computed and shown."""
    def refuse():
        raise ValueError("the stow screen holds no pose with ARM_STOW_DEG's gripper (test)")
    monkeypatch.setattr(arm, "stow_weight_gap", refuse)
    rows = checks.arm_stow_checks()
    names = [r.name for r in rows]
    assert names == [checks.ARM_STOW_CLEAR_ROW, checks.ARM_STOW_BOX_ROW, checks.ARM_STOW_FORWARD_ROW,
                     checks.ARM_STOW_TORQUE_ROW, checks.ARM_STOW_LOOK_ROW, checks.ARM_STOW_WEIGHT_ROW]
    weight = rows[-1]
    assert not weight.ok and not weight.hard
    if not arm.steps_missing():
        assert "the stow screen holds no pose" in weight.value, weight.value
    assert all(r.hard for r in rows[:-1])


def test_forward_row_names_the_opening(monkeypatch):
    """Ruling SR10: the forward row says which opening the stow took: open when ARM_STOW_DEG's gripper is
    open_gripper_deg(), else closed, no open pose passing. Its value gives the approach's yaw and pitch and the
    camera's pitch against ARM_STOW_LOOK_DEG."""
    for deg, opening in ((arm.open_gripper_deg(), "gripper open"), (arm.closed_gripper_deg(), "gripper closed")):
        monkeypatch.setattr(P, "ARM_STOW_DEG", (*P.ARM_STOW_DEG[:-1], deg))
        row = checks.arm_stow_forward_row()
        assert row.name == checks.ARM_STOW_FORWARD_ROW and row.hard
        assert opening in row.value, row.value
        assert "ARM_STOW_LOOK_DEG" in row.value and "ARM_STOW_APPROACH_YAW_DEG" in row.value, row.value
        assert row.ok == arm.forward_ok(arm.approach_axis(P.ARM_STOW_DEG))


def test_the_stock_bases_rows_retire():
    """The turntable spec 5.10: the stock base's fit, crush-rib, pad, grip, slip and twist rows are gone with it, and
    the shoulder sweep keeps no pan-servo housing pair."""
    for gone in ("arm_fit_rows", "ARM_FIT_ROW", "ARM_RIB_ROW", "ARM_GRIP_ROW", "ARM_SLIP_ROW", "ARM_TWIST_ROW"):
        assert not hasattr(checks, gone), gone
    assert arm.ShoulderSweep._fields == ("report", "degs")


@needs_official_steps
def test_d2_rows():
    """The sweep row (hard) names the lead up the unit's channel and no pan servo housing; the range row is reported
    and passes when the sweep clears at +-ARM_PAN_RANGE_DEG, a design value, saying how far it would clear
    (pan_range_that_clears) of the official range; the plug row is reported."""
    rows = {r.name: r for r in checks.arm_checks()}
    assert list(rows) == [checks.ARM_SWEEP_ROW, checks.ARM_RANGE_ROW, checks.ARM_PLUG_ROW]
    sweep, rng = rows[checks.ARM_SWEEP_ROW], rows[checks.ARM_RANGE_ROW]
    assert sweep.hard and sweep.ok and "up the unit's channel" in sweep.value
    assert "pan servo housing" not in sweep.value and "arm_base" not in sweep.value
    assert not rng.hard and rng.ok == arm.sweep_clears(arm.shoulder_sweep().report) and rng.ok
    assert rng.value.startswith(f"+-{P.ARM_PAN_RANGE_DEG:g} deg, a design value kept from the stock base; the sweep "
                                f"would clear +-{arm.pan_range_that_clears()} of the official "
                                f"+-{arm.official_pan_range_deg():.0f}"), rng.value
    assert not rows[checks.ARM_PLUG_ROW].hard


def _cube(x0: float) -> np.ndarray:
    """A unit cube's 12 triangles (n, 3, 3) with its low x face at x0."""
    v = np.array([(x0 + i, j, k) for i in (0, 1) for j in (0, 1) for k in (0, 1)], dtype=float)
    quads = [(0, 1, 3, 2), (4, 6, 7, 5), (0, 4, 5, 1), (2, 3, 7, 6), (0, 2, 6, 4), (1, 5, 7, 3)]
    return np.array([[v[q[0]], v[q[i]], v[q[i + 1]]] for q in quads for i in (1, 2)])


def test_mesh_distance_on_known_shapes():
    """mesh_geom.mesh_distance against answers known without the 3MF."""
    from cad import mesh_geom
    assert mesh_geom.mesh_distance(_cube(0.0), _cube(2.5)) == pytest.approx(1.5)
    assert mesh_geom.mesh_distance(_cube(0.0), _cube(1.0)) == pytest.approx(0.0, abs=1e-9)     # faces touching
    assert mesh_geom.mesh_distance(_cube(0.0), _cube(0.5)) == 0.0                              # overlapping: edges cross
    a = np.array([[(0, 0, 0), (2, 0, 0), (0, 2, 0)]], dtype=float)
    b = np.array([[(0.5, 0.5, -1), (0.5, 0.5, 1), (1.5, 1.5, 1)]], dtype=float)     # stands through a
    assert mesh_geom.mesh_distance(a, b) == 0.0
    # only the facet maths decides these: the corners and centroids (the kd-tree's bound) are 5.1 apart
    skew_a = np.array([[(-5, 0, 0), (5, 0, 0), (5, 0.1, 0)]], dtype=float)
    skew_b = np.array([[(0, -5, 1), (0, 5, 1), (0, 5, 1.1)]], dtype=float)         # edge to edge: 1.0
    assert mesh_geom.mesh_distance(skew_a, skew_b) == pytest.approx(1.0)
    # a facet with a repeated vertex (a zero-length edge) is not allowed to drop the rest
    flat = np.array([[(0, 0, 0), (2, 0, 0), (0, 2, 0)]], dtype=float)
    hover = np.array([[(0, 0, 1), (2, 0, 1), (0, 2, 1)], [(0.2, 0.2, 1.5), (0.2, 0.2, 1.5), (0.5, 0.2, 1.5)]])
    assert mesh_geom.mesh_distance(flat, hover) == pytest.approx(1.0)
    assert mesh_geom.mesh_distance(flat, hover[::-1]) == pytest.approx(1.0)
    # a mesh wholly inside another is not 0: the surfaces' distance (here 0.75 mm: the small cube centred in the big)
    big = _cube(0.0) * 2.0
    small = _cube(0.0) * 0.5 + 0.75
    assert mesh_geom.mesh_distance(big, small) == pytest.approx(0.75)
