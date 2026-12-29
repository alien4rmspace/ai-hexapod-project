"""The SO-101's shared kinematics (hexapod.arm): the FK and the holding torques against MuJoCo on the reference model
(the official one with the twin-jaw gripper's inertials and jaw B, its tool site at the twin tool point), the pick
zone's IK, and the collision primitives (params.ARM_COLLISION) against the collision meshes."""
import math
import re
import xml.etree.ElementTree as ET

import mujoco
import numpy as np
import pytest

from cad import params as P
from cad import so101
from hexapod import arm
from hexapod.config import STS3215, STS3250, GaitParams, RobotConfig, arm_servo, leg_mounts
from hexapod.gaits import GaitGenerator
from tests.arm_meshes import hull_volumes, primitive_distance, primitive_volume, quat_matrix, stl_vertices

needs_meshes = pytest.mark.skipif(not so101.assets_present(), reason=so101.assets_missing())


def _text(values) -> str:
    return " ".join(map(repr, values))


def _with_mimics(xml: str) -> tuple[str, tuple[str, ...]]:
    """The MJCF with each of so101.links()' mimic links added as the last child of its parent's body (its pos, quat
    and inertial, a hinge with its axis and range) and tied to the joint it follows by a joint equality (MuJoCo's
    joint1 = polycoef[0] + polycoef[1] joint2: "0 <mult> 0 0 0"); and their joints' names, in links() order."""
    mimics = [l for l in so101.links() if l.mimic is not None]
    if not mimics:
        return xml, ()
    root = ET.fromstring(xml)
    bodies = {b.get("name"): b for b in root.iter("body")}
    equality = root.find("equality")
    if equality is None:
        equality = ET.SubElement(root, "equality")
    for link in mimics:
        i = link.inertial
        body = ET.SubElement(bodies[link.parent], "body", name=link.name, pos=_text(link.pos), quat=_text(link.quat))
        ET.SubElement(body, "inertial", pos=_text(i.com), mass=repr(i.mass), fullinertia=_text(i.inertia))
        ET.SubElement(body, "joint", name=link.joint, type="hinge", axis=_text(link.axis), range=_text(link.range_rad))
        followed, mult = link.mimic
        ET.SubElement(equality, "joint", joint1=link.joint, joint2=followed, polycoef=f"0 {mult!r} 0 0 0")
    return ET.tostring(root, encoding="unicode"), tuple(l.joint for l in mimics)


def _reference_model() -> mujoco.MjModel:
    """The official MJCF with its mesh geoms and assets stripped (the chain, joints, inertials and sites stay; it
    compiles without the meshes), its `gripperframe` site moved to so101.site()'s pose (the twin tool point, spec G8
    of the twin-jaw design), the gripper's two official bodies' inertials the twin gripper's (P.TWIN_INERTIALS, spec
    G7), the stock links' as printed (P.STOCK_LINK_INERTIALS), the rest pad's link's with the pad (P.ARM_REST_INERTIAL,
    ruling S2-2), each mimic link of so101.links() added (_with_mimics: jaw B, its joint after ARM_JOINTS) and its base
    body at mount_transform()."""
    xml = so101.XML_PATH.read_text(encoding="utf-8")
    xml = re.sub(r"<asset>.*?</asset>", "", xml, flags=re.S)
    xml = re.sub(r"<geom[^>]*mesh=[^>]*/>", "", xml)
    body, site_pos, site_quat = so101.site(arm.TOOL_SITE)
    assert body == so101.official_site(arm.TOOL_SITE)[0] == "gripper"     # the site element stays in its body
    xml, n = re.subn(rf'<site([^>]*) name="{arm.TOOL_SITE}"[^>]*/>',
                     lambda s: f'<site{s[1]} name="{arm.TOOL_SITE}" pos="{" ".join(map(repr, site_pos))}" '
                               f'quat="{" ".join(map(repr, site_quat))}"/>', xml)
    assert n == 1
    for link in so101.links():
        if link.mimic is None and link.name in (*P.TWIN_INERTIALS, *P.STOCK_LINK_INERTIALS):        # jaw B: below
            i = link.inertial
            xml, n = re.subn(rf'(<body name="{link.name}"[^>]*>.*?)<inertial[^>]*/>',
                             lambda s: s[1] + f'<inertial pos="{" ".join(map(repr, i.com))}" mass="{i.mass!r}" '
                                       f'fullinertia="{" ".join(map(repr, i.inertia))}"/>', xml, count=1, flags=re.S)
            assert n == 1
    xml, mimics = _with_mimics(xml)
    m = mujoco.MjModel.from_xml_string(xml)
    assert m.ngeom == 0 and tuple(m.joint(i).name for i in range(m.njnt)) == arm.ARM_JOINTS + mimics
    mount, quat = arm.mount_transform(), np.zeros(4)
    mujoco.mju_mat2Quat(quat, mount[:3, :3].flatten())
    base = m.body("base").id
    m.body_pos[base], m.body_quat[base] = mount[:3, 3], quat
    return m


def _random_q(m: mujoco.MjModel, rng: np.random.Generator) -> np.ndarray:
    """The six joints' angles anywhere in the official ranges (the pan beyond ARM_PAN_RANGE_DEG too)."""
    n = len(arm.ARM_JOINTS)
    return rng.uniform(m.jnt_range[:n, 0], m.jnt_range[:n, 1])


# --- names, limits, placement ---

def test_joint_and_actuator_names():
    assert arm.ARM_JOINTS == so101.joint_names() == (
        "shoulder_pan", "shoulder_lift", "elbow_flex", "wrist_flex", "wrist_roll", "gripper")
    assert arm.ACTUATORS == tuple("arm_" + j for j in arm.ARM_JOINTS)


def test_joint_limits_clip_the_pan():
    lim = arm.joint_limits()
    official = np.array([l.range_rad for l in so101.links() if l.joint is not None and l.mimic is None])
    assert lim.shape == (6, 2)
    assert lim[0] == pytest.approx([-math.radians(P.ARM_PAN_RANGE_DEG), math.radians(P.ARM_PAN_RANGE_DEG)], abs=1e-12)
    assert official[0, 0] < lim[0, 0] and lim[0, 1] < official[0, 1]
    assert np.array_equal(lim[1:], official[1:])


def test_joint_limits_leave_out_mimic_joints():
    """One row per servo: jaw B's joint, a mimic of the gripper's, isn't one; the gripper's row is the twin range
    (-4.5, 96) deg (P.TWIN_GRIPPER_RANGE_DEG), not jaw B's mirrored (-96, 4.5)."""
    lim = arm.joint_limits()
    assert lim.shape == (6, 2)
    assert lim[5] == pytest.approx(np.radians((-4.5, 96.0)), abs=1e-12)


def test_adjacent():
    """Links share a joint when they are one link, a parent and its child, or two links one joint turns: the moving
    jaw and jaw B both turn with the gripper joint (R6)."""
    assert arm.adjacent("moving_jaw_so101_v1", "jaw_b") and arm.adjacent("jaw_b", "moving_jaw_so101_v1")
    assert arm.adjacent("gripper", "jaw_b") and arm.adjacent("upper_arm", "lower_arm")
    assert arm.adjacent("wrist", "wrist")
    assert not arm.adjacent("wrist", "jaw_b") and not arm.adjacent("upper_arm", "gripper")
    assert not arm.adjacent("base", "upper_arm")


def test_pan_output_on_the_pad():
    """The shoulder frame (the pan output) sits ARM_BASE_PAN_Z above the pad's centre, its z axis down the pan axis;
    the base frame is level (a translation only), and pan_z_mm moves it up and down."""
    mount = arm.mount_transform()
    assert np.array_equal(mount[:3, :3], np.eye(3)) and np.array_equal(mount[3], [0, 0, 0, 1])
    shoulder = arm.link_transforms(np.zeros(6))["shoulder"]
    want = np.array([P.ARM_PAD_X, 0.0, P.BODY_TOP_Z + P.ARM_BASE_PAN_Z]) / 1000
    assert shoulder[:3, 3] == pytest.approx(want, abs=1e-12)
    assert shoulder[:3, 2] == pytest.approx([0, 0, -1], abs=1e-12)
    raised = arm.link_transforms(np.zeros(6), pan_z_mm=P.ARM_BASE_PAN_Z + 10)["shoulder"]
    assert raised[:3, 3] - shoulder[:3, 3] == pytest.approx([0, 0, 0.010], abs=1e-12)
    assert arm.mount_transform(pan_z_mm=P.ARM_BASE_PAN_Z + 10)[2, 3] - mount[2, 3] == pytest.approx(0.010, abs=1e-12)


def test_link_transforms_need_every_joint():
    with pytest.raises(ValueError):
        arm.link_transforms(np.zeros(5))


# --- forward kinematics and statics against MuJoCo ---

def test_fk_matches_the_reference_model_with_a_mimic_link():
    """Every link's frame and the gripperframe site, at 5 random poses, to 1e-9 (m, and the rotation matrices), jaw B's
    link in the chain: the reference model's jaw-B hinge at mimic_angles(q), minus the gripper's angle (R6)."""
    m = _reference_model()
    assert m.njnt == 7 and m.neq == 1 and m.body("jaw_b").parentid[0] == m.body("gripper").id
    assert arm.mimic_angles([0.1, -0.2, 0.3, -0.4, 0.5, 0.6]) == pytest.approx([-0.6], abs=1e-15)
    _assert_fk_matches(m)


def _assert_fk_matches(m: mujoco.MjModel) -> None:
    """link_transforms and tool_transform at 5 random poses q against the reference model m at qpos q followed by
    mimic_angles(q) (none without a mimic link): every link's frame and the site's, to 1e-9 (m, and the rotations)."""
    d = mujoco.MjData(m)
    site = m.site("gripperframe").id
    rng = np.random.default_rng(0)
    for _ in range(5):
        q = _random_q(m, rng)
        d.qpos[:] = [*q, *arm.mimic_angles(q)]
        mujoco.mj_kinematics(m, d)
        frames = arm.link_transforms(q)
        assert list(frames) == [l.name for l in so101.links()]
        for name, t in frames.items():
            b = m.body(name).id
            assert np.abs(t[:3, 3] - d.xpos[b]).max() <= 1e-9, name
            assert np.abs(t[:3, :3] - d.xmat[b].reshape(3, 3)).max() <= 1e-9, name
            assert np.array_equal(t[3], [0, 0, 0, 1])
        tool = arm.tool_transform(q)
        assert np.abs(tool[:3, 3] - d.site_xpos[site]).max() <= 1e-9
        assert np.abs(tool[:3, :3] - d.site_xmat[site].reshape(3, 3)).max() <= 1e-9


@pytest.mark.parametrize("item_kg", [0.0, P.ARM_ITEM_MASS_G / 1000, 0.5])
def test_holding_torques_match_with_a_mimic_link(item_kg):
    """qfrc_bias at rest (gravity on the links), plus the item's weight at the tool point through the site's
    Jacobian, jaw B's link in the chain: MuJoCo's 7 joint torques taken to the 6 servos by virtual work, C.T @ them,
    where q7 = C q (C, 7 x 6: the identity over the six, and jaw B's row -1 at the gripper: R6), to 1e-6 N*m. The
    gripper's servo holds the moving jaw's torque less jaw B's."""
    coupling = np.vstack([np.eye(6), [0.0, 0.0, 0.0, 0.0, 0.0, -1.0]])
    _assert_torques_match(_reference_model(), coupling, item_kg)


def _assert_torques_match(m: mujoco.MjModel, coupling: np.ndarray, item_kg: float) -> None:
    """holding_torques(q, item_kg) at 5 random poses against the reference model m at qpos = coupling @ q, at rest:
    coupling.T @ (qfrc_bias (gravity on the links) + the item's weight at the tool point through the site's Jacobian),
    to 1e-6 N*m at each of the 6 joints."""
    d = mujoco.MjData(m)
    site = m.site("gripperframe").id
    assert np.array_equal(m.opt.gravity, [0, 0, -arm.GRAVITY]) and coupling.shape == (m.nv, 6)
    rng = np.random.default_rng(1)
    for _ in range(5):
        q = _random_q(m, rng)
        d.qpos[:], d.qvel[:] = coupling @ q, 0.0
        mujoco.mj_forward(m, d)
        jacp = np.zeros((3, m.nv))
        mujoco.mj_jacSite(m, d, jacp, None, site)
        want = coupling.T @ (d.qfrc_bias + jacp.T @ (-item_kg * m.opt.gravity))
        got = arm.holding_torques(q, item_kg)
        assert got.shape == (6,)
        assert np.abs(got - want).max() <= 1e-6, (q, got, want)


def test_mimic_link_turns_with_its_joint():
    """jaw B's frame is the gripper's, then jaw_b_pose, then its turn about its axis by minus the gripper's angle, to
    1e-12. By hand: in the gripper's frame it sits at (-0.0212, 0.0188, -0.0234) m and, the official moving jaw's quat
    being 90 deg about x (to 2e-8), its x axis at gripper 0.5 rad is (cos 0.5, 0, -sin 0.5): the moving jaw's
    (cos 0.5, 0, sin 0.5) mirrored through the plane x = -0.0005 between the two pins (R6)."""
    q = np.array([0.3, -0.4, 0.5, -0.6, 0.7, 0.5])
    frames = arm.link_transforms(q)
    jaw_b = next(l for l in so101.links() if l.name == "jaw_b")
    want = frames["gripper"] @ arm._pose(*so101.jaw_b_pose()) @ arm._turn(jaw_b.axis, -q[5])
    assert np.abs(frames["jaw_b"] - want).max() <= 1e-12
    to_gripper = np.linalg.inv(frames["gripper"])
    jaw_b, moving = to_gripper @ frames["jaw_b"], to_gripper @ frames["moving_jaw_so101_v1"]
    assert jaw_b[:3, 3] == pytest.approx((-0.0212, 0.0188, -0.0234), abs=1e-12)
    assert moving[:3, 3] == pytest.approx((0.0202, 0.0188, -0.0234), abs=1e-12)
    assert jaw_b[:3, 0] == pytest.approx((math.cos(0.5), 0.0, -math.sin(0.5)), abs=1e-7)
    assert moving[:3, 0] == pytest.approx((math.cos(0.5), 0.0, math.sin(0.5)), abs=1e-7)


# --- the pick zone ---

def test_front_feet_where_the_gait_puts_them():
    feet = GaitGenerator(leg_mounts(RobotConfig()), GaitParams()).neutral_feet()
    assert arm.front_feet_x() == pytest.approx(feet[:, 0].max(), abs=1e-12)
    assert arm.front_feet_x() == pytest.approx(0.2329, abs=1e-4)


def test_pick_targets_cover_the_zone():
    t = np.array(arm.pick_targets())
    assert t.shape == (P.ARM_PICK_GRID ** 2, 3)
    assert (t[:, 0].min(), t[:, 0].max()) == pytest.approx(np.array(P.ARM_PICK_X) / 1000)
    assert (t[:, 1].min(), t[:, 1].max()) == pytest.approx(np.array(P.ARM_PICK_Y) / 1000)
    assert len({(round(x, 9), round(y, 9)) for x, y in t[:, :2]}) == P.ARM_PICK_GRID ** 2
    assert t[:, 2] == pytest.approx((-P.WALK_HEIGHT + P.ARM_PICK_TOOL_Z) / 1000)
    assert t[:, 0].min() > arm.front_feet_x()


def test_pick_zone_reachable():
    for t in arm.pick_targets():
        r = arm.solve_ik(t)
        assert r.ok, (t, r)


def test_ik_result_reports_what_it_reached():
    """error is the tool point's distance to the target; tilt is the approach axis (the site's x) from straight
    down; q stays in the limits and the gripper keeps q0's value."""
    lim = arm.joint_limits()
    target = arm.pick_targets()[7]
    q0 = np.zeros(6)
    q0[5] = 0.5
    r = arm.solve_ik(target, q0)
    tool = arm.tool_transform(r.q)
    assert r.error == pytest.approx(np.linalg.norm(tool[:3, 3] - target), abs=1e-12)
    assert r.tilt_deg == pytest.approx(math.degrees(math.acos(np.clip(-tool[2, 0], -1.0, 1.0))), abs=1e-9)
    assert r.q[5] == 0.5 and np.all(r.q >= lim[:, 0]) and np.all(r.q <= lim[:, 1])
    assert r.ok and r.error * 1000 <= P.ARM_IK_TOL and r.tilt_deg <= P.ARM_PICK_TILT_MAX_DEG


def test_150g_within_sustained_over_the_zone():
    """ARM_ITEM_MASS_G held at every pick target: each of the five servoed joints within its own servo's sustained
    torque (hexapod.config.arm_servo, ruling P25), the shoulder lift's STS3250 at 1.568 N*m (32 % of its 4.90 stall)
    and the others' STS3215 at 0.970 N*m (33 % of 2.94). The map is pinned, so a joint can't silently get another
    servo's cap."""
    joints = arm.ARM_JOINTS[:5]
    assert {j: arm_servo(j) for j in joints} == {"shoulder_pan": STS3215, "shoulder_lift": STS3250,
                                                 "elbow_flex": STS3215, "wrist_flex": STS3215, "wrist_roll": STS3215}
    lim = np.array([arm_servo(j).sustained_fraction * arm_servo(j).stall_torque for j in joints])
    for t in arm.pick_targets():
        tau = arm.holding_torques(arm.solve_ik(t).q, P.ARM_ITEM_MASS_G / 1000)
        assert (np.abs(tau[:5]) <= lim).all()


def test_unreachable_target_not_ok():
    assert not arm.solve_ik(np.array([0.9, 0.0, 0.0])).ok


def test_stow_pose_is_the_params_stow():
    assert arm.stow_pose() == pytest.approx(np.radians(P.ARM_STOW_DEG))


def test_carry_pose_radians():
    assert arm.carry_pose() == pytest.approx(np.radians(P.ARM_CARRY_DEG))


# --- collision primitives ---

def test_collision_primitives_per_link():
    """A tuple of boxes and capsules for each link with collision meshes (the official XML's collision class):
    shoulder to the moving jaw, and jaw B, not the stock base (the hexapod's own base replaces it)."""
    want = {l.name for l in so101.links() if any(m.collision for m in l.meshes)}
    assert set(P.ARM_COLLISION) == want and "base" not in want
    for link, prims in P.ARM_COLLISION.items():
        # on top: the gripper's two camera boxes, the upper arm's two rest pad boxes (ruling S2-2)
        assert 1 <= len(prims) <= {"gripper": 4, P.ARM_REST_LINK: 5}.get(link, 3)
        for p in prims:
            assert (p[0], len(p)) in {("box", 4), ("capsule", 4)}


@needs_meshes
def test_collision_primitives_cover_the_meshes():
    """Re-measures ARM_COLLISION: every vertex of each link's collision meshes (at their official poses) lies within
    1 mm of the link's primitives, and the primitives' total volume is at most 2.5 x the meshes' convex hulls (MuJoCo's
    collision volume for them)."""
    links = [l for l in so101.links() if l.name in P.ARM_COLLISION]
    hulls = hull_volumes({m.name for l in links for m in l.meshes if m.collision})
    prim_total = hull_total = 0.0
    for link in links:
        prims = P.ARM_COLLISION[link.name]
        for mesh in (m for m in link.meshes if m.collision):
            v = (stl_vertices(mesh.name) @ quat_matrix(mesh.quat).T + np.array(mesh.pos)) * 1000
            dist = np.min([primitive_distance(p, v) for p in prims], axis=0)
            assert dist.max() <= 1.0, (link.name, mesh.name, float(dist.max()), v[dist.argmax()].round(1))
            hull_total += hulls[mesh.name]
        prim_total += sum(primitive_volume(p) for p in prims)
    assert prim_total <= 2.5 * hull_total, (prim_total, hull_total)


def _corners(prim: tuple, frame: np.ndarray) -> np.ndarray:
    """A box primitive's 8 corners in the torso frame (m), its link at `frame`."""
    _, half, centre, quat = prim
    signs = np.array([[sx, sy, sz] for sx in (-1, 1) for sy in (-1, 1) for sz in (-1, 1)])
    local = (np.array(centre) + (signs * np.array(half)) @ quat_matrix(quat).T) / 1000
    return local @ frame[:3, :3].T + frame[:3, 3]


def test_approach_axis_runs_out_of_the_jaws():
    """The site's x axis (the approach axis) points out of the jaws: their primitives end CLAW_GRIP_DEPTH - 1 to
    CLAW_GRIP_DEPTH + 10 mm past the tool point along it (the tool point sits CLAW_GRIP_DEPTH back from the
    fingertips, spec G8). With the gripper at 0, the gap between the fingers, on the wrist-roll axis level with the
    tool point, is at least 6 mm clear of every primitive of the gripper and both jaws."""
    q = np.zeros(6)
    frames, tool = arm.link_transforms(q), arm.tool_transform(q)
    approach, point = tool[:3, 0], tool[:3, 3]
    hand = ("gripper", "moving_jaw_so101_v1", "jaw_b")
    assert all(p[0] == "box" for n in hand for p in P.ARM_COLLISION[n])
    reach = max(float(((_corners(p, frames[n]) - point) @ approach).max()) for n in hand for p in P.ARM_COLLISION[n])
    assert P.CLAW_GRIP_DEPTH - 1 <= reach * 1000 <= P.CLAW_GRIP_DEPTH + 10, reach * 1000
    origin, roll_axis = frames["gripper"][:3, 3], frames["gripper"][:3, 2]
    gap = origin + ((point - origin) @ roll_axis) * roll_axis    # on the roll axis, level with the tool point
    for n in hand:
        local = (gap - frames[n][:3, 3]) @ frames[n][:3, :3] * 1000
        clear = min(float(primitive_distance(p, local[None])[0]) for p in P.ARM_COLLISION[n])
        assert clear >= 6.0, (n, clear)


def test_cad_link_locations_use_the_shared_fk():
    """cad.arm's Locations (mm) are hexapod.arm's transforms (m), the pan height passed through."""
    pytest.importorskip("build123d")
    from cad import arm as cad_arm
    rng = np.random.default_rng(2)
    lim = arm.joint_limits()
    for pan_z in (None, P.ARM_BASE_PAN_Z - 3.0):
        q = rng.uniform(lim[:, 0], lim[:, 1])
        locs = cad_arm.link_locations(q, pan_z)
        mount = cad_arm.mount_location(pan_z).wrapped.Transformation()
        assert [mount.Value(i, 4) for i in (1, 2, 3)] == pytest.approx(
            arm.mount_transform(pan_z_mm=pan_z)[:3, 3] * 1000, abs=1e-9)
        for name, t in arm.link_transforms(q, pan_z_mm=pan_z).items():
            tr = locs[name].wrapped.Transformation()
            got = np.array([[tr.Value(i, j) for j in (1, 2, 3, 4)] for i in (1, 2, 3)])
            assert np.abs(got[:, :3] - t[:3, :3]).max() <= 1e-9 and np.abs(got[:, 3] - t[:3, 3] * 1000).max() <= 1e-6


def test_rest_points_meet_at_the_seat():
    """With the elbow at the seat and the other joints anywhere, the forearm's point and the pad's, placed in the
    torso frame, agree (by construction: it checks the transform; test_rest_contacts_are_params checks the contact)."""
    pts, rng = arm.rest_points(), np.random.default_rng(0)
    lim = arm.joint_limits()
    elbow = arm.ARM_JOINTS.index("elbow_flex")
    for _ in range(10):
        q = lim[:, 0] + rng.random(6) * (lim[:, 1] - lim[:, 0])
        q[elbow] = math.radians(P.ARM_REST_SEAT_DEG)
        t = arm.link_transforms(q)
        pad = t[P.ARM_REST_LINK] @ np.append(pts.pad, 1.0)
        fore = t["lower_arm"] @ np.append(pts.forearm, 1.0)
        assert np.abs(pad - fore).max() <= 1e-9
        n_pad, n_fore = t[P.ARM_REST_LINK][:3, :3] @ pts.normal, t["lower_arm"][:3, :3] @ pts.forearm_normal
        assert np.abs(n_pad - n_fore).max() <= 1e-9
    assert pts.pad == pytest.approx(np.array(P.ARM_REST_CONTACT[0]) / 1000.0)


def test_stow_torque_limits():
    """0.25 of each servo's sustained torque, the one source cad.arm reads; the fractions are cap over stall."""
    from cad import arm as cad_arm
    from hexapod.config import arm_servos
    caps = arm.stow_torque_limits()
    for cap, servo in zip(caps, arm_servos()):
        assert cap == pytest.approx(P.ARM_STOW_TORQUE_FRAC * servo.sustained_fraction * servo.stall_torque)
    assert arm.sustained_torques() == pytest.approx(caps / P.ARM_STOW_TORQUE_FRAC)
    assert cad_arm.sustained_torques() == pytest.approx(arm.sustained_torques())
    assert cad_arm.stow_torque_limits() == pytest.approx(caps)
    fractions = arm.stow_torque_fractions()
    assert fractions == pytest.approx(caps / np.array([s.stall_torque for s in arm_servos()]))
    assert fractions[arm.ARM_JOINTS.index("elbow_flex")] == pytest.approx(0.243 / 2.94, abs=1e-3)


def test_grip_need_at_the_full_reach():
    assert arm.grip_need_nm(90.4) == pytest.approx(0.0904 * 0.150 * 9.81 * 2.0 / 0.5, rel=1e-6)   # 0.532


def test_carry_caps():
    from hexapod.config import arm_servos
    caps, sustained = arm.carry_torque_limits(), arm.sustained_torques()
    assert caps[:5] == pytest.approx(0.5 * sustained[:5])
    assert caps[5] == pytest.approx(min(sustained[5], max(0.5 * sustained[5], arm.grip_need_nm())))
    assert arm.carry_torque_fractions() == pytest.approx(caps / np.array([s.stall_torque for s in arm_servos()]))
