"""The SO-101's shared kinematics (hexapod.arm): the FK and the holding torques against MuJoCo on the reference model
(the official one, its tool site at the Fin-Ray tool point), the pick zone's IK, and the collision primitives
(params.ARM_COLLISION) against the collision meshes."""
import math
import re

import mujoco
import numpy as np
import pytest

from cad import params as P
from cad import so101
from hexapod import arm
from hexapod.config import STS3215, GaitParams, RobotConfig, leg_mounts
from hexapod.gaits import GaitGenerator
from tests.arm_meshes import hull_volumes, primitive_distance, primitive_volume, quat_matrix, stl_vertices

needs_meshes = pytest.mark.skipif(not so101.assets_present(), reason=so101.assets_missing())


def _reference_model() -> mujoco.MjModel:
    """The official MJCF with its mesh geoms and assets stripped (the chain, joints, inertials and sites stay; it
    compiles without the meshes), its `gripperframe` site moved to so101.site()'s pose (the Fin-Ray tool point, spec F4
    of the Fin-Ray design) and its base body at mount_transform()."""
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
        if link.name in P.FINRAY_INERTIALS:      # the Fin-Ray gripper's two bodies' inertials (spec F5)
            i = link.inertial
            xml, n = re.subn(rf'(<body name="{link.name}"[^>]*>.*?)<inertial[^>]*/>',
                             lambda s: s[1] + f'<inertial pos="{" ".join(map(repr, i.com))}" mass="{i.mass!r}" '
                                       f'fullinertia="{" ".join(map(repr, i.inertia))}"/>', xml, count=1, flags=re.S)
            assert n == 1
    m = mujoco.MjModel.from_xml_string(xml)
    assert m.ngeom == 0 and tuple(m.joint(i).name for i in range(m.njnt)) == arm.ARM_JOINTS
    mount, quat = arm.mount_transform(), np.zeros(4)
    mujoco.mju_mat2Quat(quat, mount[:3, :3].flatten())
    base = m.body("base").id
    m.body_pos[base], m.body_quat[base] = mount[:3, 3], quat
    return m


def _random_q(m: mujoco.MjModel, rng: np.random.Generator) -> np.ndarray:
    """Joint angles anywhere in the official ranges (the pan beyond ARM_PAN_RANGE_DEG too)."""
    return rng.uniform(m.jnt_range[:, 0], m.jnt_range[:, 1])


# --- names, limits, placement ---

def test_joint_and_actuator_names():
    assert arm.ARM_JOINTS == so101.joint_names() == (
        "shoulder_pan", "shoulder_lift", "elbow_flex", "wrist_flex", "wrist_roll", "gripper")
    assert arm.ACTUATORS == tuple("arm_" + j for j in arm.ARM_JOINTS)


def test_joint_limits_clip_the_pan():
    lim = arm.joint_limits()
    official = np.array([l.range_rad for l in so101.links() if l.joint is not None])
    assert lim.shape == (6, 2)
    assert lim[0] == pytest.approx([-math.radians(P.ARM_PAN_RANGE_DEG), math.radians(P.ARM_PAN_RANGE_DEG)], abs=1e-12)
    assert official[0, 0] < lim[0, 0] and lim[0, 1] < official[0, 1]
    assert np.array_equal(lim[1:], official[1:])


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

def test_fk_matches_the_reference_model():
    """Every link's frame and the gripperframe site, at 5 random poses, to 1e-9 (m, and the rotation matrices)."""
    m = _reference_model()
    d = mujoco.MjData(m)
    site = m.site("gripperframe").id
    rng = np.random.default_rng(0)
    for _ in range(5):
        q = _random_q(m, rng)
        d.qpos[:] = q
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
def test_holding_torques_match_the_reference_model(item_kg):
    """qfrc_bias at rest (gravity on the links), plus the item's weight at the tool point through the site's
    Jacobian, to 1e-6 N*m at each of the 6 joints."""
    m = _reference_model()
    d = mujoco.MjData(m)
    site = m.site("gripperframe").id
    assert np.array_equal(m.opt.gravity, [0, 0, -arm.GRAVITY])
    rng = np.random.default_rng(1)
    for _ in range(5):
        q = _random_q(m, rng)
        d.qpos[:], d.qvel[:] = q, 0.0
        mujoco.mj_forward(m, d)
        jacp = np.zeros((3, m.nv))
        mujoco.mj_jacSite(m, d, jacp, None, site)
        want = d.qfrc_bias + jacp.T @ (-item_kg * m.opt.gravity)
        got = arm.holding_torques(q, item_kg)
        assert got.shape == (6,)
        assert np.abs(got - want).max() <= 1e-6, (q, got, want)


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
    lim = STS3215.sustained_fraction * STS3215.stall_torque
    for t in arm.pick_targets():
        tau = arm.holding_torques(arm.solve_ik(t).q, P.ARM_ITEM_MASS_G / 1000)
        assert np.abs(tau[:5]).max() <= lim


def test_unreachable_target_not_ok():
    assert not arm.solve_ik(np.array([0.9, 0.0, 0.0])).ok


def test_stow_pose_is_the_params_stow():
    assert arm.stow_pose() == pytest.approx(np.radians(P.ARM_STOW_DEG))


# --- collision primitives ---

def test_collision_primitives_per_link():
    """A tuple of boxes and capsules for each link with collision meshes (the official XML's collision class):
    shoulder to the moving jaw, not the stock base (the hexapod's own base replaces it)."""
    want = {l.name for l in so101.links() if any(m.collision for m in l.meshes)}
    assert set(P.ARM_COLLISION) == want and "base" not in want
    for prims in P.ARM_COLLISION.values():
        assert 1 <= len(prims) <= 3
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
    """The site's x axis (the approach axis) points out of the jaws: their primitives end FINRAY_GRIP_DEPTH - 1 to
    FINRAY_GRIP_DEPTH + 10 mm past the tool point along it (the tool point sits FINRAY_GRIP_DEPTH back from the fixed
    finger's tip, spec F4). With the gripper at 0, the gap between the fingers, on the wrist-roll axis level with the
    tool point, is at least 6 mm clear of every gripper and jaw primitive."""
    q = np.zeros(6)
    frames, tool = arm.link_transforms(q), arm.tool_transform(q)
    approach, point = tool[:3, 0], tool[:3, 3]
    hand = ("gripper", "moving_jaw_so101_v1")
    assert all(p[0] == "box" for n in hand for p in P.ARM_COLLISION[n])
    reach = max(float(((_corners(p, frames[n]) - point) @ approach).max()) for n in hand for p in P.ARM_COLLISION[n])
    assert P.FINRAY_GRIP_DEPTH - 1 <= reach * 1000 <= P.FINRAY_GRIP_DEPTH + 10, reach * 1000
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
