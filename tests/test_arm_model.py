"""The SO-101 in the sim model (spec D9): 24 servos with the arm's after the legs', the arm's mass, the stand keyframe
at the stow, the rest's contact pair and the stow caps (rulings SR6, SR8), the shared FK, the meshes optional, the item
and its grasp weld, the telemetry and the logs."""
import csv
import math
import shutil
import sys

import mujoco
import numpy as np
import pytest

from cad import params as P
from cad import arm, so101
from hexapod import arm as harm
from hexapod.config import GaitParams, RobotConfig, arm_servo, arm_servos
from hexapod.model_builder import REST_FACE_HALF_MM, REST_SEAT_R_MM, build_mjcf, load_model
from hexapod.sim import Simulation
from hexapod.telemetry import TorqueMonitor

needs_meshes = pytest.mark.skipif(not so101.assets_present(), reason=so101.assets_missing())
needs_steps = pytest.mark.skipif(not so101.steps_present(), reason=arm.steps_missing())

ITEM_XY = (0.30, 0.0)                  # m: the pick zone's centre, on the ground ahead of the robot
UPRIGHT_OPEN = np.array([0.0, -math.pi / 2, 0.0, 0.0, 0.0, 1.0])   # the arm straight up, the jaws open wider than
                                       # the item: an item put at the grasp point, between them, touches neither
FOLDED_DEG = (0.0, -60.0, 90.0, 90.0, 0.0, P.TWIN_GRIPPER_RANGE_DEG[0])   # cad.arm's self-contact pose: the wrist
                                                                          # in the shoulder servo, the jaws closed
REACH_LF_KNEE_DEG = (-40.0, 50.0, 0.0, 0.0, 0.0, 0.0)  # the arm swung left and down: its wrist on the LF knee
LEGS = ("LF", "LM", "LR", "RF", "RM", "RR")
REST_GEOMS = ("arm_rest_face", "arm_rest_seat")   # the rest's two contact-only geoms (ruling SR8): not ARM_COLLISION's


def _run(sim, seconds):
    for _ in range(round(seconds / sim.cfg.control_dt)):
        sim.step()


def _arm_q(sim):
    return np.array([sim.data.joint(f"arm_{j}").qpos[0] for j in harm.ARM_JOINTS])


def _stand(m):
    d = mujoco.MjData(m)
    mujoco.mj_resetDataKeyframe(m, d, m.key("stand").id)
    mujoco.mj_kinematics(m, d)
    return d


def _pose(xpos, xmat):
    t = np.eye(4)
    t[:3, :3], t[:3, 3] = np.reshape(xmat, (3, 3)), xpos
    return t


def _arm_bodies(m):
    return [m.body(i).name for i in range(m.nbody) if m.body(i).name.startswith("arm_")]


# --- the model ---

def test_arm_actuators_after_the_legs():
    m = load_model()
    assert m.nu == 24 and [m.actuator(18 + i).name for i in range(6)] == list(harm.ACTUATORS)


def test_bare_robot_is_the_old_model():
    m = load_model(RobotConfig(arm=False, cad_visuals=None))    # the CAD's visuals add meshes (test_cad_visuals)
    assert m.nu == 18 and m.body_mass.sum() == pytest.approx(RobotConfig(arm=False).mass_with_payload(), abs=1e-6)
    assert _arm_bodies(m) == [] and m.nbody == 2 + 18 and m.nq == 7 + 18
    assert m.neq == 0 and m.nexclude == 0 and m.nmesh == 0 and m.nsite == 1 + 6


def test_track_camera_frames_the_stowed_arm():
    """record.py's track camera (aimed at the CoM it follows) stands far enough out with the arm that every arm geom's
    bounding sphere is inside record.py's 960 x 540 frame at the stand; the bare robot's camera is the old one."""
    m = load_model()
    d = _stand(m)
    mujoco.mj_comPos(m, d)
    mujoco.mj_camlight(m, d)
    cam = m.camera("track").id
    half = math.tan(math.radians(m.cam_fovy[cam]) / 2) * np.array([960 / 540, 1.0])
    for g in (g for g in range(m.ngeom) if m.body(m.geom_bodyid[g]).name.startswith("arm_")):
        centre = (d.geom_xpos[g] - d.cam_xpos[cam]) @ d.cam_xmat[cam].reshape(3, 3)    # x right, y up, -z ahead
        for axis in (0, 1):
            assert abs(centre[axis] / -centre[2]) + m.geom_rbound[g] / -centre[2] < half[axis], (m.geom(g).name, axis)
    assert load_model(RobotConfig(arm=False)).cam_pos[0] == pytest.approx([-0.6, -0.6, 0.4])


def test_mass_counts_the_arm():
    cfg = RobotConfig()
    assert load_model(cfg).body_mass.sum() == pytest.approx(cfg.mass_with_payload(), abs=1e-6)


def test_arm_mass_is_its_base_and_the_official_links():
    cfg = RobotConfig()
    if cfg.mass_props is None or cfg.mass_props.arm_base is None:
        pytest.skip("no CAD arm base in cad/out/mass_properties.json")
    m = load_model(cfg)
    links = [l for l in so101.links() if l.parent is not None]       # the stock base left out: ours replaces it
    assert m.body("arm_base").mass[0] == pytest.approx(cfg.mass_props.arm_base.mass)
    for l in links:
        assert m.body(f"arm_{l.name}").mass[0] == pytest.approx(l.inertial.mass)
    arm_kg = cfg.mass_props.arm_base.mass + sum(l.inertial.mass for l in links)
    assert cfg.mass_with_payload() - RobotConfig(arm=False).mass_with_payload() == pytest.approx(arm_kg)


def test_sim_shoulder_mass_is_the_parts():
    """Both models carry the shoulder's inertial from its parts (P.SHOULDER_INERTIAL; the 2026-12-10 turntable spec
    5.11): the sim's arm_shoulder body (hexapod.model_builder) and the CAD export's arm_shoulder link (cad.urdf)."""
    import xml.etree.ElementTree as ET

    from cad import urdf
    mass, com, _ = P.SHOULDER_INERTIAL
    assert load_model().body("arm_shoulder").mass[0] == pytest.approx(mass, rel=1e-9)
    robot = ET.Element("robot")
    urdf._arm(robot, RobotConfig(mass_props=None), meshes=False)
    inertial = next(l for l in robot.iter("link") if l.get("name") == "arm_shoulder").find("inertial")
    assert float(inertial.find("mass").get("value")) == pytest.approx(mass, rel=1e-9)
    assert [float(v) for v in inertial.find("origin").get("xyz").split()] == pytest.approx(com, abs=1e-12)


def test_estimate_mode_with_arm():
    cfg = RobotConfig(mass_props=None)
    assert load_model(cfg).body_mass.sum() == pytest.approx(cfg.mass_with_payload(), abs=1e-6)
    assert load_model(cfg).body("arm_base").mass[0] == pytest.approx(P.ARM_BASE_EST_G / 1000)


def test_arm_joints_use_the_servo_model():
    """Each servo's joint, its actuator and its sensors; the gripper servo's armature is shared by the two jaws it
    turns (R8): half on each."""
    cfg = RobotConfig()
    m = load_model(cfg)
    for joint, (lo, hi) in zip(harm.ARM_JOINTS, harm.joint_limits()):
        a, j, s = m.actuator(f"arm_{joint}"), m.joint(f"arm_{joint}"), arm_servo(joint)
        assert a.ctrlrange == pytest.approx([lo, hi]) and j.range == pytest.approx([lo, hi])
        assert a.forcerange == pytest.approx([-s.stall_torque, s.stall_torque])
        assert a.gainprm[0] == pytest.approx(s.stall_torque / math.radians(cfg.servo_stall_error_deg))
        assert m.dof_damping[j.dofadr[0]] == pytest.approx(s.stall_torque / s.no_load_speed)
        armature = cfg.servo_armature / 2 if joint == "gripper" else cfg.servo_armature
        assert m.dof_armature[j.dofadr[0]] == pytest.approx(armature)
        for kind in ("pos", "vel", "load"):
            assert m.sensor(f"arm_{joint}_{kind}").id >= 0
    assert m.joint("arm_shoulder_pan").range[1] == pytest.approx(math.radians(P.ARM_PAN_RANGE_DEG))


def test_mimic_joint_in_the_sim():
    """jaw B's link turns on its own hinge, arm_jaw_b, which a joint equality named for it holds at minus arm_gripper
    (R6; MuJoCo's joint1 = polycoef[0] + polycoef[1] joint2, its solref's time constant two timesteps): no actuator or
    sensor of its own, its range the twin gripper's (-4.5, 96) deg mirrored, no damping (the gripper servo's damps the
    pair through the equality) and half the servo's armature, as the gripper's (R8). Its contacts with its parent, with
    the moving jaw (the one joint turns both) and with the wrist (S30, S31) are left out, and the stand keyframe has it
    at minus the stowed gripper."""
    cfg = RobotConfig()
    m = load_model(cfg)
    j = m.joint("arm_jaw_b")
    assert m.nu == 24 and j.id not in m.actuator_trnid[:, 0]
    assert mujoco.mj_name2id(m, mujoco.mjtObj.mjOBJ_ACTUATOR, "arm_jaw_b") == -1
    assert not [m.sensor(i).name for i in range(m.nsensor) if m.sensor(i).name.startswith("arm_jaw_b")]
    assert j.range == pytest.approx(np.radians((-96.0, 4.5)), abs=1e-9)          # the MJCF's 10 digits
    assert m.dof_damping[j.dofadr[0]] == 0.0
    for name in ("arm_jaw_b", "arm_gripper"):
        assert m.dof_armature[m.joint(name).dofadr[0]] == pytest.approx(cfg.servo_armature / 2), name
    eq = m.equality("arm_jaw_b").id
    assert m.eq_type[eq] == mujoco.mjtEq.mjEQ_JOINT and m.eq_active0[eq]
    assert (m.joint(m.eq_obj1id[eq]).name, m.joint(m.eq_obj2id[eq]).name) == ("arm_jaw_b", "arm_gripper")
    assert list(m.eq_data[eq][:5]) == [0.0, -1.0, 0.0, 0.0, 0.0]
    assert m.eq_solref[eq] == pytest.approx([2 * cfg.timestep, 1.0])
    pairs = {frozenset((m.body(m.exclude_signature[i] >> 16).name, m.body(m.exclude_signature[i] & 0xFFFF).name))
             for i in range(m.nexclude)}
    assert {frozenset(("arm_moving_jaw_so101_v1", "arm_jaw_b")), frozenset(("arm_gripper", "arm_jaw_b"))} <= pairs
    assert frozenset(("arm_wrist", "arm_jaw_b")) in pairs                          # test_arm_contacts_excluded
    d = _stand(m)
    assert d.joint("arm_jaw_b").qpos[0] == pytest.approx(-harm.stow_pose()[5], abs=1e-9)
    assert [d.joint(f"arm_{j}").qpos[0] for j in harm.ARM_JOINTS] == pytest.approx(harm.stow_pose(), abs=1e-9)


def test_jaw_b_follows_the_gripper_in_the_sim():
    """Stowed, the gripper is at the stow's own opening (fully open, ruling SR10) and jaw B at minus it. Driven from
    there to 0.5 rad on the full limits (the stow caps lifted, as the pick lifts them: SR6), the gripper gets there
    within 1 s and jaw B, which no servo drives, follows it through the equality to 1e-3 rad: at minus its angle."""
    sim = Simulation()
    stowed, jaw_b = sim.data.joint("arm_gripper").qpos[0], sim.data.joint("arm_jaw_b").qpos[0]
    assert stowed == pytest.approx(math.radians(P.ARM_STOW_DEG[-1]), abs=1e-9) and jaw_b == pytest.approx(-stowed)
    sim.set_arm_torque_limits(None)
    target = sim.arm_targets.copy()
    target[5] = 0.5
    sim.set_arm_targets(target)
    _run(sim, 1.0)
    gripper, jaw_b = sim.data.joint("arm_gripper").qpos[0], sim.data.joint("arm_jaw_b").qpos[0]
    assert gripper == pytest.approx(0.5, abs=0.02)
    assert abs(jaw_b + gripper) <= 1e-3, (gripper, jaw_b)


MIRROR_BOX_MM = np.array([14.0, 90.0, 10.0])  # R15: a cuboid this far either way in the claw's frame encloses it
MIRROR_TOL_MM = 0.1                            # jaw B's claw stands within this of jaw A's mirror image


def _body_mm(sim, name):
    """The sim body's frame in the world, 4x4, its translation in mm."""
    b = sim.data.body(name)
    return _pose(b.xpos * 1000, b.xmat)


def jaws_mirror_miss_mm(sim):
    """mm: how far jaw B's claw stands from jaw A's mirror image in the sim (R15), in the arm_gripper body's frame:
    the worst, over the 8 corners p of the +-MIRROR_BOX_MM cuboid, of |T_B pose_B F p - M T_A pose_A p|. T_A and
    T_B are the jaw links' bodies (arm_moving_jaw_so101_v1, arm_jaw_b), pose_A and pose_B their claws' poses
    (so101.twin_meshes(), P.TWIN_CLAW_POSES), M the mirror through x = cad.twin_jaw.mirror_x() and F = diag(1, 1, -1),
    the claw's own mirror through its mid-width (z 0; plan P1: jaw B's claw is jaw A's turned a half turn about the
    mesh y, which with F is jaw A's mirrored)."""
    from cad import twin_jaw
    signs = np.array([[sx, sy, sz] for sx in (-1, 1) for sy in (-1, 1) for sz in (-1, 1)])
    corners = np.vstack([(signs * MIRROR_BOX_MM).T, np.ones(8)])                 # 4 x 8, homogeneous, mm
    flip, mirror = np.diag([1.0, 1.0, -1.0, 1.0]), np.diag([-1.0, 1.0, 1.0, 1.0])
    mirror[0, 3] = 2 * twin_jaw.mirror_x()
    gripper = np.linalg.inv(_body_mm(sim, "arm_gripper"))
    t_a, t_b = (gripper @ _body_mm(sim, f"arm_{link}") for link in (twin_jaw.MOVING, so101.JAW_B))
    claws = [[harm._pose(np.array(m.pos) * 1000, m.quat) for m in so101.twin_meshes()[link]
              if m.name == twin_jaw.CLAW and m.collision] for link in (twin_jaw.MOVING, so101.JAW_B)]
    assert len(claws[0]) == len(claws[1]) == 1
    return max(float(np.linalg.norm(t_b @ b @ flip @ corners - mirror @ t_a @ a @ corners, axis=0).max())
               for a, b in zip(*claws))


def test_jaws_mirror_in_the_sim():
    """R15: driven to the closed end, 0, PICK_OPEN and the open end, each held 1 s on the full limits (SR6), the gripper
    gets there and jaw B, which only the joint equality turns, stands jaw A's mirror image to MIRROR_TOL_MM
    (jaws_mirror_miss_mm)."""
    sim = Simulation()
    sim.set_arm_torque_limits(None)
    grip = harm.ARM_JOINTS.index("gripper")
    closed, open_ = harm.joint_limits()[grip]
    for angle in (closed, 0.0, harm.PICK_OPEN, open_):
        target = sim.arm_targets.copy()
        target[grip] = angle
        sim.set_arm_targets(target)
        _run(sim, 1.0)
        at = sim.data.joint("arm_gripper").qpos[0]
        assert at == pytest.approx(angle, abs=math.radians(1.0)), (math.degrees(angle), math.degrees(at))
        miss = jaws_mirror_miss_mm(sim)
        assert miss <= MIRROR_TOL_MM, (math.degrees(angle), miss)


def test_arm_contacts_excluded():
    """The torso, the arm base-shoulder pair and each arm link with its parent are left out of the arm's contacts, and
    so is the wrist with each jaw link (ruling S30, S31: their boxes overlap, but their meshes clear by 1 mm and more
    over the wrist roll's window; tests/cad/test_twin_jaw.py pins that clearance). Nothing of the legs' is."""
    assert harm.WRIST_JAW_EXCLUDES == (("wrist", "moving_jaw_so101_v1"), ("wrist", "jaw_b"))
    m = load_model()
    pairs = {frozenset((m.body(m.exclude_signature[i] >> 16).name, m.body(m.exclude_signature[i] & 0xFFFF).name))
             for i in range(m.nexclude)}
    arm = _arm_bodies(m)
    assert {frozenset(("torso", b)) for b in arm} <= pairs
    assert frozenset(("arm_base", "arm_shoulder")) in pairs
    links = [l for l in so101.links() if l.parent is not None]
    assert {frozenset((f"arm_{l.parent}", f"arm_{l.name}")) for l in links} <= pairs     # each link and its parent
    assert {frozenset(("arm_wrist", "arm_moving_jaw_so101_v1")), frozenset(("arm_wrist", "arm_jaw_b"))} <= pairs
    assert not any(b.startswith(LEGS) for p in pairs for b in p)


def test_payload_block_left_out_of_the_arm():
    """The CAD-mode payload block rests on the torso box's top, where the stowed arm stands (its upper arm 45 mm deep in
    it): a notional mass like the torso box, so it's left out of the arm's contacts too."""
    sim = Simulation(RobotConfig(payload_mass=1.0))
    _run(sim, 0.5)
    assert sim.contacts("arm_", skip_rest=True) == []
    assert np.degrees(np.abs(_arm_q(sim) - harm.stow_pose())).max() <= 2.0


def test_arm_collision_class():
    """The arm's geoms touch the legs, each other, the floor and the item (MuJoCo: either geom's contype against the
    other's conaffinity); the legs still never touch each other."""
    m = load_model(RobotConfig(arm_item=ITEM_XY))

    def touch(g1, g2):
        return bool(m.geom_contype[g1] & m.geom_conaffinity[g2] or m.geom_contype[g2] & m.geom_conaffinity[g1])

    solid = [g for g in range(m.ngeom) if m.geom_contype[g] or m.geom_conaffinity[g]]
    arm = [g for g in solid if m.body(m.geom_bodyid[g]).name.startswith("arm_")]
    legs = [g for g in solid if m.body(m.geom_bodyid[g]).name.startswith(LEGS)]
    assert len(arm) == 1 + sum(len(v) for v in P.ARM_COLLISION.values())     # the base's box and the primitives
    assert all(touch(a, leg) for a in arm for leg in legs) and all(touch(a, b) for a in arm for b in arm)
    assert all(touch(a, m.geom("floor").id) and touch(a, m.geom("item").id) for a in arm)
    assert not any(touch(a, b) for a in legs for b in legs)


def _posed(q_deg):
    """The default robot at the stand keyframe with its arm's joints at q_deg and jaw B's at its mimic angle
    (harm.mimic_angles), the contacts found (no step taken)."""
    sim = Simulation()
    q_rad = np.radians(q_deg)
    for joint, q in zip(harm.ARM_JOINTS, q_rad):
        sim.data.joint(f"arm_{joint}").qpos = q
    for link, q in zip([l for l in so101.links() if l.mimic is not None], harm.mimic_angles(q_rad)):
        sim.data.joint(f"arm_{link.joint}").qpos = q
    mujoco.mj_forward(sim.model, sim.data)
    return sim


def test_arm_touching_itself_is_seen():
    """The folded pose's self-contacts are seen, and no neighbouring links' boxes are (the rest's explicit pair, which
    FOLDED_DEG's elbow presses past its seat, left out)."""
    pairs = _posed(FOLDED_DEG).contacts("arm_", skip_rest=True)
    assert ("arm_shoulder", "arm_wrist") in pairs and ("arm_gripper", "arm_shoulder") in pairs
    links = [l for l in so101.links() if l.parent is not None]
    assert not any(tuple(sorted((f"arm_{l.parent}", f"arm_{l.name}"))) in pairs for l in links)  # neighbours: left out


def test_arm_touching_a_leg_is_seen():
    pairs = _posed(REACH_LF_KNEE_DEG).contacts("arm_")
    assert ("arm_wrist", "LF_femur") in pairs
    assert all(other.startswith("LF_") for _, other in pairs)


def test_stand_keyframe_holds_the_stow():
    sim = Simulation()
    assert _arm_q(sim) == pytest.approx(harm.stow_pose())
    assert sim.data.ctrl[18:] == pytest.approx(harm.stow_pose())
    _run(sim, 2.0)
    assert np.degrees(np.abs(_arm_q(sim) - harm.stow_pose())).max() <= 2.0
    assert sim.contacts("arm_", skip_rest=True) == []


def _rest_pair_meets_at_the_seat(m):
    """The rest (ruling SR8): arm_rest_face, a REST_FACE_HALF_MM box on the upper arm, and arm_rest_seat, a
    REST_SEAT_R_MM sphere on the forearm, touch nothing else (contype and conaffinity 0) and meet through the model's
    one explicit pair; with the elbow at ARM_REST_SEAT_DEG they are 0 apart (to 1e-5 m), and with it 2 deg open,
    apart."""
    face, seat = m.geom("arm_rest_face"), m.geom("arm_rest_seat")
    assert (m.body(face.bodyid[0]).name, m.body(seat.bodyid[0]).name) == ("arm_upper_arm", "arm_lower_arm")
    assert face.type[0] == mujoco.mjtGeom.mjGEOM_BOX and face.size == pytest.approx(np.divide(REST_FACE_HALF_MM, 1000))
    assert seat.type[0] == mujoco.mjtGeom.mjGEOM_SPHERE and seat.size[0] == pytest.approx(REST_SEAT_R_MM / 1000)
    assert all(g.contype[0] == g.conaffinity[0] == 0 for g in (face, seat))
    assert m.npair == 1 and {int(m.pair_geom1[0]), int(m.pair_geom2[0])} == {face.id, seat.id}
    d = _stand(m)
    gap = {}
    for opened in (0.0, 2.0):
        d.joint("arm_elbow_flex").qpos[0] = math.radians(P.ARM_REST_SEAT_DEG - opened)
        mujoco.mj_forward(m, d)
        gap[opened] = mujoco.mj_geomDistance(m, d, face.id, seat.id, 0.01, None)
    assert gap[0.0] == pytest.approx(0.0, abs=1e-5) and gap[2.0] > 0.0, gap


def test_rest_geoms_meet_at_the_seat():
    _rest_pair_meets_at_the_seat(load_model())


def test_model_without_meshes_keeps_the_rest_pair(tmp_path, monkeypatch):
    """Review Focus 3: a fresh clone (no STEPs, no meshes, no pad STL) builds the rest's two contact geoms and their
    pair all the same: they need only ARM_REST_CONTACT."""
    monkeypatch.setattr(so101, "ASSETS_DIR", tmp_path)
    assert not so101.assets_present()
    m = load_model(RobotConfig(cad_visuals=None))         # the arm's meshes only (test_cad_visuals: the CAD's)
    assert m.nmesh == 0
    _rest_pair_meets_at_the_seat(m)


def test_reset_applies_the_stow_caps():
    """Ruling SR6: the sim starts stowed, so construction and reset() put each arm servo's force range at +-its stow cap
    (hexapod.arm.stow_torque_limits); set_arm_torque_limits(None) gives back the built +-stall, and a limit over a
    servo's stall is held to its stall."""
    sim = Simulation()
    caps = harm.stow_torque_limits()
    stall = np.array([s.stall_torque for s in arm_servos()])
    arm = slice(18, 24)
    assert sim.model.actuator_forcerange[arm] == pytest.approx(np.column_stack([-caps, caps]))
    sim.set_arm_torque_limits(None)
    assert sim.model.actuator_forcerange[arm] == pytest.approx(np.column_stack([-stall, stall]))
    sim.set_arm_torque_limits(caps)                 # off the stall first, so the next call's clip is what shows
    sim.set_arm_torque_limits(2 * stall)
    assert sim.model.actuator_forcerange[arm] == pytest.approx(np.column_stack([-stall, stall]))
    sim.reset()
    assert sim.model.actuator_forcerange[arm] == pytest.approx(np.column_stack([-caps, caps]))


def test_torque_limits_refuse_nan_and_negatives():
    """Final review M7: a NaN limit (False under any(limits < 0)) raises like a negative one, the ranges left as they
    were."""
    sim = Simulation()
    before = sim.model.actuator_forcerange[18:24].copy()
    for bad in (np.array([np.nan, 1, 1, 1, 1, 1.0]), np.array([1, 1, -0.1, 1, 1, 1.0])):
        with pytest.raises(ValueError, match=r"N\*m >= 0"):
            sim.set_arm_torque_limits(bad)
    assert sim.model.actuator_forcerange[18:24] == pytest.approx(before)


def test_tool_site_matches_shared_fk():
    m = load_model()
    d = _stand(m)
    torso = _pose(d.body("torso").xpos, d.body("torso").xmat)
    tool = torso @ harm.tool_transform(harm.stow_pose())
    assert d.site("arm_tool").xpos == pytest.approx(tool[:3, 3], abs=1e-6)
    assert d.site("arm_tool").xmat.reshape(3, 3) == pytest.approx(tool[:3, :3], abs=1e-6)
    for name, frame in harm.link_transforms(harm.stow_pose()).items():
        want = torso @ frame
        assert d.body(f"arm_{name}").xpos == pytest.approx(want[:3, 3], abs=1e-6)
        assert d.body(f"arm_{name}").xmat.reshape(3, 3) == pytest.approx(want[:3, :3], abs=1e-6)


def test_grasp_site_is_the_held_items_centre():
    """arm_grasp is where cad.arm.held_item_point puts the item: the tool point (arm_tool), between the twin jaws on
    their mirror plane (spec G8), with the tool frame's axes."""
    d = _stand(load_model())
    assert d.site("arm_grasp").xpos == pytest.approx(d.site("arm_tool").xpos, abs=1e-9)
    assert d.site("arm_grasp").xmat == pytest.approx(d.site("arm_tool").xmat, abs=1e-9)


def test_model_builds_without_meshes(monkeypatch):
    cfg = RobotConfig(cad_visuals=None)                          # the arm's meshes only (test_cad_visuals: the CAD's)
    with_meshes = load_model(cfg)
    monkeypatch.setattr(so101, "assets_present", lambda: False)
    m = load_model(cfg)
    assert m.nmesh == 0
    assert m.body_mass == pytest.approx(with_meshes.body_mass, abs=1e-12)
    arm = {m.body(f"arm_{l}").id for l in P.ARM_COLLISION}
    prims = [g for g in range(m.ngeom) if m.geom_bodyid[g] in arm and m.geom(g).name not in REST_GEOMS]
    assert len(prims) == sum(len(v) for v in P.ARM_COLLISION.values())
    assert all(m.geom_group[g] == 0 and (m.geom_contype[g], m.geom_conaffinity[g]) == (5, 7) for g in prims)


def test_capsule_primitives(monkeypatch):
    """ARM_COLLISION's other form, ("capsule", r, p0, p1) in mm: all of today's shapes are boxes."""
    monkeypatch.setitem(P.ARM_COLLISION, "wrist", (("capsule", 10.0, (0.0, -20.0, 30.0), (0.0, -60.0, 30.0)),))
    m = load_model()
    (g,) = [g for g in range(m.ngeom) if m.geom_bodyid[g] == m.body("arm_wrist").id
            and m.geom_type[g] != mujoco.mjtGeom.mjGEOM_MESH]
    assert m.geom_type[g] == mujoco.mjtGeom.mjGEOM_CAPSULE
    assert m.geom_size[g][:2] == pytest.approx([0.010, 0.020])               # radius, half-length
    assert m.geom_pos[g] == pytest.approx([0.0, -0.040, 0.030])


def test_model_builds_without_gripper_meshes(tmp_path, monkeypatch):
    """Spec F8, G10: with the official meshes alone (not the twin
    gripper's from python -m cad.twin_jaw) the model still compiles, with no twin part mesh in it and the
    gripper's three links drawn as their ARM_COLLISION boxes (group 0). so101.ASSETS_DIR is the asset folder's one
    binding: so101.assets_present() and model_builder read it when called, not at import (R6)."""
    for stl in so101.ASSETS_DIR.glob("*.stl"):
        if not stl.name.startswith("gripper_"):
            shutil.copyfile(stl, tmp_path / stl.name)
    monkeypatch.setattr(so101, "ASSETS_DIR", tmp_path)
    assert not so101.assets_present()
    m = mujoco.MjModel.from_xml_string(build_mjcf(RobotConfig(arm=True), GaitParams()))
    assert not [m.mesh(i).name for i in range(m.nmesh) if m.mesh(i).name.startswith("arm_gripper_")]
    links = ("gripper", "moving_jaw_so101_v1", "jaw_b")
    gripper = {m.body(f"arm_{link}").id for link in links}
    boxes = [g for g in range(m.ngeom) if m.geom_bodyid[g] in gripper]
    assert len(boxes) == sum(len(P.ARM_COLLISION[link]) for link in links) == 8   # 4 on the gripper, with the camera's two boxes
    assert all(m.geom_type[g] == mujoco.mjtGeom.mjGEOM_BOX and m.geom_group[g] == 0 for g in boxes)


@needs_steps
def test_pick_open_clears_the_item():
    """The scripted pick opens the gripper to cad.twin_jaw.pick_open_deg() (spec F8, G5, ruling R24): the smallest whole
    degree at which the twin jaws' fingers clear the item's widest footprint plus PICK_JAW_MARGIN each side all the way
    from the tool point's level up to the item's top, where they pass it coming down."""
    from cad import twin_jaw
    want = twin_jaw.pick_open_deg()
    assert math.degrees(harm.PICK_OPEN) == pytest.approx(want), f"re-measure hexapod.arm.PICK_OPEN: {want:g} deg"


@needs_meshes
def test_meshes_are_the_arms_visuals():
    m = load_model(RobotConfig(cad_visuals=None))               # the arm's meshes only (test_cad_visuals: the CAD's)
    arm = {m.body(f"arm_{l}").id for l in P.ARM_COLLISION}
    geoms = [g for g in range(m.ngeom) if m.geom_bodyid[g] in arm and m.geom(g).name not in REST_GEOMS]
    meshes = [g for g in geoms if m.geom_type[g] == mujoco.mjtGeom.mjGEOM_MESH]
    visuals = [mesh for l in so101.links() if l.parent is not None for mesh in l.meshes if not mesh.collision]
    assert len(meshes) == len(visuals) and m.nmesh == len({v.name for v in visuals})
    assert all(m.geom_group[g] == 2 and m.geom_contype[g] == m.geom_conaffinity[g] == 0 for g in meshes)
    prims = [g for g in geoms if g not in meshes]               # still the collision shapes, hidden
    assert len(prims) == sum(len(v) for v in P.ARM_COLLISION.values())
    assert all(m.geom_group[g] == 3 and (m.geom_contype[g], m.geom_conaffinity[g]) == (5, 7) for g in prims)


# --- the item and the grasp ---

def test_item_rests_on_the_ground_at_spawn():
    cfg = RobotConfig(arm_item=ITEM_XY)
    m = load_model(cfg)
    d = _stand(m)
    half = np.array(P.ARM_ITEM_SIZE) / 2000
    assert d.body("item").xpos == pytest.approx([*ITEM_XY, half[2]])
    assert d.body("item").xquat == pytest.approx([1, 0, 0, 0])
    assert m.geom("item").size == pytest.approx(half) and m.body("item").mass[0] == pytest.approx(cfg.arm_item_mass)
    weld = m.equality("grasp")
    assert weld.type == mujoco.mjtEq.mjEQ_WELD and not m.eq_active0[weld.id] and not d.eq_active[weld.id]
    assert (m.body(weld.obj1id[0]).name, m.body(weld.obj2id[0]).name) == ("arm_gripper", "item")
    sim = Simulation(cfg)
    _run(sim, 0.5)
    assert sim.data.body("item").xpos == pytest.approx([*ITEM_XY, half[2]], abs=1e-3)
    assert sim.contacts("item") == [("item", "world")]


def test_item_is_not_payload():
    cfg = RobotConfig(arm_item=ITEM_XY)
    assert cfg.mass_with_payload() == pytest.approx(RobotConfig().mass_with_payload())
    assert load_model(cfg).body_mass.sum() == pytest.approx(cfg.mass_with_payload() + cfg.arm_item_mass, abs=1e-6)


def test_item_needs_the_arm():
    with pytest.raises(ValueError, match="arm"):
        RobotConfig(arm=False, arm_item=ITEM_XY)


def _place_item(sim, offset=(0.0, 0.0, 0.0)):
    """The item's centre on arm_grasp (plus offset, m), its axes the tool frame's (its 40 mm z across the jaws),
    at rest."""
    quat = np.zeros(4)
    mujoco.mju_mat2Quat(quat, sim.data.site("arm_grasp").xmat)
    joint = sim.model.joint("item")
    sim.data.qpos[joint.qposadr[0]:joint.qposadr[0] + 7] = [*(sim.data.site("arm_grasp").xpos + offset), *quat]
    sim.data.qvel[joint.dofadr[0]:joint.dofadr[0] + 6] = 0
    mujoco.mj_forward(sim.model, sim.data)


def _unstow(sim, q):
    """The arm driven out of the stow to q: its stow caps lifted first (SR6), as the pick does."""
    sim.set_arm_torque_limits(None)
    sim.set_arm_targets(q)


def test_grasp_only_near_the_item():
    sim = Simulation(RobotConfig(arm_item=ITEM_XY))
    weld = sim.model.equality("grasp").id
    assert sim.set_grasp(True) is False and not sim.data.eq_active[weld]    # stowed: the item is 0.3 m away
    _unstow(sim, UPRIGHT_OPEN)
    _run(sim, 2.0)
    _place_item(sim, offset=(P.ARM_GRASP_RADIUS / 1000 + 0.001, 0.0, 0.0))
    assert sim.set_grasp(True) is False and not sim.data.eq_active[weld]
    _place_item(sim, offset=(P.ARM_GRASP_RADIUS / 1000 - 0.001, 0.0, 0.0))
    assert sim.set_grasp(True) is True and sim.data.eq_active[weld]


def test_grasp_holds_the_item_where_it_is():
    """The weld takes the item's pose relative to the gripper when it turns on, not the model's qpos0 pose (which would
    yank it about 30 mm here): it moves under 1 mm in the 10 physics steps after, the controls held. Then it stays at
    the grasp point while the arm takes its weight (the arm itself sags a few mm); turned off, it drops."""
    sim = Simulation(RobotConfig(arm_item=ITEM_XY))
    weld = sim.model.equality("grasp").id
    _unstow(sim, UPRIGHT_OPEN)
    _run(sim, 2.0)
    _place_item(sim)
    start = sim.data.body("item").xpos.copy()
    assert sim.set_grasp(True) is True and sim.data.eq_active[weld]
    for _ in range(10):
        mujoco.mj_step(sim.model, sim.data)
    mujoco.mj_kinematics(sim.model, sim.data)
    assert np.linalg.norm(sim.data.body("item").xpos - start) < 0.001
    _run(sim, 0.2)
    mujoco.mj_kinematics(sim.model, sim.data)
    assert np.linalg.norm(sim.data.body("item").xpos - sim.data.site("arm_grasp").xpos) < 0.001
    assert sim.contacts("arm_") == []                                         # between the open jaws: neither
    assert sim.set_grasp(False) is False and not sim.data.eq_active[weld]
    _run(sim, 0.1)
    assert sim.data.body("item").xpos[2] < start[2] - 0.02


def test_reset_stows_and_lets_go():
    """reset() puts the arm back in the stow, touching nothing but its rest, and lets the item go."""
    sim = Simulation(RobotConfig(arm_item=ITEM_XY))
    _unstow(sim, UPRIGHT_OPEN)
    _run(sim, 1.0)
    _place_item(sim)
    assert sim.set_grasp(True)
    sim.reset()
    assert sim.arm_targets == pytest.approx(harm.stow_pose()) and _arm_q(sim) == pytest.approx(harm.stow_pose())
    assert sim.contacts("arm_", skip_rest=True) == []
    assert not sim.data.eq_active[sim.model.equality("grasp").id]


def test_arm_targets_clipped_and_sent():
    sim = Simulation()
    assert sim.arm_targets == pytest.approx(harm.stow_pose())
    sim.set_arm_targets(np.full(6, 10.0))
    assert sim.arm_targets == pytest.approx(sim.model.actuator_ctrlrange[18:, 1])
    assert sim.arm_targets[0] == pytest.approx(math.radians(P.ARM_PAN_RANGE_DEG))
    sim.step()
    assert sim.data.ctrl[18:] == pytest.approx(sim.arm_targets)
    with pytest.raises(ValueError):
        sim.set_arm_targets(np.zeros(5))


def test_bare_robot_has_no_arm_to_drive():
    sim = Simulation(RobotConfig(arm=False))
    assert sim.arm_targets.shape == (0,)
    sim.step()
    with pytest.raises(ValueError, match="arm"):
        sim.set_arm_targets(np.zeros(6))
    with pytest.raises(ValueError, match="arm"):
        sim.set_arm_torque_limits(None)
    with pytest.raises(ValueError, match="item"):
        sim.set_grasp(True)


def test_contacts_name_the_touching_bodies():
    """The stowed arm touches only its rest: the forearm (arm_lower_arm) on the upper arm, through the rest's pair
    (SR8), which skip_rest leaves out."""
    sim = Simulation(RobotConfig(arm_item=ITEM_XY))
    _run(sim, 0.2)
    assert sim.contacts("item") == [("item", "world")]
    assert sim.contacts("LF_") == [("LF_tibia", "world")]
    assert sim.contacts() == [("arm_lower_arm", "arm_upper_arm")]
    assert sim.contacts(skip_rest=True) == []


# --- telemetry and logs ---

def test_monitor_takes_each_servo_by_name():
    cfg = RobotConfig()
    mon = TorqueMonitor.from_model(load_model(cfg), cfg)
    servos = [*cfg.servos()] * 6 + list(arm_servos())
    assert mon.stall == pytest.approx([s.stall_torque for s in servos])
    assert mon.sustained == pytest.approx([s.sustained_fraction for s in servos])
    labels, values = mon.columns()
    assert len(labels.splitlines()) == len(values.splitlines()) == 1 + 6 + 2
    assert "shoulder_pan" in labels.splitlines()[7] and "gripper" in labels.splitlines()[8]


@pytest.fixture
def panel_counts(monkeypatch):
    """plot_log's panel count per call: plt.subplots' first argument, with the real call passed through."""
    import plot_log

    counts, real = [], plot_log.plt.subplots

    def spy(nrows, *args, **kwargs):
        counts.append(nrows)
        return real(nrows, *args, **kwargs)

    monkeypatch.setattr(plot_log.plt, "subplots", spy)
    return counts


def test_log_has_arm_columns(tmp_path, monkeypatch, panel_counts):
    path = tmp_path / "run.csv"
    sim = Simulation(log_path=path)
    _run(sim, 0.1)
    sim.close()
    with open(path, newline="", encoding="utf-8") as fh:
        header = next(csv.reader(fh))
    for joint in harm.ARM_JOINTS:
        assert {f"arm_{joint}_q", f"arm_{joint}_target", f"arm_{joint}_torque"} <= set(header)
    import plot_log

    monkeypatch.setattr(sys, "argv", ["plot_log.py", str(path)])
    plot_log.main()
    assert path.with_suffix(".png").exists()
    assert panel_counts == [5]       # 3 leg servos, and the arm's STS3215s and its STS3250 each in a panel (spec S1)


def test_plot_log_bare_robot(tmp_path, monkeypatch, panel_counts):
    path = tmp_path / "bare.csv"
    sim = Simulation(RobotConfig(arm=False), log_path=path)
    _run(sim, 0.1)
    sim.close()
    import plot_log

    monkeypatch.setattr(sys, "argv", ["plot_log.py", str(path)])
    plot_log.main()
    assert path.with_suffix(".png").exists() and panel_counts == [3]


def _quat_matrix(q):
    m = np.zeros(9)
    mujoco.mju_quat2Mat(m, np.divide(q, np.linalg.norm(q)))
    return m.reshape(3, 3)


def test_wrist_cam_axes_are_the_lens():
    """arm_wrist_cam (spec C7) looks where the lens does: MuJoCo's camera looks along its -z with +y up, the lens frame's
    (CAMERA_POSE's) z the view, x right, y down. So -C's z is G's z, C's x is G's x and C's y is -G's y, G being the
    gripper's frame turned by CAMERA_POSE."""
    m = load_model()
    d = _stand(m)
    mujoco.mj_forward(m, d)
    cam = m.camera("arm_wrist_cam").id
    C = d.cam_xmat[cam].reshape(3, 3)
    G = d.xmat[m.body("arm_gripper").id].reshape(3, 3) @ _quat_matrix(P.CAMERA_POSE[1])
    assert m.cam_bodyid[cam] == m.body("arm_gripper").id
    assert -C[:, 2] == pytest.approx(G[:, 2], abs=1e-9)
    assert C[:, 0] == pytest.approx(G[:, 0], abs=1e-9)
    assert C[:, 1] == pytest.approx(-G[:, 1], abs=1e-9)
    want = np.add(_quat_matrix(P.CAMERA_POSE[1]) @ np.array(P.CAMERA_RGB_LENS), P.CAMERA_POSE[0]) / 1000
    assert m.cam_pos[cam] == pytest.approx(want, abs=1e-9)


def test_wrist_camera_renders():
    """The wrist camera's fovy is the RGB imager's vertical field of view (55 degrees), and a 16:9 frame (86 across)
    renders a picture with something in it."""
    m = load_model()
    d = _stand(m)
    mujoco.mj_forward(m, d)
    cam = m.camera("arm_wrist_cam").id
    assert m.cam_fovy[cam] == 55
    with mujoco.Renderer(m, 180, 320) as renderer:
        renderer.update_scene(d, camera="arm_wrist_cam")
        image = renderer.render()
    assert image.shape == (180, 320, 3)
    assert image.std() > 0


def test_model_builds_without_camera_meshes(tmp_path, monkeypatch):
    """With the camera's STLs missing the model still builds, with no meshes (so101.assets_present needs them), the
    gripper drawn as its ARM_COLLISION boxes, and the camera still there (it needs no mesh)."""
    for stl in so101.ASSETS_DIR.glob("*.stl"):
        if stl.stem not in so101.CAMERA_MESHES:
            shutil.copyfile(stl, tmp_path / stl.name)
    monkeypatch.setattr(so101, "ASSETS_DIR", tmp_path)
    assert not so101.assets_present()
    m = mujoco.MjModel.from_xml_string(build_mjcf(RobotConfig(arm=True, cad_visuals=None), GaitParams()))
    assert m.nmesh == 0                                    # the arm's meshes only (test_cad_visuals: the CAD's)
    gripper = m.body("arm_gripper").id
    boxes = [g for g in range(m.ngeom) if m.geom_bodyid[g] == gripper and m.geom_type[g] == mujoco.mjtGeom.mjGEOM_BOX]
    assert len(boxes) == len(P.ARM_COLLISION["gripper"])
    assert m.camera("arm_wrist_cam").id >= 0

