"""Task 16: the URDF from the CAD, and the MJCF MuJoCo compiles from it; the SO-101 in it (arm plan, Task 7)."""
import shutil
import struct
import xml.etree.ElementTree as ET

import numpy as np
import pytest

mujoco = pytest.importorskip("mujoco")

from build123d import Compound, Location  # noqa: E402
from OCP.BRep import BRep_Tool  # noqa: E402
from OCP.TopLoc import TopLoc_Location  # noqa: E402

from cad import assembly, body, checks, leg, mass_report, so101, urdf  # noqa: E402
from cad import params as P  # noqa: E402
from cad.stances import STANCES  # noqa: E402
from cad.urdf import COLLISION_TOL, VISUAL_TOL, write_mjcf, write_urdf  # noqa: E402
from hexapod import arm as harm  # noqa: E402
from hexapod.cad_props import Inertial  # noqa: E402
from hexapod.config import JOINT_NAMES, LEG_NAMES, RobotConfig, arm_servo, leg_mounts  # noqa: E402
from hexapod.kinematics import leg_fk, leg_to_body  # noqa: E402
from hexapod.model_builder import load_model  # noqa: E402

CFG = RobotConfig(mass_props=None)
# The brief's test had the tibia at -70 .. 70 (the knee from 20); R26 raised the knee to 28, so the limits come from
# params: the tibia is the knee less 90.
RANGES_DEG = {"coxa": P.COXA_RANGE_DEG, "femur": P.FEMUR_RANGE_DEG,
              "tibia": (P.KNEE_RANGE_DEG[0] - 90.0, P.KNEE_RANGE_DEG[1] - 90.0)}
FOOT_MM = P.TIBIA_LEN - P.FOOT_R          # knee axis -> foot centre, down the tibia
ARM_LINKS = tuple(link for link in so101.links() if link.parent is not None)   # the stock base is ours, in base_link
LEG_JOINTS = len(LEG_NAMES) * len(JOINT_NAMES)
FOLDED_DEG = (0.0, -60.0, 90.0, 90.0, 0.0, P.TWIN_GRIPPER_RANGE_DEG[0])   # cad.arm's self-contact pose: the wrist
                                                                          # in the shoulder servo, the jaws closed
REACH_LF_KNEE_DEG = (-40.0, 50.0, 0.0, 0.0, 0.0, 0.0)  # the arm swung left and down: its wrist on the LF knee
BASE_COXA = {tuple(sorted(("base_link", f"{n}_coxa"))) for n in LEG_NAMES}
BASE_SHOULDER = ("arm_shoulder", "base_link")
TWIN_JAWS = ("arm_jaw_b", "arm_moving_jaw_so101_v1")     # siblings the gripper joint turns (hexapod.arm.adjacent)
WRIST_JAWS = {("arm_moving_jaw_so101_v1", "arm_wrist"), ("arm_jaw_b", "arm_wrist")}   # boxes overlap, meshes clear
ARM_EXCLUDED = {BASE_SHOULDER, TWIN_JAWS} | WRIST_JAWS   # (rulings S30, S31): the MJCF's arm excludes
# R44's one box-only touch (Task 10, the merge of main): the arm at 0, its jaws stretched ahead, and the RF leg at the
# low stance swung forward to coxa 42 with its knee folded to 160. Main's 210 mm tibia lifts the foot 0.31 mm into
# jaw B's collision box (its first, the jaw's; 0.28 with the blades); jaw B's meshes, its claw's among them, clear
# the foot by 3.7 mm (test_box_only_touch_meshes_clear; mujoco.mj_geomDistance on the MJCF). The mirror pose clears
# (LF at coxa -42, 3.91 mm, 1.84 with the blades: jaw B sits off the mirror plane), and the stow touches nothing in
# any pose.
BOX_ONLY_TOUCHES = {("low coxa 42 knee 160", None): [("RF_foot", "arm_jaw_b")]}
needs_meshes = pytest.mark.skipif(not so101.assets_present(), reason=so101.assets_missing())


def _want_mass() -> float:
    """kg, R-C: mass_report's robot (total_mass: the torso and six legs), its arm base and the SO-101's links (the
    official inertials; its stock base is left out, ours replaces it)."""
    p = mass_report.properties()
    return p.total_mass + p.arm_base.mass + sum(link.inertial.mass for link in ARM_LINKS)


@pytest.fixture(scope="module")
def urdf_path(tmp_path_factory):
    return write_urdf(tmp_path_factory.mktemp("urdf"))


@pytest.fixture(scope="module")
def model(urdf_path):
    return mujoco.MjModel.from_xml_path(str(urdf_path))


@pytest.fixture(scope="module")
def mjcf_path(urdf_path):
    return write_mjcf(urdf_path)


@pytest.fixture(scope="module")
def mjcf(mjcf_path):
    return mujoco.MjModel.from_xml_path(str(mjcf_path))


def _pose(model, angles_deg: dict[str, tuple[float, float, float]], arm=None):
    """MjData at the legs' angles (deg, per leg) and the arm's joints at arm (rad, ARM_JOINTS order; None: 0), jaw B's
    mimic joint at its angle (hexapod.arm.mimic_angles)."""
    data = mujoco.MjData(model)
    for n, a in angles_deg.items():
        for j, v in zip(JOINT_NAMES, np.radians(a)):
            data.qpos[model.joint(f"{n}_{j}").qposadr[0]] = v
    q = np.zeros(6) if arm is None else np.asarray(arm, dtype=float)
    for j, v in zip(harm.ARM_JOINTS, q):
        data.qpos[model.joint(f"arm_{j}").qposadr[0]] = v
    for link, v in zip([l for l in ARM_LINKS if l.mimic is not None], harm.mimic_angles(q)):
        data.qpos[model.joint(f"arm_{link.joint}").qposadr[0]] = v
    mujoco.mj_kinematics(model, data)
    return data


# --- the brief's tests ---

def test_joints_and_limits(model):
    """The legs' 18 hinges, every one limited to params' range (R26: derived, not the brief's -70 .. 70 for the
    tibia), and the arm's 6 and jaw B's mimic hinge."""
    assert model.njnt == LEG_JOINTS + len(harm.ARM_JOINTS) + 1
    for n in LEG_NAMES:
        for j in JOINT_NAMES:
            jnt = model.joint(f"{n}_{j}")
            assert jnt.type[0] == mujoco.mjtJoint.mjJNT_HINGE
            assert model.jnt_limited[jnt.id]
            assert jnt.range == pytest.approx(np.radians(RANGES_DEG[j]))
            assert jnt.range == pytest.approx(np.radians(CFG.joint_ranges_deg()[JOINT_NAMES.index(j)]))


def test_arm_in_the_urdf(model):
    """The arm plan's: 25 hinges, the legs' 18, the SO-101's six named as the sim's (arm_<joint>) and limited to
    hexapod.arm.joint_limits() (the official ranges, the pan narrowed to +-ARM_PAN_RANGE_DEG by spec D2, the gripper
    the twin range), and jaw B's mimic (arm_jaw_b); at the stow the tool frame (arm_tool, at the twin tool point:
    so101.site's gripperframe) is where the shared FK puts it."""
    assert model.njnt == 25
    for j, (lo, hi) in zip(harm.ARM_JOINTS, harm.joint_limits()):
        jnt = model.joint(f"arm_{j}")
        assert jnt.type[0] == mujoco.mjtJoint.mjJNT_HINGE and model.jnt_limited[jnt.id]
        assert jnt.range == pytest.approx((lo, hi))
    assert model.joint("arm_shoulder_pan").range == pytest.approx(np.radians((-1, 1)) * P.ARM_PAN_RANGE_DEG)
    tool = harm.tool_transform(harm.stow_pose())
    data = _pose(model, {}, harm.stow_pose())
    assert data.body("arm_tool").xpos == pytest.approx(tool[:3, 3], abs=0.5e-3)
    assert data.body("arm_tool").xmat.reshape(3, 3) == pytest.approx(tool[:3, :3], abs=1e-9)


def test_urdf_mass_with_arm(model):
    """The arm plan's (R-C): the URDF's mass is mass_report.properties().total_mass (the torso and six legs: the
    committed JSON's equals it only with the vendor STEPs it was written from; a clone without the gitignored STEPs
    builds boxes), plus the arm base (properties().arm_base) and the SO-101's links (so101's inertials, the stock base
    left out), as urdf.check compares it."""
    p = mass_report.properties()
    arm = p.arm_base.mass + sum(link.inertial.mass for link in ARM_LINKS)
    assert model.body_mass.sum() == pytest.approx(p.total_mass + arm, abs=1e-6)


def test_feet_at_walk_stance(model):
    a = STANCES["walk"].sim_angles_deg()
    data = _pose(model, {n: a for n in LEG_NAMES})
    for m in leg_mounts(CFG):
        want = leg_to_body(leg_fk(np.radians(a), CFG), m)
        assert data.body(f"{m.name}_foot").xpos == pytest.approx(want, abs=0.5e-3), m.name


def test_mjcf_written(urdf_path, mjcf_path, mjcf):
    """MuJoCo's own XML of the URDF loads beside it (its meshes found: one per file the URDF names) and excludes the
    base_link-coxa contacts (R44), the base_link-shoulder one, the twin jaws' and the wrist's with each jaw link (S30,
    S31); mj_saveLastXML writes 6 significant digits, so the mass holds to that."""
    assert mjcf_path == urdf_path.parent / "hexapod_cad.xml"
    files = {m.get("filename") for m in ET.parse(urdf_path).getroot().iter("mesh")}
    assert mjcf.nu == 0 and mjcf.njnt == 25 and mjcf.nmesh == len(files)
    assert mjcf.body_mass.sum() == pytest.approx(_want_mass(), rel=1e-5)
    excluded = {tuple(sorted(mjcf.body(b).name for b in divmod(int(x), 1 << 16))) for x in mjcf.exclude_signature}
    assert excluded == BASE_COXA | ARM_EXCLUDED


# --- joints ---

def test_effort_and_velocity(urdf_path, model):
    """Each joint's effort is its servo's stall torque and its velocity the no-load speed (hexapod.config); MuJoCo
    keeps the effort as the joint's actuator force range."""
    joints = {j.get("name"): j for j in ET.parse(urdf_path).getroot().iter("joint")}
    for n in LEG_NAMES:
        for j, servo in zip(JOINT_NAMES, CFG.servos()):
            lim = joints[f"{n}_{j}"].find("limit")
            assert joints[f"{n}_{j}"].get("type") == "revolute"
            assert float(lim.get("effort")) == pytest.approx(servo.stall_torque)
            assert float(lim.get("velocity")) == pytest.approx(servo.no_load_speed)
            assert model.jnt_actfrcrange[model.joint(f"{n}_{j}").id] == pytest.approx(
                [-servo.stall_torque, servo.stall_torque])
    for j in harm.ARM_JOINTS:                                        # spec S1: a servo per joint
        servo = arm_servo(j)
        lim = joints[f"arm_{j}"].find("limit")
        assert joints[f"arm_{j}"].get("type") == "revolute"
        assert float(lim.get("effort")) == pytest.approx(servo.stall_torque)
        assert float(lim.get("velocity")) == pytest.approx(servo.no_load_speed)


def test_joint_frames(model):
    """The coxa about z at the leg mount (hip xy, turned by its yaw), the femur and tibia about -y at (COXA_LEN, 0, 0)
    and (FEMUR_LEN, 0, 0), the foot fixed TIBIA_LEN - FOOT_R down the tibia; each joint on its body's origin."""
    for m in leg_mounts(CFG):
        yaw = np.array([np.cos(m.yaw / 2), 0, 0, np.sin(m.yaw / 2)])
        frames = {"coxa": ((*m.hip_xy, 0.0), yaw), "femur": ((P.COXA_LEN / 1000, 0, 0), (1, 0, 0, 0)),
                  "tibia": ((P.FEMUR_LEN / 1000, 0, 0), (1, 0, 0, 0)), "foot": ((0, 0, -FOOT_MM / 1000), (1, 0, 0, 0))}
        for link, (pos, quat) in frames.items():
            b = model.body(f"{m.name}_{link}")
            assert b.pos == pytest.approx(pos, abs=1e-12) and b.quat == pytest.approx(quat, abs=1e-9)
        for j, axis in zip(JOINT_NAMES, ((0, 0, 1), (0, -1, 0), (0, -1, 0))):
            jnt = model.joint(f"{m.name}_{j}")
            assert jnt.axis == pytest.approx(axis) and jnt.pos == pytest.approx((0, 0, 0))
            assert model.body(jnt.bodyid[0]).name == f"{m.name}_{j}"
        assert model.body(f"{m.name}_foot").jntnum[0] == 0


def test_arm_link_frames_are_the_shared_fk(model):
    """Every arm link body (arm_<official link>) and the tool frame sit where hexapod.arm puts them (the sim's and the
    CAD's frames), at the stow and with every joint turned: the mount on base_link, the joints' origins, turns and
    axes, and the gripperframe site's place on the gripper. The tool frame is fixed to the gripper."""
    lim = harm.joint_limits()
    for q in (harm.stow_pose(), lim[:, 0] + 0.3 * (lim[:, 1] - lim[:, 0])):
        data = _pose(model, {}, q)
        frames = harm.link_transforms(q)
        for link in ARM_LINKS:
            b = data.body(f"arm_{link.name}")
            assert b.xpos == pytest.approx(frames[link.name][:3, 3], abs=1e-9), link.name
            assert b.xmat.reshape(3, 3) == pytest.approx(frames[link.name][:3, :3], abs=1e-9), link.name
        tool = harm.tool_transform(q)
        assert data.body("arm_tool").xpos == pytest.approx(tool[:3, 3], abs=1e-9)
        assert data.body("arm_tool").xmat.reshape(3, 3) == pytest.approx(tool[:3, :3], abs=1e-9)
    assert model.body("arm_shoulder").parentid[0] == model.body("base_link").id
    assert model.body("arm_tool").parentid[0] == model.body("arm_gripper").id and model.body("arm_tool").jntnum[0] == 0
    for link in ARM_LINKS:
        jnt = model.joint(f"arm_{link.joint}")
        assert model.body(jnt.bodyid[0]).name == f"arm_{link.name}" and jnt.pos == pytest.approx((0, 0, 0))
        assert jnt.axis == pytest.approx(link.axis)


def _rot(axis: int, a: float) -> np.ndarray:
    """A turn by a about the frame's axis (0 x, 1 y, 2 z), right-handed."""
    c, s = np.cos(a), np.sin(a)
    i, j = (axis + 1) % 3, (axis + 2) % 3
    r = np.eye(3)
    r[i, i], r[i, j], r[j, i], r[j, j] = c, -s, s, c
    return r


_HALF = float(np.sqrt(0.5))


@pytest.mark.parametrize("quat", sorted({link.quat for link in so101.links()}
                                        | {m.quat for link in so101.links() for m in link.meshes}
                                        | {so101.site(harm.TOOL_SITE)[2],
                                           (_HALF, 0.0, _HALF, 0.0), (_HALF, 0.0, -_HALF, 0.0),   # pitch +-90
                                           (0.5, 0.5, 0.5, -0.5), (0.5, -0.5, 0.5, 0.5),           # and a roll
                                           (0.3, -0.4, 0.5, 0.7), (0.0, 0.0, 0.0, 1.0)}))
def test_quat_rpy(quat):
    """urdf.quat_rpy: a MuJoCo quaternion (w, x, y, z; normalised as MuJoCo does) as URDF's roll, pitch and yaw, the
    turn Rz(yaw) Ry(pitch) Rx(roll), including at pitch +-90 deg (every official mesh pose is quarter turns)."""
    want = np.zeros(9)
    mujoco.mju_quat2Mat(want, np.divide(quat, np.linalg.norm(quat)))
    roll, pitch, yaw = urdf.quat_rpy(quat)
    assert _rot(2, yaw) @ _rot(1, pitch) @ _rot(0, roll) == pytest.approx(want.reshape(3, 3), abs=1e-12)


def test_link_frames_match_the_cad(model):
    """Every link body sits where the CAD puts its link frame (cad.assembly.link_location), each leg at its own coxa
    angle off the walk stance: the meshes and inertials, built in the CAD's link frames, ride with the joints."""
    coxa = dict(zip(LEG_NAMES, (30.0, -20.0, 10.0, -30.0, 20.0, -10.0)))
    angles = {n: assembly.leg_angles("walk", coxa[n]) for n in LEG_NAMES}
    data = _pose(model, angles)
    for n in LEG_NAMES:
        for link in leg.LINKS:
            t = assembly.link_location(n, link, angles[n]).wrapped.Transformation()
            pos = [t.Value(i, 4) / 1000 for i in (1, 2, 3)]
            rot = np.array([[t.Value(i, k) for k in (1, 2, 3)] for i in (1, 2, 3)])
            b = data.body(f"{n}_{link}")
            assert b.xpos == pytest.approx(pos, abs=1e-9) and b.xmat.reshape(3, 3) == pytest.approx(rot, abs=1e-9)


# --- inertials ---

def _inertial(model, name: str) -> Inertial:
    """A body's inertial from MuJoCo (principal axes and moments) as the full tensor in the body frame."""
    b = model.body(name)
    r = np.zeros(9)
    mujoco.mju_quat2Mat(r, b.iquat)
    r = r.reshape(3, 3)
    t = r @ np.diag(b.inertia) @ r.T
    return Inertial(float(b.mass[0]), tuple(b.ipos), (t[0, 0], t[1, 1], t[2, 2], t[0, 1], t[0, 2], t[1, 2]))


def _assert_same(a: Inertial, b: Inertial) -> None:
    assert a.mass == pytest.approx(b.mass, rel=1e-9)
    assert a.com == pytest.approx(b.com, abs=1e-9)
    assert a.inertia == pytest.approx(b.inertia, rel=1e-6, abs=1e-12)


def test_inertials_match_the_report(model):
    """Each body's mass, CoM and full inertia tensor (its products' signs too) are mass_report's link inertials; the
    tibia's is split between the tibia and the foot (its foot cap), which together are mass_report's tibia. base_link
    carries the arm base too (spec D9: it is fixed), each arm link its official inertial; the tool frame none."""
    li = mass_report.link_inertials()
    _assert_same(_inertial(model, "base_link"), mass_report.combine([li["torso"], mass_report.arm_base_inertial()]))
    for link in ARM_LINKS:
        _assert_same(_inertial(model, f"arm_{link.name}"), link.inertial)
    assert model.body("arm_tool").mass[0] == 0
    for n in LEG_NAMES:
        _assert_same(_inertial(model, f"{n}_coxa"), li["coxa"])
        _assert_same(_inertial(model, f"{n}_femur"), li["femur"])
        tibia, foot = _inertial(model, f"{n}_tibia"), _inertial(model, f"{n}_foot")
        shift = model.body(f"{n}_foot").pos
        _assert_same(mass_report.combine([tibia, Inertial(foot.mass, tuple(np.add(foot.com, shift)), foot.inertia)]),
                     li["tibia"])
    cap = dict(leg.link_solids()["tibia"])["foot_cap"]
    assert _inertial(model, "LF_foot").mass == pytest.approx(
        mass_report.solid_inertial(cap, mass_report._density("foot_cap")).mass, rel=1e-9)


# --- geometry ---

def _boxes(m, body: str, collide: bool) -> np.ndarray:
    """A body's box geoms that collide (or the visual ones), each (size, pos, quat with w >= 0), sorted; m."""
    rows = []
    for g in range(m.ngeom):
        if (m.geom_bodyid[g] == m.body(body).id and m.geom_type[g] == mujoco.mjtGeom.mjGEOM_BOX
                and bool(m.geom_contype[g] or m.geom_conaffinity[g]) == collide):
            q = m.geom_quat[g] * (1 if m.geom_quat[g][0] >= 0 else -1)
            rows.append((*m.geom_size[g], *m.geom_pos[g], *q))
    return np.array(sorted(rows))


def test_arm_collision_is_the_sims(model):
    """Each arm link collides as its ARM_COLLISION boxes (spec D1), as the sim's does (hexapod.model_builder): the same
    sizes, places and turns in the link's frame."""
    sim = load_model()
    for link in ARM_LINKS:
        ours = _boxes(model, f"arm_{link.name}", collide=True)
        assert len(ours) == len(P.ARM_COLLISION[link.name])
        assert ours == pytest.approx(_boxes(sim, f"arm_{link.name}", collide=True), abs=1e-9), link.name


def _mesh_geoms(m, body: str, prefix: str = "") -> list[tuple[str, np.ndarray, np.ndarray]]:
    """A body's visual mesh geoms: (mesh name, pos, quat with w >= 0), sorted; the mesh names lose `prefix` (the sim's
    lose "arm_", which it puts before every arm mesh's name: the rest pad's own "arm_" stays)."""
    out = []
    for g in range(m.ngeom):
        if m.geom_bodyid[g] == m.body(body).id and m.geom_type[g] == mujoco.mjtGeom.mjGEOM_MESH:
            q = m.geom_quat[g] * (1 if m.geom_quat[g][0] >= 0 else -1)
            out.append((m.mesh(m.geom_dataid[g]).name.removeprefix(prefix), m.geom_pos[g].copy(), q))
    return sorted(out, key=lambda r: (r[0], *np.round(r[1], 6)))


@needs_meshes
def test_arm_visuals_are_the_official_meshes(urdf_path, model):
    """With the SO-101 meshes here, each arm link's visuals are its official meshes (not their collision-class
    duplicates), copied byte for byte beside the URDF's own and placed as the sim places them."""
    sim = load_model()
    for link in ARM_LINKS:
        ours, theirs = _mesh_geoms(model, f"arm_{link.name}"), _mesh_geoms(sim, f"arm_{link.name}", "arm_")
        assert [r[0] for r in ours] == sorted(m.name for m in link.meshes if not m.collision)
        assert [r[0] for r in ours] == [r[0] for r in theirs]
        for (_, p, q), (_, p2, q2) in zip(ours, theirs):
            assert p == pytest.approx(p2, abs=1e-6) and q == pytest.approx(q2, abs=1e-6)
        assert len(_boxes(model, f"arm_{link.name}", collide=False)) == 0
    for name in {m.name for link in ARM_LINKS for m in link.meshes}:
        copied = urdf_path.parent / "meshes" / f"{name}.stl"
        assert copied.read_bytes() == (so101.ASSETS_DIR / f"{name}.stl").read_bytes()


def test_export_without_the_meshes(urdf_path, monkeypatch, tmp_path):
    """On a clone without the SO-101 meshes the URDF draws each arm link as its collision boxes and names no file of
    theirs; it compiles (with the URDF's own meshes) to the same joints and mass."""
    monkeypatch.setattr(so101, "assets_present", lambda: False)
    text = urdf.urdf_text()
    (tmp_path / "meshes").mkdir()
    for p in (urdf_path.parent / "meshes").glob("*.stl"):
        if p.stem.endswith(("_visual", "_collision")):
            shutil.copy(p, tmp_path / "meshes" / p.name)
    path = tmp_path / urdf.URDF_NAME
    path.write_text(text, encoding="utf-8")
    m = mujoco.MjModel.from_xml_path(str(path))
    assert m.njnt == 25 and m.body_mass.sum() == pytest.approx(_want_mass(), abs=1e-6)
    files = {el.get("filename") for el in ET.parse(path).getroot().iter("mesh")}
    assert files and all(f.endswith(("_visual.stl", "_collision.stl")) for f in files)
    for link in ARM_LINKS:
        name = f"arm_{link.name}"
        assert _boxes(m, name, collide=False) == pytest.approx(_boxes(m, name, collide=True), abs=1e-12)
        assert not _mesh_geoms(m, name)


def test_mimic_joint_in_the_urdf(urdf_path, monkeypatch, tmp_path):
    """jaw B's link on its own joint, arm_jaw_b, a <mimic> of arm_gripper at -1 (R6): limited to its own range, the
    twin gripper's (-4.5, 96) deg mirrored, with the gripper servo's effort and velocity.
    MuJoCo compiles the mimic as one joint equality, and write_mjcf excludes the two jaws' contact (siblings that one
    joint turns: MuJoCo's parent-child filter doesn't see them) and the wrist's with each (S30, S31). Without the
    SO-101 meshes, the URDF's own copied beside it (as test_export_without_the_meshes)."""
    monkeypatch.setattr(so101, "assets_present", lambda: False)
    text = urdf.urdf_text()
    (tmp_path / "meshes").mkdir()
    for p in (urdf_path.parent / "meshes").glob("*.stl"):
        if p.stem.endswith(("_visual", "_collision")):
            shutil.copy(p, tmp_path / "meshes" / p.name)
    path = tmp_path / urdf.URDF_NAME
    path.write_text(text, encoding="utf-8")
    joint = next(j for j in ET.parse(path).getroot().iter("joint") if j.get("name") == "arm_jaw_b")
    assert joint.find("mimic").attrib == {"joint": "arm_gripper", "multiplier": "-1", "offset": "0"}
    assert (joint.find("parent").get("link"), joint.find("child").get("link")) == ("arm_gripper", "arm_jaw_b")
    lim, servo = joint.find("limit"), arm_servo("gripper")
    assert (float(lim.get("lower")), float(lim.get("upper"))) == pytest.approx(np.radians((-96.0, 4.5)), abs=1e-11)
    assert float(lim.get("effort")) == pytest.approx(servo.stall_torque)
    assert float(lim.get("velocity")) == pytest.approx(servo.no_load_speed)
    m = mujoco.MjModel.from_xml_path(str(path))
    assert m.njnt == LEG_JOINTS + 7 and m.neq == 1 and m.eq_type[0] == mujoco.mjtEq.mjEQ_JOINT
    assert (m.joint(m.eq_obj1id[0]).name, m.joint(m.eq_obj2id[0]).name) == ("arm_jaw_b", "arm_gripper")
    assert list(m.eq_data[0][:5]) == [0.0, -1.0, 0.0, 0.0, 0.0]
    mjcf = mujoco.MjModel.from_xml_path(str(write_mjcf(path)))
    excluded = {tuple(sorted(mjcf.body(b).name for b in divmod(int(x), 1 << 16))) for x in mjcf.exclude_signature}
    assert excluded == BASE_COXA | ARM_EXCLUDED


def test_self_contacts_set_the_mimic_joint(monkeypatch):
    """self_contacts poses the mimic joints too (hexapod.arm.mimic_angles): its mj_forward sees arm_jaw_b (on jaw B's
    link) at minus the gripper's angle. The model is the sim's (load_model), whose joints are named
    as the URDF's."""
    model = load_model()
    seen, real = [], mujoco.mj_forward

    def spy(m, d):
        seen.append(float(d.qpos[m.joint("arm_jaw_b").qposadr[0]]))
        real(m, d)

    monkeypatch.setattr(mujoco, "mj_forward", spy)
    urdf.self_contacts(model, None, (10.0, -20.0, 30.0, -40.0, 50.0, 25.0))
    assert seen == [pytest.approx(np.radians(-25.0), abs=1e-15)]


def test_foot_sphere(model):
    """The foot's one collision geom is a FOOT_R sphere on its body's origin (the foot centre)."""
    for n in LEG_NAMES:
        b = model.body(f"{n}_foot")
        spheres = [g for g in range(model.ngeom) if model.geom_bodyid[g] == b.id
                   and model.geom_type[g] == mujoco.mjtGeom.mjGEOM_SPHERE]
        assert len(spheres) == 1
        g = model.geom(spheres[0])
        assert g.size[0] == pytest.approx(P.FOOT_R / 1000) and g.pos == pytest.approx((0, 0, 0), abs=1e-12)
        assert g.contype[0] or g.conaffinity[0]


def _stl(path) -> tuple[np.ndarray, np.ndarray, int]:
    """A binary STL's vertex bounding box (min, max; its own units) and triangle count."""
    data = path.read_bytes()
    n = struct.unpack_from("<I", data, 80)[0]
    assert len(data) == 84 + 50 * n
    rec = np.dtype([("normal", "<f4", 3), ("v", "<f4", (3, 3)), ("attr", "<u2")])
    v = np.frombuffer(data, dtype=rec, count=n, offset=84)["v"].reshape(-1, 3).astype(float)
    return v.min(axis=0), v.max(axis=0), n


def _cad_solids() -> dict:
    """Each mesh's solids from the CAD, in its link frame (mm): the body's and the arm base's in base_link's, the foot
    cap in the foot frame."""
    ls = leg.link_solids()
    return {"base_link": [s for _, s, _ in body.body_solids()] + [p.solid for p in assembly.arm_base_parts()],
            "coxa": [s for _, s in ls["coxa"]],
            "femur": [s for _, s in ls["femur"]], "tibia": [s for label, s in ls["tibia"] if label != "foot_cap"],
            "foot": [s.moved(Location((0, 0, FOOT_MM))) for label, s in ls["tibia"] if label == "foot_cap"]}


def _box(solids) -> tuple[np.ndarray, np.ndarray]:
    box = Compound(solids).bounding_box()
    return np.array(tuple(box.min)), np.array(tuple(box.max))


def _spans(mesh: tuple[np.ndarray, np.ndarray], box: tuple[np.ndarray, np.ndarray], tol: float) -> bool:
    """A mesh's box (min, max) lies inside the solids' box and within tol of it (its nodes lie on the surface)."""
    (mlo, mhi), (lo, hi) = mesh, box
    return bool(np.all(mlo >= lo - 1e-3) and np.all(mlo <= lo + tol + 1e-3)
                and np.all(mhi <= hi + 1e-3) and np.all(mhi >= hi - tol - 1e-3))


def test_meshes_are_the_cad_in_link_frames(urdf_path):
    """Every mesh of the CAD (STL in mm, scale 0.001) spans its solids' bounding box in its link frame, to within its
    deflection: each visual mesh the CAD's link (base_link's with the arm base), each collision mesh its
    collision_solids entry (the arm base one of base_link's pieces), the coxa's, femur's and tibia's their links again,
    and base_link's pieces together the whole body. The SO-101's meshes are the official ones, in m (no scale), when
    they're here (test_arm_visuals_are_the_official_meshes). The meshes folder holds just these."""
    meshes = {}
    for link in ET.parse(urdf_path).getroot().iter("link"):
        for use in ("visual", "collision"):
            for el in link.iter(use):
                mesh = el.find("geometry/mesh")
                if mesh is not None:
                    meshes[mesh.get("filename")] = (use, mesh.get("scale"))
    pieces = [f"base_link_{p}" for p in urdf.base_collision_pieces()]
    assert "base_link_arm_base" in pieces
    mm = "0.001 0.001 0.001"
    want = ({f"meshes/{link}_visual.stl": ("visual", mm) for link in ("base_link", "coxa", "femur", "tibia", "foot")}
            | {f"meshes/{name}_collision.stl": ("collision", mm) for name in (*pieces, "coxa", "femur", "tibia")})
    arm = ({f"meshes/{m.name}.stl": ("visual", None) for link in ARM_LINKS for m in link.meshes if not m.collision}
           if so101.assets_present() else {})
    assert meshes == want | arm
    assert {p.name for p in (urdf_path.parent / "meshes").iterdir()} == {f.split("/")[1] for f in want | arm}
    stl = {f: _stl(urdf_path.parent / f) for f in want}
    tol = {"visual": VISUAL_TOL[0], "collision": COLLISION_TOL[0]}
    cad = _cad_solids()
    for link, solids in cad.items():
        assert _spans(stl[f"meshes/{link}_visual.stl"][:2], _box(solids), tol["visual"]), link
    for name, solids in urdf.collision_solids().items():
        assert _spans(stl[f"meshes/{name}_collision.stl"][:2], _box(solids), tol["collision"]), name
        if name in cad:
            assert _spans(stl[f"meshes/{name}_collision.stl"][:2], _box(cad[name]), tol["collision"]), name
            assert stl[f"meshes/{name}_collision.stl"][2] < stl[f"meshes/{name}_visual.stl"][2]
    base = (np.min([stl[f"meshes/{p}_collision.stl"][0] for p in pieces], axis=0),
            np.max([stl[f"meshes/{p}_collision.stl"][1] for p in pieces], axis=0))
    assert _spans(base, _box(cad["base_link"]), tol["collision"])


def _area(p: np.ndarray) -> float:
    return float(sum(p[i - 1][0] * p[i][1] - p[i][0] * p[i - 1][1] for i in range(len(p))) / 2)


def _convex(p: np.ndarray) -> bool:
    n = len(p)
    return all((p[i] - p[i - 1])[0] * (p[(i + 1) % n] - p[i])[1] - (p[i] - p[i - 1])[1] * (p[(i + 1) % n] - p[i])[0]
               >= -1e-9 for i in range(n))


def test_convex_polygons():
    """A comb (three teeth on a bar, four reflex corners) splits into convex polygons with the same area."""
    comb = np.array([(0, 0), (50, 0), (50, 30), (40, 30), (40, 10), (30, 10), (30, 30), (20, 30), (20, 10), (10, 10),
                     (10, 30), (0, 30)], dtype=float)
    pieces = urdf.convex_polygons(comb)
    assert all(_convex(p) for p in pieces) and 2 <= len(pieces) <= 5
    assert sum(_area(p) for p in pieces) == pytest.approx(_area(comb)) == 50 * 10 + 3 * 10 * 20


def test_plates_tiled_by_convex_prisms():
    """base_link's plate pieces are prisms over convex polygons that tile the plates' outline (cad.body.plate_outline,
    its nose arcs as chords just inside) and span the plates' depth."""
    outline = urdf.outline_polygon()
    tiles = urdf.convex_polygons(outline)
    assert all(_convex(t) for t in tiles)
    assert sum(_area(t) for t in tiles) == pytest.approx(_area(outline), rel=1e-12)
    assert _area(outline) == pytest.approx(body.plate_outline().area, rel=1e-3)
    prisms = {k: v for k, v in urdf.base_collision_pieces().items() if k.startswith("plates_")}
    assert len(prisms) == len(tiles)
    plates = [s.bounding_box() for label, s, _ in body.body_solids() if label in ("body_bottom", "body_top")]
    (lo, hi) = _box([s for (s,) in prisms.values()])
    assert lo[2] == pytest.approx(min(b.min.Z for b in plates)) and hi[2] == pytest.approx(max(b.max.Z for b in plates))
    assert all(lo[0] - 1e-6 <= b.min.X and b.max.X <= hi[0] + 1e-6 and lo[1] - 1e-6 <= b.min.Y
               and b.max.Y <= hi[1] + 1e-6 for b in plates)


def _contact_poses() -> dict[str, tuple[float, float, float] | None]:
    """R44's poses, every leg alike: qpos 0; each stance; its stride extremes (cad.checks); femur and knee at both range
    ends, the other joints at the stance, with the coxa at 0 and at both its range ends; the R27 boundary pose; and the
    gait's poses (cad.body.gait_angles). The tests take each with the arm's joints at 0 and stowed (spec D5)."""
    out: dict[str, tuple[float, float, float] | None] = {"qpos 0": None}
    for s, st in STANCES.items():
        a = st.sim_angles_deg()
        out[s] = a
        out |= {f"{s} {k}": v for k, v in checks.stride_extremes(s).items()}
        for c in (0.0, *P.COXA_RANGE_DEG):
            out[f"{s} coxa {c:g}"] = st.sim_angles_deg(c)
            out |= {f"{s} coxa {c:g} femur {f:g}": (c, f, a[2]) for f in P.FEMUR_RANGE_DEG}
            out |= {f"{s} coxa {c:g} knee {k:g}": (c, a[1], k - 90.0) for k in P.KNEE_RANGE_DEG}
    out["R27"] = (0.0, P.FEMUR_RANGE_DEG[0], P.KNEE_MIN_AT_FEMUR_MIN - 90.0)
    out |= {f"gait pose {i}": a for i, a in enumerate(body.gait_angles())}
    return out


def test_no_self_contact(model, mjcf):
    """R44: the MJCF has no contact in any of the poses, the arm's joints at 0 or stowed; the URDF compiled as it is
    has only ones the MJCF excludes: base_link-coxa, the twin jaws' and the wrist's with each jaw link (the femurs and
    tibias clear base_link's pieces: one hull of the body or of a plate fills the plates' cut-outs for the legs'
    sweeps, where the femurs pass at the ends of the coxa range; at 0 the jaw links' boxes meet each other and the
    wrist's, S30). base_link-arm_shoulder, which the MJCF still excludes, no longer touches: on the pan turntable (the
    2026-12-10 design) the shoulder's lowest box is the new bracket's, which stops at its flange on the hub's top,
    3 mm over the unit's fixed parts (the upper outer ring's top), at every pan angle. The one exception is
    BOX_ONLY_TOUCHES', exactly: jaw B's box and a foot at a corner pose, the meshes clear."""
    poses = {(p, arm): a for p, a in _contact_poses().items() for arm in (None, P.ARM_STOW_DEG)}
    assert {p: h for p, a in poses.items() if (h := urdf.self_contacts(mjcf, a, p[1]))} == BOX_ONLY_TOUCHES
    assert {p: h for p, a in poses.items()
            if (h := set(urdf.self_contacts(model, a, p[1])) - BASE_COXA - ARM_EXCLUDED)} == \
        {p: set(h) for p, h in BOX_ONLY_TOUCHES.items()}
    assert set(urdf.self_contacts(model)) == BASE_COXA | (ARM_EXCLUDED - {BASE_SHOULDER})


@needs_meshes
def test_box_only_touch_meshes_clear(mjcf):
    """BOX_ONLY_TOUCHES are the collision boxes' alone: at each pose the arm link's meshes (the visuals the MJCF
    copies, each taken as its convex hull, which holds it) stay ARM_SWEEP_CLEAR or more from every geom of the other
    body, where its box touches."""
    poses = _contact_poses()
    for (pose, arm_deg), pairs in BOX_ONLY_TOUCHES.items():
        data = _pose(mjcf, {n: poses[pose] for n in LEG_NAMES}, None if arm_deg is None else np.radians(arm_deg))
        for a, b in pairs:
            arm_body, other = (b, a) if b.startswith("arm_") else (a, b)
            on = lambda name: [g for g in range(mjcf.ngeom) if mjcf.geom_bodyid[g] == mjcf.body(name).id]
            meshes = [g for g in on(arm_body) if mjcf.geom_type[g] == mujoco.mjtGeom.mjGEOM_MESH]
            assert meshes, arm_body
            gap = min(mujoco.mj_geomDistance(mjcf, data, g, h, 0.1, None) for g in meshes for h in on(other))
            assert gap * 1000 >= P.ARM_SWEEP_CLEAR, (pose, arm_body, other, gap * 1000)


def test_arm_contacts_are_seen(mjcf):
    """The MJCF collides the arm with itself, the legs and the body as the sim does (only the neighbouring links and
    the base-shoulder pair are left out): cad.arm's folded pose puts the wrist in the shoulder servo, and the arm swung
    left and down puts its wrist on the LF knee, the legs at the walk stance."""
    walk = STANCES["walk"].sim_angles_deg()
    assert ("arm_shoulder", "arm_wrist") in urdf.self_contacts(mjcf, walk, FOLDED_DEG)
    reach = urdf.self_contacts(mjcf, walk, REACH_LF_KNEE_DEG)
    assert ("LF_femur", "arm_wrist") in reach
    assert all(other.startswith("LF_") for other, _ in reach)


def test_urdf_points_mujoco_at_the_mjcf(urdf_path):
    """The URDF's header says to load the MJCF in MuJoCo (a URDF can't exclude a contact)."""
    head = urdf_path.read_text(encoding="utf-8").split("<robot", 1)[0]
    assert "<!--" in head and "hexapod_cad.xml" in head and "exclude" in head


def _triangulations(shapes) -> list[int]:
    """The triangle count of the triangulation each face of the shapes carries (0: none)."""
    out = []
    for s in shapes:
        for f in s.faces():
            t = BRep_Tool.Triangulation_s(f.wrapped, TopLoc_Location())
            out.append(0 if t is None else t.NbTriangles())
    return out


def test_meshing_leaves_the_cad_untouched(tmp_path):
    """Meshing stores a triangulation on the shape it meshes, and the build caches' solids are shared (one STS3215 at
    six hips): write_urdf meshes copies, so the cached solids' faces carry what they carried before."""
    shapes = ([s for items in leg.link_solids().values() for _, s in items]
              + [s for _, s, _ in body.body_solids()] + [p.solid for p in assembly.arm_base_parts()])
    before = _triangulations(shapes)
    write_urdf(tmp_path)
    assert _triangulations(shapes) == before


# --- run_all ---

def test_urdf_row_in_run_all(monkeypatch, tmp_path):
    """run_all reports (not hard) that the URDF and the MJCF it writes into cad/urdf compile in MuJoCo with the 25
    joints, no actuators and the CAD's mass with the arm, the MJCF free of self-contact at qpos 0 and the stances with
    the arm's joints at 0 and stowed, with each of its own meshes' triangle count."""
    monkeypatch.setattr(urdf, "URDF_DIR", tmp_path)
    assert checks.urdf_checks in checks.CHECKS
    (row,) = checks.urdf_checks()
    assert row.name == "URDF compiles in MuJoCo" and row.ok and not row.hard
    assert "25 joints, 0 actuators" in row.value and "no self-contact" in row.value
    assert "walk, low, tall, the arm at 0 and stowed" in row.value
    assert f"{_want_mass() * 1000:.1f} g" in row.value
    assert f"in {len(urdf.base_collision_pieces())} pieces" in row.value
    assert (tmp_path / "hexapod.urdf").exists() and (tmp_path / "hexapod_cad.xml").exists()


def test_wrist_cam_frame(urdf_path):
    """The camera's frame (spec C7, ruling R3): a fixed joint wrist_cam from the gripper to the link wrist_cam, at
    so101.wrist_cam()'s place and turn, and the link with no <inertial> (the camera's mass is in the gripper link)."""
    root = ET.parse(urdf_path).getroot()
    (joint,) = [j for j in root.findall("joint") if j.get("name") == urdf.WRIST_CAM]
    body, pos, quat = so101.wrist_cam()
    assert urdf.WRIST_CAM == "wrist_cam"
    assert joint.get("type") == "fixed"
    assert joint.find("parent").get("link") == urdf.arm_body(body) == "arm_gripper"
    assert joint.find("child").get("link") == urdf.WRIST_CAM
    origin = joint.find("origin")
    assert np.array(origin.get("xyz").split(), float) == pytest.approx(pos, abs=1e-9)
    assert np.array(origin.get("rpy").split(), float) == pytest.approx(urdf.quat_rpy(quat), abs=1e-9)
    (link,) = [l for l in root.findall("link") if l.get("name") == urdf.WRIST_CAM]
    assert link.find("inertial") is None

