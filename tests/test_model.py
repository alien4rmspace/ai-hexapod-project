import mujoco
import numpy as np
import pytest

from hexapod.config import JOINT_NAMES, LEG_NAMES, RobotConfig, leg_mounts
from hexapod.kinematics import leg_ik, leg_to_body
from hexapod.model_builder import load_model


def _id(m, obj, name):
    return mujoco.mj_name2id(m, obj, name)


def test_model_compiles_with_named_parts():
    m = load_model()
    assert m.nu == 18 + 6  # the legs' first, then the arm's (test_arm_model)
    for i, leg in enumerate(LEG_NAMES):
        for j, joint in enumerate(JOINT_NAMES):
            assert _id(m, mujoco.mjtObj.mjOBJ_ACTUATOR, f"{leg}_{joint}") == 3 * i + j
            jid = _id(m, mujoco.mjtObj.mjOBJ_JOINT, f"{leg}_{joint}")
            assert m.jnt_qposadr[jid] == 7 + 3 * i + j


def test_total_mass_matches_config():
    assert load_model(RobotConfig(mass_props=None, arm=False)).body_mass.sum() == pytest.approx(4.2, abs=1e-6)


def test_default_model_mass_matches_config():
    assert load_model().body_mass.sum() == pytest.approx(RobotConfig().mass_with_payload())


def test_servo_limits_in_model():
    m = load_model()
    femur = _id(m, mujoco.mjtObj.mjOBJ_ACTUATOR, "LF_femur")
    tibia = _id(m, mujoco.mjtObj.mjOBJ_ACTUATOR, "LF_tibia")
    assert m.actuator_forcerange[femur] == pytest.approx([-4.90, 4.90])
    assert m.actuator_forcerange[tibia] == pytest.approx([-2.94, 2.94])
    assert m.dof_damping[m.jnt_dofadr[m.actuator_trnid[femur, 0]]] == pytest.approx(4.90 / 7.87)


def test_sensors_present():
    m = load_model()
    for name in ("imu_quat", "imu_gyro", "imu_acc", "LF_femur_pos", "RR_tibia_vel", "LM_coxa_load"):
        assert _id(m, mujoco.mjtObj.mjOBJ_SENSOR, name) >= 0


@pytest.mark.parametrize(
    "cfg",
    [
        RobotConfig(),
        RobotConfig(corner_angle_deg=40, coxa_length=0.1, femur_length=0.13, tibia_length=0.16),
    ],
)
def test_model_fk_matches_ik(cfg):
    m = load_model(cfg)
    d = mujoco.MjData(m)
    d.qpos[:7] = [0, 0, 0, 1, 0, 0, 0]
    rng = np.random.default_rng(1)
    targets = []
    for i, mount in enumerate(leg_mounts(cfg)):
        target_leg = np.array([rng.uniform(0.15, 0.24), rng.uniform(-0.05, 0.05), rng.uniform(-0.15, -0.08)])
        angles, ok = leg_ik(target_leg, cfg)
        assert ok
        d.qpos[7 + 3 * i: 10 + 3 * i] = angles
        targets.append(leg_to_body(target_leg, mount))
    mujoco.mj_kinematics(m, d)
    for leg, expected in zip(LEG_NAMES, targets):
        assert d.site(f"{leg}_foot").xpos == pytest.approx(expected, abs=1e-6)


def test_stand_keyframe_feet_on_ground():
    m = load_model()
    d = mujoco.MjData(m)
    mujoco.mj_resetDataKeyframe(m, d, _id(m, mujoco.mjtObj.mjOBJ_KEY, "stand"))
    mujoco.mj_kinematics(m, d)
    for leg in LEG_NAMES:
        assert d.site(f"{leg}_foot").xpos[2] == pytest.approx(0.012 + 0.005, abs=1e-6)


def test_unknown_terrain_rejected():
    with pytest.raises(ValueError):
        load_model(terrain="lava")


def test_bumpy_terrain():
    m = load_model(terrain="bumpy")
    assert m.nhfield == 1 and m.hfield_data.max() == pytest.approx(1.0)


def test_servo_has_derivative_damping():
    m = load_model()
    kv = -m.actuator_biasprm[:, 2]
    assert np.all(kv > 0.3) and np.all(kv < 3.0)


def test_no_payload_block_by_default():
    m = load_model()
    assert _id(m, mujoco.mjtObj.mjOBJ_GEOM, "payload") == -1


def test_payload_adds_mass():
    m = load_model(RobotConfig(mass_props=None, payload_mass=0.8, arm=False))
    assert m.body_mass.sum() == pytest.approx(5.0, abs=1e-6)


def test_payload_position_uses_right_positive_sideways():
    m = load_model(RobotConfig(payload_mass=0.5, payload_pos=(0.05, 0.02, 0.06)))
    g = _id(m, mujoco.mjtObj.mjOBJ_GEOM, "payload")
    assert m.geom_pos[g] == pytest.approx([0.05, -0.02, 0.06])
    body = m.geom_bodyid[g]  # jointless child body of the torso
    assert body == _id(m, mujoco.mjtObj.mjOBJ_BODY, "payload")
    assert m.body_parentid[body] == _id(m, mujoco.mjtObj.mjOBJ_BODY, "torso")
    assert m.body_jntnum[body] == 0


def test_payload_sits_on_top_of_body_by_default():
    """CAD mode (the committed mass file): the block rests on the top of the torso box the model draws, so it is
    outside it and seen; estimate mode keeps resting on the body_thickness slab."""
    cfg = RobotConfig(payload_mass=0.5)
    if cfg.mass_props is None:
        pytest.skip("no cad/out/mass_properties.json: CAD mode is off")
    m = load_model(cfg)
    g = _id(m, mujoco.mjtObj.mjOBJ_GEOM, "payload")
    torso = _id(m, mujoco.mjtObj.mjOBJ_GEOM, "torso")
    half_height = m.geom_size[g][2]
    top = m.geom_pos[torso][2] + m.geom_size[torso][2]
    assert m.geom_pos[g] == pytest.approx([0, 0, top + half_height])
    assert m.geom_pos[g][2] - half_height == pytest.approx(top)          # its underside on the box's top


def test_payload_sits_on_the_slab_in_estimate_mode():
    cfg = RobotConfig(mass_props=None, payload_mass=0.5)
    m = load_model(cfg)
    g = _id(m, mujoco.mjtObj.mjOBJ_GEOM, "payload")
    half_height = m.geom_size[g][2]
    assert m.geom_pos[g] == pytest.approx([0, 0, cfg.body_thickness / 2 + half_height])


@pytest.mark.parametrize("shape, radius, half_length", [("can", 0.033, 0.061), ("bottle", 0.0325, 0.1025)])
def test_cylinder_items_lie_on_the_ground(shape, radius, half_length):
    """The carry's lying items (the can, Ø66 x 122 mm, and the bottle, Ø65 x 205): a cylinder of 150 g, its axis along
    the world's x, its side on the ground at spawn (the `stand` keyframe) and still there after 0.5 s."""
    m = load_model(RobotConfig(arm_item=(0.3, 0.1), arm_item_shape=shape))
    d = mujoco.MjData(m)
    mujoco.mj_resetDataKeyframe(m, d, _id(m, mujoco.mjtObj.mjOBJ_KEY, "stand"))
    mujoco.mj_forward(m, d)
    geom = m.geom("item")
    assert geom.type == mujoco.mjtGeom.mjGEOM_CYLINDER
    assert geom.size[:2] == pytest.approx([radius, half_length])
    assert m.body("item").mass[0] == pytest.approx(0.150)
    assert np.abs(d.geom("item").xmat.reshape(3, 3)[:, 2]) == pytest.approx([1, 0, 0])   # a cylinder's axis is its z
    assert d.geom("item").xpos == pytest.approx([0.3, 0.1, radius])
    for _ in range(250):
        mujoco.mj_step(m, d)
    assert d.geom("item").xpos == pytest.approx([0.3, 0.1, radius], abs=1e-3)


def test_item_shape_is_a_box_by_default():
    assert RobotConfig().arm_item_shape == "box"
    m = load_model(RobotConfig(arm_item=(0.3, 0.0)))
    assert m.geom("item").type == mujoco.mjtGeom.mjGEOM_BOX


def test_unknown_item_shape_rejected():
    with pytest.raises(ValueError, match="ball"):
        RobotConfig(arm_item=(0.3, 0.0), arm_item_shape="ball")
