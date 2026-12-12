import dataclasses
import math
import xml.etree.ElementTree as ET

import pytest

from cad import params as P
from cad import so101
from hexapod.config import STS3215, STS3250, GaitParams, RobotConfig, arm_servo, arm_servos, leg_mounts
from hexapod.controller import check_gait_params


def test_servo_assignment():
    cfg = RobotConfig()
    coxa, femur, tibia = cfg.servos()
    assert (coxa.name, femur.name, tibia.name) == ("STS3215", "STS3250", "STS3215")
    assert femur.stall_torque == 4.90 and tibia.stall_torque == 2.94
    assert femur.sustained_fraction == 0.32 and tibia.sustained_fraction == 0.33     # each one's rated load over stall
    assert femur.sustained_fraction * femur.stall_torque == pytest.approx(16 * 0.0980665, rel=0.002)   # 16 kg*cm
    assert tibia.sustained_fraction * tibia.stall_torque == pytest.approx(10 * 0.0980665, rel=0.02)    # 10 kg*cm


def test_servo_rotor_inertia_is_bams_sts3215_fit():
    """The reflected rotor inertia (armature) is Rhoban BAM's fit of the 12 V STS3215 (model m1, 0.02798 kg*m^2), which
    is the SO-101 MJCF's own value too (its sts3215 default class, 0.028)."""
    armature = RobotConfig().servo_armature
    assert armature == pytest.approx(0.0280)
    sts3215 = next(d for d in ET.parse(so101.XML_PATH).iter("default") if d.get("class") == "sts3215")
    assert armature == pytest.approx(float(sts3215.find("joint").get("armature")), rel=0.01)


def test_mass_budget_adds_up():
    cfg = RobotConfig(mass_props=None)
    assert cfg.body_core_mass() + 6 * cfg.leg_mass_each() == pytest.approx(4.2)
    assert cfg.body_core_mass() > 1.0


def test_too_heavy_legs_rejected():
    with pytest.raises(ValueError):
        RobotConfig(total_mass=0.5).body_core_mass()


def test_leg_mounts():
    m = {lm.name: lm for lm in leg_mounts(RobotConfig())}
    assert m["LF"].hip_xy == pytest.approx((0.09, 0.09))
    assert m["RR"].hip_xy == pytest.approx((-0.09, -0.09))
    assert m["LM"].yaw == pytest.approx(math.pi / 2)
    assert m["LF"].yaw == pytest.approx(math.radians(30))
    assert m["LR"].yaw == pytest.approx(math.radians(150))
    assert m["RF"].yaw == pytest.approx(math.radians(-30))


def test_payload_defaults_to_none():
    cfg = RobotConfig(mass_props=None, arm=False)
    assert cfg.payload_mass == 0.0
    assert cfg.mass_with_payload() == pytest.approx(4.2)


def test_payload_adds_to_total():
    assert RobotConfig(mass_props=None, payload_mass=0.8, arm=False).mass_with_payload() == pytest.approx(5.0)


def test_arm_adds_its_base_and_links():
    links = sum(link.inertial.mass for link in so101.links() if link.parent is not None)   # the stock base left out
    estimate = RobotConfig(mass_props=None)
    assert estimate.arm_mass() == pytest.approx(P.ARM_BASE_EST_G / 1000 + links)
    assert estimate.mass_with_payload() == pytest.approx(4.2 + estimate.arm_mass())
    assert RobotConfig(arm=False).arm_mass() == 0.0
    cad = RobotConfig()
    if cad.mass_props is not None and cad.mass_props.arm_base is not None:
        assert cad.arm_mass() == pytest.approx(cad.mass_props.arm_base.mass + links)
        assert cad.mass_with_payload() == pytest.approx(cad.mass_props.total_mass + cad.arm_mass())


def test_arm_defaults():
    cfg = RobotConfig()
    assert cfg.arm and cfg.arm_item is None
    assert [s.name for s in arm_servos()] == ["STS3215", "STS3250", "STS3215", "STS3215", "STS3215", "STS3215"]
    assert cfg.arm_item_mass == pytest.approx(P.ARM_ITEM_MASS_G / 1000)
    with pytest.raises(ValueError):
        RobotConfig(arm_item=(0.3, 0.0), arm_item_mass=0.0)


def test_arm_servo_by_joint_name():
    assert arm_servo("shoulder_lift") is STS3250 and arm_servo("gripper") is STS3215
    for bad in ("arm_shoulder_lift", "femur", ""):
        with pytest.raises(ValueError):
            arm_servo(bad)


def test_negative_payload_rejected():
    with pytest.raises(ValueError):
        RobotConfig(payload_mass=-0.1)


def test_geometry_comes_from_cad_params():
    cfg = RobotConfig()
    assert cfg.body_width == pytest.approx(P.BODY_WIDTH / 1000)
    assert cfg.tibia_length == pytest.approx((P.TIBIA_LEN - P.FOOT_R) / 1000)
    assert cfg.tibia_range_deg == (P.KNEE_RANGE_DEG[0] - 90, P.KNEE_RANGE_DEG[1] - 90)
    assert cfg.femur_servo.mass == pytest.approx(P.STS3250_MASS_G / 1000)


def test_gait_defaults_are_walking_stance():
    gp = GaitParams()
    assert (gp.body_height, gp.stance_reach) == pytest.approx((0.120, 0.165))
    assert (gp.min_body_height, gp.max_body_height) == pytest.approx((0.110, 0.129))


def test_default_gait_fits_joint_limits():
    check_gait_params(RobotConfig(), GaitParams())


def test_default_gait_fits_the_210_tibia():
    cfg, gp = RobotConfig(), GaitParams()
    assert gp.min_body_height == pytest.approx(0.110)
    check_gait_params(cfg, gp)            # raises ValueError if the height keys' range is out of reach


def test_narrow_knee_range_rejected():
    cfg = dataclasses.replace(RobotConfig(), tibia_range_deg=(-30.0, 70.0))  # knee >= 60 deg
    with pytest.raises(ValueError, match="outside the leg's workspace"):
        check_gait_params(cfg, GaitParams())
