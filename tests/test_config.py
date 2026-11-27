import dataclasses
import math

import pytest

from cad import params as P
from hexapod.config import GaitParams, RobotConfig, leg_mounts
from hexapod.controller import check_gait_params


def test_servo_assignment():
    cfg = RobotConfig()
    coxa, femur, tibia = cfg.servos()
    assert (coxa.name, femur.name, tibia.name) == ("STS3215", "STS3250", "STS3215")
    assert femur.stall_torque == 4.90 and tibia.stall_torque == 2.94
    assert femur.sustained_fraction == 0.50 and tibia.sustained_fraction == 0.33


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
    cfg = RobotConfig(mass_props=None)
    assert cfg.payload_mass == 0.0
    assert cfg.mass_with_payload() == pytest.approx(4.2)


def test_payload_adds_to_total():
    assert RobotConfig(mass_props=None, payload_mass=0.8).mass_with_payload() == pytest.approx(5.0)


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
    assert (gp.min_body_height, gp.max_body_height) == pytest.approx((0.094, 0.129))


def test_default_gait_fits_joint_limits():
    check_gait_params(RobotConfig(), GaitParams())


def test_narrow_knee_range_rejected():
    cfg = dataclasses.replace(RobotConfig(), tibia_range_deg=(-30.0, 70.0))  # knee >= 60 deg
    with pytest.raises(ValueError, match="outside the leg's workspace"):
        check_gait_params(cfg, GaitParams())
