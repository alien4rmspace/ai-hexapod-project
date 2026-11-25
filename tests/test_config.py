import math

import pytest

from hexapod.config import RobotConfig, leg_mounts


def test_servo_assignment():
    cfg = RobotConfig()
    coxa, femur, tibia = cfg.servos()
    assert (coxa.name, femur.name, tibia.name) == ("STS3215", "STS3250", "STS3215")
    assert femur.stall_torque == 4.90 and tibia.stall_torque == 2.94
    assert femur.sustained_fraction == 0.50 and tibia.sustained_fraction == 0.33


def test_mass_budget_adds_up():
    cfg = RobotConfig()
    assert cfg.body_core_mass() + 6 * cfg.leg_mass_each() == pytest.approx(4.2)
    assert cfg.body_core_mass() > 1.0


def test_too_heavy_legs_rejected():
    with pytest.raises(ValueError):
        RobotConfig(total_mass=0.5).body_core_mass()


def test_leg_mounts():
    m = {lm.name: lm for lm in leg_mounts(RobotConfig())}
    assert m["LF"].hip_xy == pytest.approx((0.09, 0.075))
    assert m["RR"].hip_xy == pytest.approx((-0.09, -0.075))
    assert m["LM"].yaw == pytest.approx(math.pi / 2)
    assert m["LF"].yaw == pytest.approx(math.radians(30))
    assert m["LR"].yaw == pytest.approx(math.radians(150))
    assert m["RF"].yaw == pytest.approx(math.radians(-30))


def test_payload_defaults_to_none():
    cfg = RobotConfig()
    assert cfg.payload_mass == 0.0
    assert cfg.mass_with_payload() == pytest.approx(4.2)


def test_payload_adds_to_total():
    assert RobotConfig(payload_mass=0.8).mass_with_payload() == pytest.approx(5.0)


def test_negative_payload_rejected():
    with pytest.raises(ValueError):
        RobotConfig(payload_mass=-0.1)
