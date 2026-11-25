import numpy as np
import pytest

from hexapod.config import RobotConfig, leg_mounts
from hexapod.kinematics import body_to_leg, leg_fk, leg_ik, leg_to_body


def test_zero_pose_fk():
    cfg = RobotConfig()
    assert leg_fk(np.zeros(3), cfg) == pytest.approx([0.200, 0.0, -0.168])


def test_ik_fk_round_trip():
    cfg = RobotConfig()
    rng = np.random.default_rng(0)
    checked = 0
    for _ in range(200):
        p = np.array([rng.uniform(0.12, 0.28), rng.uniform(-0.08, 0.08), rng.uniform(-0.17, -0.05)])
        angles, ok = leg_ik(p, cfg)
        if ok:
            checked += 1
            assert leg_fk(angles, cfg) == pytest.approx(p, abs=1e-9)
    assert checked > 150


def test_neutral_stance_angles():
    cfg = RobotConfig()
    angles, ok = leg_ik(np.array([0.165, 0.0, -(0.120 - 0.012)]), cfg)
    assert ok
    assert np.degrees(angles) == pytest.approx([0.0, 29.37, -36.06], abs=0.05)


def test_unreachable_is_clamped():
    cfg = RobotConfig()
    angles, ok = leg_ik(np.array([0.6, 0.0, 0.0]), cfg)
    assert not ok and np.all(np.isfinite(angles))
    assert np.linalg.norm(leg_fk(angles, cfg)[[0, 2]] - [0.08, 0]) == pytest.approx(0.288, abs=1e-5)


def test_body_leg_frame_round_trip():
    mount = leg_mounts(RobotConfig())[0]
    p = np.array([0.3, 0.2, -0.1])
    assert leg_to_body(body_to_leg(p, mount), mount) == pytest.approx(p)
