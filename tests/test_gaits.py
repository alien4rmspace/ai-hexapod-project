import numpy as np
import pytest

from hexapod.config import LEG_NAMES, GaitParams, RobotConfig, leg_mounts
from hexapod.gaits import GaitGenerator


def make(gait="tripod"):
    return GaitGenerator(leg_mounts(RobotConfig()), GaitParams(), gait)


@pytest.mark.parametrize("gait,n_stance", [("tripod", 3), ("ripple", 4), ("wave", 5)])
def test_stance_count_constant(gait, n_stance):
    g = make(gait)
    for _ in range(200):
        _, stance = g.update(0.005 + 1e-4, 0.05, 0, 0)  # offset avoids landing exactly on boundaries
        assert stance.sum() == n_stance


def test_tripod_groups():
    g = make("tripod")
    _, stance = g.update(0.01, 0.05, 0, 0)
    assert [LEG_NAMES[i] for i in np.flatnonzero(stance)] == ["LM", "RF", "RR"]


def test_stance_feet_move_backward_when_walking_forward():
    g = make("tripod")
    f0, s0 = g.update(0.01, 0.1, 0, 0)
    f1, s1 = g.update(0.01, 0.1, 0, 0)
    both = s0 & s1
    assert both.any()
    assert np.allclose(f1[both, 0] - f0[both, 0], -0.1 * 0.01)


def test_feet_paths_are_continuous():
    g = make("ripple")
    prev, _ = g.update(0.002, 0.08, 0.02, 0.2)
    for _ in range(2000):
        f, _ = g.update(0.002, 0.08, 0.02, 0.2)
        assert np.abs(f - prev).max() < 0.004
        prev = f


def test_swing_feet_lift():
    g = make("tripod")
    lifts = [g.update(0.01, 0.1, 0, 0)[0][0, 2] for _ in range(100)]
    assert max(lifts) == pytest.approx(0.03, abs=1e-3)


def test_zero_command_feet_stay_down():
    g = make("tripod")
    for _ in range(300):
        f, _ = g.update(0.01, 0, 0, 0)
        assert np.all(f[:, 2] == 0) and np.allclose(f[:, :2], g.neutral_feet())


def test_command_clamped_to_max_stride():
    g = make("tripod")
    vx, vy, wz = g.clamp_command(5.0, 0, 0)
    assert vx * 0.5 * 1.0 == pytest.approx(0.08)
    assert (vy, wz) == (0, 0)


@pytest.mark.parametrize("gait", ["tripod", "ripple", "wave"])
def test_every_gait_swings_a_leg_in_the_swing_time(gait):
    """Each leg's swing lasts GaitParams.swing_time in every gait: the slower gaits stretch their cycle, not shorten
    their swings."""
    g, dt = make(gait), 0.002
    stance = np.array([g.update(dt, 0.03, 0, 0)[1] for _ in range(round(2 * 3.0 / dt))])
    swings = []
    for leg in range(6):
        edges = np.flatnonzero(np.diff(stance[:, leg].astype(int)))   # lift-offs and touch-downs, alternately
        swings += [(b - a) * dt for a, b in zip(edges, edges[1:]) if stance[a, leg] and not stance[a + 1, leg]]
    assert swings and np.allclose(swings, GaitParams().swing_time, atol=2 * dt)


@pytest.mark.parametrize("gait,cycle", [("tripod", 1.0), ("ripple", 1.5), ("wave", 3.0)])
def test_cycle_time_stretches_with_the_duty_factor(gait, cycle):
    assert make(gait).cycle_time == pytest.approx(cycle)        # swing 0.5 s / (1 - duty)


@pytest.mark.parametrize("gait,top", [("tripod", 0.16), ("ripple", 0.08), ("wave", 0.032)])
def test_top_speed_per_gait(gait, top):
    """max_stride 0.08 m over each gait's stance time, duty x cycle: 0.5, 1.0 and 2.5 s."""
    assert make(gait).clamp_command(5.0, 0, 0)[0] == pytest.approx(top)


def test_gait_switch_waits_for_cycle_wrap():
    g = make("tripod")
    g.update(0.3, 0.05, 0, 0)
    g.set_gait("wave")
    assert g.gait == "tripod"
    g.update(0.8, 0.05, 0, 0)
    assert g.gait == "wave"


def test_unknown_gait_rejected():
    with pytest.raises(ValueError):
        make("gallop")
    with pytest.raises(ValueError):
        make().set_gait("gallop")


@pytest.mark.parametrize("gait", ["tripod", "ripple", "wave"])
def test_foot_velocity_continuous_at_touchdown_and_liftoff(gait):
    """Feet must land and lift off at ground speed (no skid) and with no vertical jolt."""
    g = make(gait)
    dt = 0.0005  # fine enough that normal swing acceleration stays well under the jump threshold
    for _ in range(round(1.2 * g.cycle_time / dt)):  # let every leg finish its first (start-up) swing
        g.update(dt, 0.03, 0, 0)
    prev, _ = g.update(dt, 0.03, 0, 0)
    prev_v = None
    for _ in range(round(g.cycle_time / dt)):  # a whole cycle: every leg lifts off and lands once
        f, _ = g.update(dt, 0.03, 0, 0)
        v = (f - prev) / dt
        if prev_v is not None:
            assert np.abs(v - prev_v).max() < 0.03
        prev, prev_v = f, v


@pytest.mark.parametrize("gait", ["tripod", "ripple", "wave"])
def test_feet_touch_down_at_ground_speed_while_command_changes(gait):
    """Just before touchdown a foot must ride the ground exactly, even while speeding up and turning."""
    import math

    g = make(gait)
    dt = 0.002
    history, checked = [], 0
    was_stance = None
    for k in range(4000):
        t = k * dt
        cmd = (0.06 + 0.04 * math.sin(2 * t), 0.02 * math.sin(3 * t), 0.4 * math.sin(1.3 * t))
        feet, stance = g.update(dt, *cmd)
        history.append((feet[:, :2].copy(), g.clamp_command(*cmd)))
        if was_stance is not None and k > 1000:
            for i in np.flatnonzero(stance & ~was_stance):  # touched down this tick
                (p2, _), (p1, (vx, vy, wz)) = history[-3], history[-2]
                c, s = math.cos(-wz * dt), math.sin(-wz * dt)
                expected = np.array([[c, -s], [s, c]]) @ p2[i] - np.array([vx, vy]) * dt
                assert np.linalg.norm(p1[i] - expected) < 1e-9
                checked += 1
        was_stance = stance
    assert checked > 10
