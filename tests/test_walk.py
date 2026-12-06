import math

import numpy as np
import pytest

from hexapod.config import GaitParams, RobotConfig
from hexapod.sim import Simulation


def run(sim, seconds):
    for _ in range(round(seconds / sim.cfg.control_dt)):
        sim.step()


def test_stands_still():
    sim = Simulation()
    run(sim, 2.0)
    assert sim.base_position()[2] == pytest.approx(0.12, abs=0.015)
    assert sim.monitor.over_limit() == []


@pytest.mark.parametrize("gait,vx", [("tripod", 0.10), ("ripple", 0.07), ("wave", 0.05)])
def test_walks_forward(gait, vx):
    sim = Simulation(gait=gait)
    sim.controller.set_command(vx, 0, 0)
    run(sim, 6.0)
    x, y, z = sim.base_position()
    roll, pitch, yaw = sim.base_rpy()
    assert x > 0.6 * vx * 6
    assert abs(y) < 0.1 and abs(yaw) < 0.2 and z > 0.07
    assert abs(roll) < math.radians(15) and abs(pitch) < math.radians(15)


def test_strafes_left():
    sim = Simulation()
    sim.controller.set_command(0, 0.08, 0)
    run(sim, 6.0)
    x, y, _ = sim.base_position()
    assert y > 0.6 * 0.08 * 6 and abs(x) < 0.1


def test_turns_in_place():
    sim = Simulation()
    sim.controller.set_command(0, 0, 0.3)
    run(sim, 6.0)
    assert sim.base_rpy()[2] > 1.0
    assert np.linalg.norm(sim.base_position()[:2]) < 0.15


def test_gait_switch_while_walking():
    sim = Simulation()
    sim.controller.set_command(0.06, 0, 0)
    run(sim, 2.0)
    for g in ("ripple", "wave", "tripod"):
        sim.controller.set_gait(g)
        run(sim, 2.0)
        assert sim.controller.gait == g
    roll, pitch, _ = sim.base_rpy()
    assert sim.base_position()[0] > 0.3
    assert abs(roll) < math.radians(15) and abs(pitch) < math.radians(15)


def test_extreme_command_is_safe():
    sim = Simulation()
    sim.controller.set_command(10, 10, 10)
    lo, hi = sim.model.actuator_ctrlrange[:, 0], sim.model.actuator_ctrlrange[:, 1]
    for _ in range(100):
        sim.step()
        assert np.all(np.isfinite(sim.data.ctrl))
        assert np.all(sim.data.ctrl >= lo) and np.all(sim.data.ctrl <= hi)


def test_body_height_clamped():
    sim = Simulation()
    assert sim.controller.set_body_height(1.0) == 0.129
    assert sim.controller.set_body_height(0.0) == 0.110                 # LOW_HEIGHT (R67; 0.094 at 180 mm)
    run(sim, 2.0)
    assert sim.base_position()[2] > 0.06


def test_cad_like_config_stands():
    sim = Simulation(cfg=RobotConfig(corner_angle_deg=40, coxa_length=0.1, femur_length=0.13, tibia_length=0.16))
    run(sim, 2.0)
    assert sim.base_position()[2] == pytest.approx(0.13, abs=0.02)


def test_bumpy_terrain_walks():
    sim = Simulation(terrain="bumpy")
    sim.controller.set_command(0.08, 0, 0)
    run(sim, 6.0)
    assert sim.base_position()[0] > 0.25


def test_sim_logs_rows(tmp_path):
    path = tmp_path / "run.csv"
    sim = Simulation(log_path=path)
    run(sim, 0.2)
    sim.close()
    assert len(path.read_text().splitlines()) == 1 + 10


@pytest.mark.parametrize("gait,vx", [("tripod", 0.10), ("ripple", 0.07), ("wave", 0.05)])
def test_walk_speed_tracks_command(gait, vx):
    sim = Simulation(gait=gait)
    sim.controller.set_command(vx, 0, 0)
    run(sim, 2.0)
    x0, t0 = sim.base_position()[0], sim.time
    run(sim, 4.0)
    speed = (sim.base_position()[0] - x0) / (sim.time - t0)
    # Servo lag and overshoot make real walking speed differ a little from the command;
    # 10 % catches gross problems such as feet skidding at touchdown.
    assert speed == pytest.approx(vx, rel=0.10)


def test_bumpy_terrain_has_ground_beyond_the_patch():
    sim = Simulation(terrain="bumpy")
    sim.controller.set_command(1.0, 0, 0)  # scaled down to the gait's top speed
    run(sim, 25.0)
    x, _, z = sim.base_position()
    assert x > 3.2  # past the edge of the 6 m x 6 m bumpy patch
    assert z > 0.07


@pytest.mark.parametrize("kwargs", [
    dict(cycle_time=0), dict(cycle_time=-1), dict(max_stride=0), dict(max_stride=-0.08),
    dict(step_height=-0.03), dict(body_height=0.25), dict(body_height=0.05),
    dict(stance_reach=0.36),     # the 210 mm tibia reaches 0.33 (R67; 0.32 was past the 180 mm one's 0.29)
])
def test_bad_gait_params_rejected(kwargs):
    with pytest.raises(ValueError):
        Simulation(gait_params=GaitParams(**kwargs))


def test_unreachable_targets_are_counted():
    sim = Simulation()
    sim.controller.params.stance_reach = 0.40  # bypass the start-up check
    run(sim, 1.0)  # long enough for the swinging feet to reach for the new spots
    assert sim.controller.unreachable_steps > 0


def _femur_rms(sim):
    return sim.monitor.pct_rms[:18].reshape(6, 3)[:, 1]  # the legs' servos; the arm's follow


def test_payload_raises_femur_load():
    base = Simulation()
    loaded = Simulation(cfg=RobotConfig(payload_mass=1.0))
    run(base, 2.0)
    run(loaded, 2.0)
    assert _femur_rms(loaded).mean() > 1.15 * _femur_rms(base).mean()


def test_walks_with_payload():
    sim = Simulation(cfg=RobotConfig(payload_mass=1.0))
    sim.controller.set_command(0.1, 0, 0)
    run(sim, 6.0)
    roll, pitch, _ = sim.base_rpy()
    assert sim.base_position()[0] > 0.36
    assert abs(roll) < math.radians(15) and abs(pitch) < math.radians(15)


def test_forward_payload_loads_front_legs_more():
    # On the estimated bare robot (its CoM centred), so the payload's effect alone is measured: the CAD robot's own CoM
    # sits about 10 mm back (cad.mass_report), loading its rear femurs about 20 % more than the front ones, and the
    # arm's sits forward.
    sim = Simulation(cfg=RobotConfig(mass_props=None, payload_mass=1.0, payload_pos=(0.08, 0.0, 0.05), arm=False))
    run(sim, 2.0)
    femur = dict(zip(("LF", "LM", "LR", "RF", "RM", "RR"), _femur_rms(sim)))
    assert femur["LF"] + femur["RF"] > 1.2 * (femur["LR"] + femur["RR"])
