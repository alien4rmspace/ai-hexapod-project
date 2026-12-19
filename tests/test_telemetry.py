import csv

import numpy as np
import pytest

from hexapod.telemetry import CsvLogger, TorqueMonitor, peak_accel_g

G = 9.81    # m/s^2


def test_monitor_flags_sustained_overload():
    mon = TorqueMonitor(["a", "b"], np.array([4.9, 2.94]), np.array([0.5, 0.33]))
    for _ in range(500):
        mon.update(np.array([0.6 * 4.9, 0.2 * 2.94]), 0.01)
    assert mon.over_limit() == ["a"]
    assert mon.pct_rms == pytest.approx([60, 20], abs=0.5)


def test_load_average_is_rms():
    # Alternating 0 and 60 % of stall: the mean is 30 %, the RMS sqrt((0² + 60²) / 2) = 42.4 %.
    mon = TorqueMonitor(["a"], np.array([4.9]), np.array([0.5]))
    for i in range(1000):
        mon.update(np.array([0.6 * 4.9 * (i % 2)]), 0.01)
    assert mon.pct_rms[0] == pytest.approx(42.4, abs=0.5)


def test_sustained_limit_judged_on_rms():
    # Alternating 0 and 80 %: the mean, 40 %, is under the 50 % limit, but the RMS, 56.6 %, heats the motor past it.
    mon = TorqueMonitor(["a"], np.array([4.9]), np.array([0.5]))
    for i in range(1000):
        mon.update(np.array([0.8 * 4.9 * (i % 2)]), 0.01)
    assert mon.over_limit() == ["a"]


def test_negative_torque_counts_as_load():
    mon = TorqueMonitor(["a"], np.array([4.9]), np.array([0.5]))
    for _ in range(500):
        mon.update(np.array([-0.6 * 4.9]), 0.01)
    assert mon.over_limit() == ["a"]


def test_short_spike_not_flagged():
    mon = TorqueMonitor(["a"], np.array([4.9]), np.array([0.5]))
    mon.update(np.array([4.9]), 0.05)
    for _ in range(100):
        mon.update(np.array([0.5]), 0.01)
    assert mon.over_limit() == [] and mon.pct_peak[0] == pytest.approx(100)


def test_report_marks_over_limit():
    names = [f"{leg}_{j}" for leg in ("LF", "LM", "LR", "RF", "RM", "RR") for j in ("coxa", "femur", "tibia")]
    mon = TorqueMonitor(names, np.full(18, 2.94), np.full(18, 0.33))
    torques = np.zeros(18)
    torques[1] = 2.94  # LF femur at stall
    for _ in range(500):
        mon.update(torques, 0.01)
    lf_row = [line for line in mon.report().splitlines() if line.startswith("LF")][0]
    assert "!" in lf_row
    assert "!" not in [line for line in mon.report().splitlines() if line.startswith("RR")][0]


def test_csv_logger_complete_after_exception(tmp_path):
    path = tmp_path / "sub" / "run.csv"
    with pytest.raises(RuntimeError):
        with CsvLogger(path, ["LF_coxa"]) as log:
            log.log(0.0, "tripod", (0, 0, 0), np.zeros(3), np.zeros(3), np.zeros(1), np.zeros(1), np.zeros(1))
            raise RuntimeError
    with open(path, newline="") as fh:
        rows = list(csv.reader(fh))
    assert rows[0][:3] == ["time", "gait", "cmd_vx"]
    assert rows[0][-3:] == ["LF_coxa_q", "LF_coxa_target", "LF_coxa_torque"]
    assert len(rows) == 2


def test_recent_peak_decays_but_overall_peak_holds():
    mon = TorqueMonitor(["a"], np.array([4.9]), np.array([0.5]))
    mon.update(np.array([4.9]), 0.01)
    assert mon.pct_recent_peak[0] == pytest.approx(100)
    for _ in range(500):
        mon.update(np.array([0.49]), 0.01)
    assert mon.pct_peak[0] == pytest.approx(100)
    assert mon.pct_recent_peak[0] < 15


def test_columns_show_recent_peak():
    names = [f"{leg}_{j}" for leg in ("LF", "LM", "LR", "RF", "RM", "RR") for j in ("coxa", "femur", "tibia")]
    mon = TorqueMonitor(names, np.full(18, 4.9), np.full(18, 0.5))
    spike = np.zeros(18)
    spike[1] = 4.9
    mon.update(spike, 0.01)
    labels, values = mon.columns()
    assert labels.splitlines()[1] == "LF"
    assert "100" in values.splitlines()[1]


def test_peak_accel_of_a_still_run_is_1g():
    assert peak_accel_g(np.zeros((1000, 3)), 0.001) == pytest.approx(1.0)


def test_peak_accel_averages_out_a_single_step_spike():
    """A 10 g jolt for one 1 ms step, upward (on top of gravity's 1 g), counts for 10 / 50 of it in the 50 ms window:
    1.2 g, so it adds under 0.5 g."""
    acc = np.zeros((1000, 3))
    acc[500, 2] = 10 * G
    assert 1.0 < peak_accel_g(acc, 0.001) < 1.5
    assert peak_accel_g(acc, 0.001) == pytest.approx(1.2)


def test_peak_accel_keeps_a_sustained_push():
    """1 g upward held for 100 ms, twice the window: 2 g (gravity's 1 g plus it)."""
    acc = np.zeros((1000, 3))
    acc[400:500, 2] = G
    assert peak_accel_g(acc, 0.001) == pytest.approx(2.0)


def test_load_sensor_relates_to_servo_torque():
    from hexapod.sim import Simulation
    from hexapod.telemetry import servo_torques

    sim = Simulation()
    sim.controller.set_command(0.1, 0, 0)
    for _ in range(50):
        sim.step()
    m, d = sim.model, sim.data
    for i in range(m.nu):
        name = m.actuator(i).name
        dof = m.jnt_dofadr[m.actuator_trnid[i, 0]]
        load = d.sensor(f"{name}_load").data[0]
        vel = d.sensor(f"{name}_vel").data[0]
        assert servo_torques(m, d)[i] == pytest.approx(load - m.dof_damping[dof] * vel, abs=1e-9)
