import re
import subprocess
import sys
from pathlib import Path

import pytest

ROOT = Path(__file__).resolve().parents[1]


def run_script(*args):
    return subprocess.run([sys.executable, *args], cwd=ROOT, capture_output=True, text=True, timeout=300)


def test_record_and_plot(tmp_path):
    video = tmp_path / "t.mp4"
    res = run_script("record.py", "--seconds", "1", "--out", str(video))
    assert res.returncode == 0, res.stderr
    assert video.exists() and video.stat().st_size > 10_000
    log = video.with_suffix(".csv")
    assert log.exists()
    assert "walked" in res.stdout
    assert "arm on" in res.stdout and "Arm servo load" in res.stdout

    res = run_script("plot_log.py", str(log))
    assert res.returncode == 0, res.stderr
    assert log.with_suffix(".png").exists()


README_COMMANDS = [line.split()[1:] for line in (ROOT / "README.md").read_text(encoding="utf-8").splitlines()
                   if line.startswith(("python view.py", "python record.py"))]


@pytest.mark.parametrize("argv", README_COMMANDS, ids=[" ".join(a) for a in README_COMMANDS])
def test_readme_commands_fit_the_leg(argv):
    """Each `python view.py` / `record.py` example in the README sets gait options the leg can reach at every body
    height the keys allow (R67: the 210 mm tibia's low stance turned away the 4 cm step the wave example used)."""
    import argparse

    from hexapod.cli import add_sim_args
    from hexapod.config import GaitParams, RobotConfig
    from hexapod.controller import check_gait_params

    parser = argparse.ArgumentParser()
    add_sim_args(parser)
    args, _ = parser.parse_known_args(argv[1:])          # the script's own flags (--seconds, --vx, ...) aside
    check_gait_params(RobotConfig(), GaitParams(swing_time=args.swing, step_height=args.step_height,
                                                max_stride=args.stride, body_height=args.height,
                                                stance_reach=args.reach))


def test_view_runs_for_a_moment(tmp_path):
    log = tmp_path / "view.csv"
    res = run_script("view.py", "--duration", "2", "--log", str(log))
    assert res.returncode == 0, res.stderr
    assert len(log.read_text().splitlines()) > 20


def test_plot_moving_average_of_constant_is_constant():
    import numpy as np

    from plot_log import moving_average

    t = np.arange(0, 5, 0.02)
    assert np.allclose(moving_average(np.full(len(t), 17.0), t, 1.0), 17.0)


def test_plot_moving_rms_of_square_wave():
    import numpy as np

    from plot_log import moving_rms

    # Alternating 0 and 20 at 50 Hz: a 1 s window holds 25 of each, so the RMS is sqrt(20² / 2) = 14.14 (the mean is 10).
    t = np.arange(0, 5, 0.02)
    values = 20.0 * (np.arange(len(t)) % 2)
    assert np.allclose(moving_rms(values, t, 1.0)[50:], 14.142, atol=0.01)


def test_bad_flag_gives_message_not_traceback(tmp_path):
    res = run_script("record.py", "--swing", "0", "--seconds", "0.1", "--out", str(tmp_path / "x.mp4"))
    assert res.returncode == 2
    assert "swing time must be positive" in res.stderr and "Traceback" not in res.stderr


def test_record_with_payload_flags(tmp_path):
    res = run_script("record.py", "--seconds", "0.5", "--payload", "0.8", "--payload-pos", "0.05", "0", "0.06",
                     "--out", str(tmp_path / "p.mp4"))
    assert res.returncode == 0, res.stderr
    assert "payload 0.80 kg" in res.stdout


def test_record_without_arm(tmp_path):
    out = tmp_path / "bare.mp4"
    res = run_script("record.py", "--seconds", "0.2", "--no-arm", "--out", str(out))
    assert res.returncode == 0, res.stderr
    assert "arm off" in res.stdout and "Arm servo load" not in res.stdout
    assert "arm_" not in out.with_suffix(".csv").read_text().splitlines()[0]


def test_negative_payload_flag_rejected(tmp_path):
    res = run_script("record.py", "--seconds", "0.1", "--payload", "-1", "--out", str(tmp_path / "n.mp4"))
    assert res.returncode == 2 and "payload" in res.stderr and "Traceback" not in res.stderr


def test_record_pick(tmp_path):
    """--pick X Y (mm): the item on the ground there, the arm picking it, the robot standing still."""
    res = run_script("record.py", "--seconds", "1", "--pick", "300", "0", "--out", str(tmp_path / "pick.mp4"))
    assert res.returncode == 0, res.stderr
    assert "Pick: above" in res.stdout                       # 1 s in: reaching over the item
    assert float(re.search(r"walked (\S+) m", res.stdout).group(1)) < 0.005


@pytest.mark.parametrize("flags,message", [(["--pick", "300", "0", "--no-arm"], "--pick needs the arm"),
                                           (["--pick", "400", "0"], "pick zone")])
def test_bad_pick_gives_message_not_traceback(tmp_path, flags, message):
    res = run_script("record.py", *flags, "--seconds", "0.1", "--out", str(tmp_path / "x.mp4"))
    assert res.returncode == 2
    assert message in res.stderr and "Traceback" not in res.stderr
    assert not (tmp_path / "x.csv").exists()
