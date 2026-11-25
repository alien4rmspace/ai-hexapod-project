import math
import pytest
from cad import params as P
from cad.stances import STANCES, solve

@pytest.mark.parametrize("name,femur,knee", [
    ("walk", 29.37, 53.94), ("low", 45.29, 50.03), ("tall", 23.85, 56.30)])
def test_stance_angles(name, femur, knee):
    s = STANCES[name]
    assert (s.femur_deg, s.knee_deg) == pytest.approx((femur, knee), abs=0.05)
    assert s.sim_tibia_deg == pytest.approx(knee - 90, abs=0.05)

@pytest.mark.parametrize("name,femur,knee", [("walk", 29, 54), ("low", 45, 50), ("tall", 24, 57)])
def test_stances_agree_with_brief_angles(name, femur, knee):
    s = STANCES[name]
    assert abs(s.femur_deg - femur) < 0.75 and abs(s.knee_deg - knee) < 0.75

def test_unreachable_stance_raises():
    with pytest.raises(ValueError):
        solve(400.0, 120.0)

def test_body_floor_and_layout():
    assert P.BODY_FLOOR == -20.0
    assert (P.BODY_WIDTH, P.BODY_LENGTH, P.CORNER_SPLAY) == (180.0, 180.0, 60.0)
    assert (P.COXA_LEN, P.FEMUR_LEN, P.TIBIA_LEN) == (80.0, 120.0, 180.0)

def test_params_import_is_light():
    import subprocess, sys
    from pathlib import Path
    code = "import sys; import cad.params; assert 'build123d' not in sys.modules and 'numpy' not in sys.modules"
    repo = Path(__file__).resolve().parents[1]
    assert subprocess.run([sys.executable, "-c", code], cwd=repo).returncode == 0
