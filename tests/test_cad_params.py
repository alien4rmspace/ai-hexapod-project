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


def _params_with(**inputs):
    """cad/params.py run afresh with some top-level inputs replaced (their whole first line): the derived values
    computed from them follow (Important 7)."""
    import re
    from pathlib import Path
    src = (Path(__file__).resolve().parents[1] / "cad" / "params.py").read_text(encoding="utf-8")
    for name, value in inputs.items():
        src, n = re.subn(rf"^{name} = [^#\n]*", f"{name} = {value!r}  ", src, count=1, flags=re.M)
        assert n == 1, name
    ns: dict = {"__name__": "params_variant"}
    exec(compile(src, "params_variant", "exec"), ns)
    return ns


def test_derived_values_follow_their_inputs():
    same = _params_with()
    for name in ("PITCH_HUB_D", "PITCH_ARM_T", "DECK_POST_D", "ARM_PAD_HALF", "ARM_PAD_RIB_Y", "BODY_FRONT_TAB_Y",
                 "BODY_SPACERS", "BATT_RAIL_TRAVEL", "BUS_CABLE_W"):
        assert same[name] == getattr(P, name), name
    v = _params_with(ARM_MOUNT_PITCH=50.0, M3_CLEAR=3.6, M3_NUT_DEPTH=3.2, BATT_REAR_LIMIT_X=-126.0, MIN_WALL=3.5)
    assert v["ARM_PAD_HALF"] == math.ceil(25 + (5.8 + 4.0) / math.sqrt(3)) == 31.0
    assert v["ARM_PAD_RIB_Y"] == 31.0 + v["ARM_PAD_RIB_GAP"] + v["BODY_SPACER_BOSS"][1] / 2
    assert v["BODY_FRONT_TAB_Y"] == v["ARM_PAD_RIB_Y"] + v["BODY_SPACER_BOSS"][1] / 2 + 3.5
    assert v["BODY_SPACERS"][:2] == ((v["ARM_PAD_X"], v["ARM_PAD_RIB_Y"]), (v["ARM_PAD_X"], -v["ARM_PAD_RIB_Y"]))
    assert v["PITCH_HUB_D"] == math.ceil(14 + 3.6 + 7.0) == 25.0
    assert v["PITCH_ARM_T"] == math.ceil(3.2 + 4.0) == 8.0
    assert v["DECK_POST_D"] == math.ceil(3.6 + 7.0) == 11.0
    assert v["BATT_RAIL_TRAVEL"] == math.floor(-52 - 35 - 1 + 126.0) == 38.0
    assert v["BATT_X_MIN"] == v["BATT_X_MAX"] - 38.0
