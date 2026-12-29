import math
import pytest
from cad import params as P
from cad.stances import STANCES, solve

@pytest.mark.parametrize("name,femur,knee", [
    ("walk", 48.53, 43.07), ("low", 55.78, 39.30), ("tall", 42.36, 45.42)])
def test_stance_angles(name, femur, knee):
    s = STANCES[name]
    assert (s.femur_deg, s.knee_deg) == pytest.approx((femur, knee), abs=0.05)
    assert s.sim_tibia_deg == pytest.approx(knee - 90, abs=0.05)

@pytest.mark.parametrize("name,femur,knee", [("walk", 48.5, 43), ("low", 56, 39.5), ("tall", 42.5, 45.5)])
def test_stances_agree_with_brief_angles(name, femur, knee):
    s = STANCES[name]
    assert abs(s.femur_deg - femur) < 0.75 and abs(s.knee_deg - knee) < 0.75

def test_unreachable_stance_raises():
    with pytest.raises(ValueError):
        solve(400.0, 120.0)

def test_body_floor_and_layout():
    assert P.BODY_FLOOR == -20.0
    assert (P.BODY_WIDTH, P.BODY_LENGTH, P.CORNER_SPLAY) == (180.0, 180.0, 60.0)
    assert (P.COXA_LEN, P.FEMUR_LEN, P.TIBIA_LEN) == (80.0, 120.0, 210.0)

def test_tibia_210_retunes():
    assert (P.WALK_REACH, P.WALK_HEIGHT) == (85.0, 120.0)
    assert (P.LOW_REACH, P.LOW_HEIGHT) == (85.0, 110.0)
    assert (P.TALL_REACH, P.TALL_HEIGHT) == (81.0, 129.0)
    assert P.KNEE_RANGE_DEG == (26.0, 160.0)
    assert P.KNEE_MIN_AT_FEMUR_MIN == 36.5
    assert P.LATERAL_DEFLECTION_TARGET == 2.6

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
    for name in ("PITCH_HUB_D", "PITCH_ARM_T", "ARM_PAD_RIB_Y", "BODY_FRONT_TAB_Y",
                 "BODY_WALL_BOSS_H", "DECK_NUT_BOSS_T", "BATT_RAIL_TRAVEL", "BUS_CABLE_W"):
        assert same[name] == getattr(P, name), name
    v = _params_with(M3_CLEAR=3.6, M3_NUT_DEPTH=3.2, BATT_REAR_LIMIT_X=-126.0, MIN_WALL=3.5)
    nose = next(w for w in v["BODY_WALLS"] if w[0] == "W2" and w[2] - w[1] > w[4] - w[3])     # W2's nose side
    assert v["ARM_PAD_RIB_Y"] == (nose[3] + nose[4]) / 2 == 38.0      # the pad's ribs are W2's nose sides
    assert v["BODY_FRONT_TAB_Y"] == nose[4] == 39.5                   # the tab's edge, flush with their outer faces
    assert v["DECK_NUT_BOSS_T"] == v["BODY_WALL_BOSS_H"] == (v["PITCH_ARM_T"] - 3.2) / 2 + 3.2 + v["M3_NUT_WALL"]
    for gone in ("BODY_SPACERS", "BODY_SPACER_BOSS", "BODY_SPACER_T", "BODY_SPACER_PITCH", "BODY_TOP_SPACER_T",
                 "DECK_NUT_BOSS", "ARM_PAD_RIB_GAP"):
        assert gone not in v, gone
    assert v["PITCH_HUB_D"] == math.ceil(14 + 3.6 + 7.0) == 25.0
    assert v["PITCH_ARM_T"] == math.ceil(3.2 + 4.0) == 8.0
    assert v["BATT_RAIL_TRAVEL"] == math.floor(-52 - 35 - 1 + 126.0) == 38.0
    assert v["BATT_X_MIN"] == v["BATT_X_MAX"] - 38.0


def test_asa_constants_and_the_body_material():
    assert (P.ASA_DENSITY, P.ASA_E, P.ASA_STRENGTH_MPA, P.ASA_NU) == (1.13, 1965.0, 30.0, 0.35)
    assert P.BODY_MATERIAL == "ASA"
    assert P.MATERIAL_E["ASA"] == P.ASA_E and P.MATERIAL_NU["ASA"] == P.ASA_NU
    assert P.MATERIAL_STRENGTH_MPA["ASA"] == P.ASA_STRENGTH_MPA
    assert (P.ASA_E_XY, P.ASA_STRENGTH_ALONG_MPA) == (2379.0, 43.0)          # the same sheet's X-Y figures
    assert P.ASA_G == pytest.approx(P.ASA_E / (2 * (1 + P.ASA_NU)))
    assert P.ARM_MATERIAL == "ASA"                         # the user's "Switch to ASA", 2026-12-28
    assert P.ARM_LAYER_MPA == P.ASA_STRENGTH_MPA / 2 == 15.0     # halved for margin, as the camera bracket's root
    assert P.MATERIAL_E["PETG"] == P.PETG_E == 1800.0       # the body's baselines stay on PETG
    assert P.LEG_MATERIAL == "ASA"                         # the user's "Merge and switch", 2026-12-28
    assert (P.LEG_E, P.LEG_G) == (P.ASA_E, P.ASA_G)        # the lower modulus, Z's: one E for every direction
    assert P.LEG_LAYER_MPA == P.ARM_LAYER_MPA == 15.0 and P.LEG_ALONG_MPA == P.ASA_STRENGTH_ALONG_MPA
