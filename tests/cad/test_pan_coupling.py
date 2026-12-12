"""The pan coupling's calculation and its two-disc sizes (spec 5.5)."""
import pytest

from cad import pan_coupling, turntable
from cad import params as P


def test_limits_are_the_specs():
    assert (P.TT_COUPLING_TWIST_DEG, P.TT_COUPLING_SIDE_N, P.TT_COUPLING_OFFSET, P.TT_COUPLING_FLOAT) == (0.25, 20.0, 0.3, 0.5)
    assert P.TT_COUPLING_FLOAT_N == 10.0          # was 5.0; the user approved 10 N (2026-12-11)
    assert pan_coupling.sustained_nm() == pytest.approx(0.9702)
    assert pan_coupling.stall_nm() == pytest.approx(2.94)


def test_discs_model_by_hand():
    r = pan_coupling.discs(pan_coupling.Discs(R=18, b=10, t=1, L=15))   # l = 18.96 with TT_DISC_BOSS_D 6.5
    assert r.twist_deg == pytest.approx(0.181, abs=0.002)
    assert r.side_n == pytest.approx(9.1, abs=0.1)
    assert r.float_n == pytest.approx(2.6, abs=0.1)
    assert r.fatigue_mpa == pytest.approx(5.4, abs=0.1)
    assert r.stall_mpa == pytest.approx(17.0, abs=0.2)


def test_problems_name_each_broken_limit():
    bad = pan_coupling.Result(twist_deg=1.0, side_n=99.0, float_n=99.0, stall_mpa=99.0, fatigue_mpa=99.0)
    lines = pan_coupling.problems(bad)
    assert len(lines) == 5
    for word in ("twist", "side", "float", "stall", "fatigue"):
        assert sum(word in ln for ln in lines) >= 1


def test_design_meets_every_limit():
    assert pan_coupling.problems(pan_coupling.design()) == []


def test_coupling_survives_the_stall():                       # Review Focus 1
    r = pan_coupling.design()
    assert r.stall_mpa <= P.PETG_YIELD_MPA
    assert r.fatigue_mpa <= P.PETG_YIELD_MPA / P.FATIGUE_FACTOR


def test_discs_fit_the_room():
    assert pan_coupling.room_problems(pan_coupling.Discs(*P.TT_DISCS)) == []


def test_discs_are_the_searchs():
    assert tuple(pan_coupling.discs_search()) == pytest.approx(P.TT_DISCS)


def test_the_other_forms_lose():
    room = turntable.coupling_room()
    # its tongues' contacts plus a wall pass the seat's bore, less the running clearance (24.3 + 3 > 25)
    assert pan_coupling.oldham_min_contact_r() + P.MIN_WALL > P.BEARING_6808[1] / 2 - P.TT_RUN_CLEAR
    assert pan_coupling.jaw_side_n(room.r) > P.TT_COUPLING_SIDE_N
