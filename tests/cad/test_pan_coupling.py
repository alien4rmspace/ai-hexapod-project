"""The pan coupling's calculation and its two-disc sizes (spec 5.5)."""
import pytest

from cad import pan_coupling, turntable
from cad import params as P


def test_limits_are_the_specs():
    assert (P.TT_COUPLING_TWIST_DEG, P.TT_COUPLING_SIDE_N, P.TT_COUPLING_OFFSET, P.TT_COUPLING_FLOAT) == (0.25, 20.0, 0.3, 0.5)
    assert P.TT_COUPLING_FLOAT_N == 12.5          # R9: the user's 12.5 N (2026-12-11; was 5, then 10), 1.0 mm discs
                                                  # so the twist holds with the spacer counted
    assert pan_coupling.sustained_nm() == pytest.approx(0.9702)
    assert pan_coupling.stall_nm() == pytest.approx(2.94)


def test_discs_model_by_hand():
    d = pan_coupling.Discs(R=18, b=10, t=1, L=15)                       # l = 18.96 with TT_DISC_BOSS_D 6.5
    r = pan_coupling.discs(d, j_spacer=32000.0)
    # R9: the spacer (ASA) in series, its body 15 - 1 - 2 x 1 - 2.4 = 9.6 long: 970.2 x 9.6 / (727.8 x 32000) rad =
    # 0.0229 deg
    assert pan_coupling.spacer_length(d) == pytest.approx(9.6)
    assert pan_coupling.twist_split(d, 32000.0) == pytest.approx((0.181, 0.0229), abs=0.0005)
    assert r.twist_deg == pytest.approx(0.204, abs=0.0015)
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


def test_asa_discs_would_push_too_hard(monkeypatch):
    """Why the discs stay PETG with the rest of the arm in ASA (2026-12-28): their links bend along their layers, where
    ASA's modulus is ASA_E_XY, and at the same sizes they would push harder than both limits allow."""
    monkeypatch.setattr(P, "PETG_E", P.ASA_E_XY)
    lines = pan_coupling.problems(pan_coupling.design())
    assert len(lines) == 2 and "side load" in lines[0] and "float force" in lines[1]


def test_discs_fit_the_room():
    assert pan_coupling.room_problems(pan_coupling.Discs(*P.TT_DISCS)) == []
    old = pan_coupling.room_problems(pan_coupling.Discs(12.75, 11.0, 0.8, 27.0))   # the discs alone's search (R9)
    assert any("pads" in ln for ln in old) and any("bolts' tips" in ln for ln in old)


def test_spacer_twist_is_the_built_ones():
    """R9: the spacer's J is the built spacer's weakest section (cad.torsion's skin, as cad.stiffness measures a link):
    the band through its A' grooves, beside the B bolts' holes. Its body is the built one's."""
    from cad.parts import arm_pan_spacer
    sections = pan_coupling.spacer_sections()
    z0, z1 = arm_pan_spacer.body_span()
    assert len(sections) >= 2 and all(z0 < z < z1 for z, _ in sections)
    floor = arm_pan_spacer._heights()["floor"]
    z_min, j_min = min(sections, key=lambda s: s[1])
    assert z_min > floor and pan_coupling.spacer_j() == j_min
    assert j_min == pytest.approx(32206, rel=0.02)                     # measured (cad.pan_coupling.spacer_j)
    assert max(j for _, j in sections) > 1.3 * j_min                   # under the floor, holes only
    assert pan_coupling.spacer_length(pan_coupling.Discs(*P.TT_DISCS)) == pytest.approx(z1 - z0)
    d = pan_coupling.Discs(*P.TT_DISCS)
    discs_part, spacer_part = pan_coupling.twist_split(d)
    assert pan_coupling.design().twist_deg == pytest.approx(discs_part + spacer_part)
    assert (discs_part, spacer_part) == pytest.approx((0.2190, 0.0276), abs=0.0005)


def test_discs_are_the_searchs():
    """The discs are the search's. Its spacer is 1 mm longer: the ASA one's stiffness (2026-12-28) lets that through the
    twist limit, and the longer spacer wins the tie on the float force. TT_DISCS keeps the 17 mm the parts were drawn
    with, so the change of material moved no part's shape."""
    found = pan_coupling.discs_search()
    assert found[:3] == pytest.approx(P.TT_DISCS[:3]) and (found.L, P.TT_DISCS[3]) == (18.0, 17.0)
    assert pan_coupling.discs(found).float_n == pytest.approx(pan_coupling.design().float_n)


def test_the_other_forms_lose():
    room = turntable.coupling_room()
    # its tongues' contacts plus a wall pass the seat's bore, less the running clearance (24.3 + 3 > 25)
    assert pan_coupling.oldham_min_contact_r() + P.MIN_WALL > P.BEARING_6808[1] / 2 - P.TT_RUN_CLEAR
    assert pan_coupling.jaw_side_n(room.r) > P.TT_COUPLING_SIDE_N
