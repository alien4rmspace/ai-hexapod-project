import numpy as np
import pytest

from cad import loads, stiffness
from cad import params as P
from hexapod.config import STS3215, STS3250


def _same_set(found, expected, tol=0.15):
    return len(found) == len(expected) and all(any(np.allclose(f, e, atol=tol) for f in found) for e in expected)


def _cross2(a, b):                                  # numpy 2 deprecates np.cross on 2-vectors
    return a[0] * b[1] - a[1] * b[0]


# The 210 mm tibia's (R67). The spec's were the 180 mm one's: walk (19.7, 29.9), (-8.8, 70.1); low, at 100 / 94,
# (13.2, 36.6), (-22.5, 70.2).
@pytest.mark.parametrize("stance, pair", [("walk", [(13.0, 39.3), (-16.1, 80.4)]),
                                          ("low", [(10.3, 44.3), (-21.2, 85.0)])])
def test_stall_forces_match_the_spec(stance, pair):
    assert _same_set(loads.stall_forces(stance), pair + [(-u, -w) for u, w in pair])


@pytest.mark.parametrize("stance", ["walk", "low"])
def test_stall_forces_stall_both_joints(stance):
    lp = loads.leg_plane(stance)
    for f in loads.stall_forces(stance):
        assert abs(_cross2(lp.contact - lp.hip, f)) == pytest.approx(STS3250.stall_torque * 1000)
        assert abs(_cross2(lp.contact - lp.knee, f)) == pytest.approx(STS3215.stall_torque * 1000)


@pytest.mark.parametrize("stance", ["walk", "low"])
def test_leg_plane_matches_the_cad_leg(stance):
    lp = loads.leg_plane(stance)
    assert np.linalg.norm(lp.knee - lp.hip) == pytest.approx(P.FEMUR_LEN)
    assert lp.contact[0] == pytest.approx(stiffness.lever(stance, "femur", 0.0))


@pytest.mark.parametrize("stance, cap", [("walk", 17.8), ("low", 17.8)])   # low 16.3 at 100 mm out (R67: 85 now)
def test_lateral_cap(stance, cap):
    assert loads.lateral_cap(stance) == pytest.approx(cap, abs=0.05)


def test_allowables():
    assert loads.allowable_mpa("LC2", along=True) == pytest.approx(47.0 / 3)
    assert loads.allowable_mpa("LC2", along=False) == pytest.approx(14.0 / 3)
    assert loads.allowable_mpa("LC3", along=True) == pytest.approx(47.0 / 1.5)
    assert loads.allowable_mpa("LC3", along=False) == pytest.approx(14.0 / 1.5)
    with pytest.raises(ValueError):
        loads.allowable_mpa("LC1", along=True)


def test_load_cases():
    cases = loads.load_cases(43.7)
    assert [c.name for c in cases] == (["LC1 walk", "LC1 low", "LC2 walk", "LC2 low"]
                                       + [f"LC3 {s} {k}" for s in ("walk", "low") for k in range(4)])
    by = {c.name: c for c in cases}
    assert by["LC1 walk"].force == (0.0, 43.7) and by["LC1 walk"].lateral == 0.0
    assert by["LC2 low"].force == (0.0, 43.7) and by["LC2 low"].lateral == pytest.approx(16.26)
    assert by["LC3 walk 2"].lateral == pytest.approx(loads.lateral_cap("walk"))
    assert {c.kind for c in cases} == {"LC1", "LC2", "LC3"}
