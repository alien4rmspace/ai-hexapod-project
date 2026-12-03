import math

import numpy as np
import pytest
from build123d import Box, Location, Part, Plane

from cad import torsion
from cad import params as P

PLANE = Plane(origin=(0, 0, 0), x_dir=(0, 1, 0), z_dir=(1, 0, 0))     # square to x through the bar's middle


def _bar(*cuts):
    body = Part(Box(10, 40, 30).wrapped)
    for c in cuts:
        body -= c
    return body


def _j(solid, t=None):
    r = torsion.raster(solid, PLANE, res=0.25)
    return torsion.prandtl(r.mask if t is None else torsion.skin(r, t), r.res)


def test_solid_rectangle_matches_roark():
    a, b = 20.0, 15.0
    k = a * b**3 * (16 / 3 - 3.36 * b / a * (1 - b**4 / (12 * a**4)))
    assert _j(_bar())[0] == pytest.approx(k, rel=0.03)


def test_thin_strip_matches_roark():
    a, b = 20.0, 1.5
    k = a * b**3 * (16 / 3 - 3.36 * b / a * (1 - b**4 / (12 * a**4)))
    assert _j(Part(Box(10, 40, 3).wrapped))[0] == pytest.approx(k, rel=0.02)


def test_closed_tube_matches_bredt():
    j, tau = _j(_bar(Box(12, 34, 24)))
    am = 37 * 27
    assert j == pytest.approx(torsion.bredt_j(am, 2 * (37 + 27) / 3.0), rel=0.05)
    assert tau == pytest.approx(1 / (2 * am * 3.0), rel=0.20)


def test_open_channel_is_soft():
    # loose: the thin-wall formula ignores the corner junctions; test_thin_strip_matches_roark is the thin-section check
    j, _ = _j(_bar(Box(12, 38, 24).moved(Location((0, 2, 0)))))       # web 3 at -y, flanges 3, open at +y
    assert j == pytest.approx((2 * 40 + 24) * 3**3 / 3, rel=0.30)
    assert j < 0.02 * _j(_bar(Box(12, 34, 24)))[0]


def test_skin_of_a_solid_square_is_a_tube():
    bar = Part(Box(10, 20, 20).wrapped)
    j, _ = _j(bar, t=2.1)
    am = (20 - 2.1) ** 2
    assert j == pytest.approx(torsion.bredt_j(am, 4 * (20 - 2.1) / 2.1), rel=0.08)


def test_couple_j():
    i = 6 * 34**3 / 12
    full = 12 * P.PETG_E * 57**2 / (P.PETG_G * 20**2 * (2 / i))
    assert torsion.couple_j(20, 57, i, i) == pytest.approx(full)
    assert torsion.couple_j(20, 57, i, i, cantilever=True) == pytest.approx(full / 4)


def test_lattice_face_t():
    k = math.sin(math.radians(60)) ** 2 * math.cos(math.radians(60))
    assert torsion.lattice_face_t(15.0, 60.0, 19.0) == pytest.approx(P.PETG_E * 15 * k / (P.PETG_G * 19))


def test_empty_sections_are_errors():                                   # Review Focus 5
    with pytest.raises(ValueError):
        torsion.raster(_bar(), PLANE.offset(50))
    with pytest.raises(ValueError):
        torsion.prandtl(np.zeros((10, 10), bool), 0.2)


def test_sliver_section_is_an_error():
    with pytest.raises(ValueError):
        torsion.raster(Part(Box(10, 1, 1).wrapped), PLANE, res=0.25)
