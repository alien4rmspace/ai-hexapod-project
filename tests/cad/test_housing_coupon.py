"""The turntable housing's fit test (cad.housing_coupon): the housing's own upper seat, cut off as a ring, so a 6808 can
be tried in it before the housing is printed."""
import math

import pytest
from build123d import Align, Cylinder, Location

from cad import housing_coupon
from cad import params as P
from cad.part import overhangs
from cad.parts import arm_pan_housing


def _zcyl(r, z0, z1):
    return Cylinder(r, z1 - z0, align=(Align.CENTER, Align.CENTER, Align.MIN)).moved(Location((0, 0, z0)))


def test_coupon_is_the_housings_own_upper_seat():
    """Laid back over the housing at its upper seat, the coupon has no material the housing lacks, and from the seat's
    ledge up it is the housing: the same bore, wall and height. Change the housing's seat and the coupon follows."""
    coupon, housing = housing_coupon.build(), arm_pan_housing.build()
    seat = housing.datums["seat_upper"].position.Z
    placed = coupon.solid.moved(Location((0, 0, seat - coupon.datums["seat"].position.Z)))
    assert (placed - housing.solid).volume == pytest.approx(0.0, abs=1e-3)
    above = _zcyl(100.0, seat, seat + 50.0)
    assert (housing.solid & above).volume == pytest.approx((placed & above).volume, rel=1e-9)
    w = P.BEARING_6808[2]
    bore, r_out = (P.BEARING_6808[1] + P.FIT_PRESS) / 2, (P.BEARING_6808[1] + P.FIT_PRESS) / 2 + P.TT_HOUSING_WALL
    assert (placed & above).volume == pytest.approx(math.pi * (r_out ** 2 - bore ** 2) * w, rel=1e-6)


def test_coupon_prints_like_the_housing():
    """The housing's material, print class and way up, flat on the bed, with no supports."""
    coupon, housing = housing_coupon.build(), arm_pan_housing.build()
    assert (coupon.material, coupon.print_class) == (housing.material, housing.print_class) == ("ASA", "link")
    assert len(coupon.solid.solids()) == 1 and not overhangs(coupon)
    bb = coupon.solid.moved(coupon.print_location).bounding_box()
    assert (bb.min.X, bb.min.Y, bb.min.Z) == pytest.approx((0, 0, 0), abs=1e-6)
    assert bb.size.Z == pytest.approx(P.MIN_WALL + P.BEARING_6808[2])


def test_the_bearing_pushes_back_out():
    """The slots through the floor open under the outer race alone, so a flat tool can push the bearing back out without
    loading its balls: each reaches the seat's bore, and the floor between them still carries the race."""
    coupon = housing_coupon.build()
    seat = coupon.datums["seat"].position.Z
    r_race = (P.BEARING_6808_RING_D + P.BEARING_6808[1]) / 4 + 0.5          # on the outer race's face
    under = [coupon.solid.is_inside((r_race * math.cos(a), r_race * math.sin(a), seat / 2))
             for a in (math.radians(k) for k in range(360))]
    slots = sum(1 for i in range(360) if under[i - 1] and not under[i])
    assert slots == housing_coupon.SLOTS >= 2
    assert sum(under) / 360 > 0.7


def test_step_is_written(tmp_path):
    path = housing_coupon.write_step(tmp_path)
    assert path == tmp_path / "turntable_housing_fit_test.step" and path.stat().st_size > 0
