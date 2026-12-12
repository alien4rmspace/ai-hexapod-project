"""The pan turntable's stack and layout (spec 5.1, 5.2)."""
import math

import pytest
from build123d import Location

from cad import params as P
from cad import turntable


def test_stack():
    """5.1: the hub's top face is a flange under arm z TT_BRACKET_CUT_Z; the bearings TT_BEARING_GAP apart under the
    hub's lip; the housing's top (the upper seat's) clears the flange by ARM_SWEEP_CLEAR."""
    assert P.TT_HUB_TOP_Z == pytest.approx(82.35)
    assert P.TT_BEARING_Z == pytest.approx((55.35, 72.35))
    assert P.TT_BEARING_Z[1] - (P.TT_BEARING_Z[0] + P.BEARING_6808[2]) == pytest.approx(P.TT_BEARING_GAP)
    assert P.TT_BEARING_Z[1] + P.BEARING_6808[2] <= P.TT_HUB_TOP_Z - P.ARM_SWEEP_CLEAR
    assert 10.0 <= P.TT_BEARING_GAP <= 20.0


def test_servo_hangs_on_the_pan_axis():
    loc = turntable.servo_location()
    o, z = loc.position, loc.z_axis.direction  # the output and +z
    assert (o.X, o.Y, o.Z) == pytest.approx((P.ARM_PAD_X, 0.0, P.TT_SERVO_TOP_Z))
    assert (z.X, z.Y, z.Z) == pytest.approx((0, 0, 1))
    far = (loc * Location((40, 0, 0))).position
    assert far.X < P.ARM_PAD_X and far.Y > 0          # points back, turned toward +y
    assert math.degrees(math.atan2(far.Y, P.ARM_PAD_X - far.X)) == pytest.approx(P.TT_SERVO_YAW_DEG)


def test_servo_top_leaves_its_plugs_off_the_floor():
    lowest = P.TT_SERVO_TOP_Z + P.STS3215_GEOM.cable_exit[2] - P.BUS_PLUG[2] - P.BUS_LEAD_BEND_R - P.BUS_LEAD[1] / 2
    assert lowest >= P.BODY_FLOOR_TOP_Z + P.TT_NOSE_CLEAR - 1e-9
    assert lowest < P.BODY_FLOOR_TOP_Z + P.TT_NOSE_CLEAR + 0.1


def test_servo_footprint_is_the_housing_outline():
    pts = turntable.servo_footprint()
    assert len(pts) == 4
    assert any(x < P.ARM_PAD_X - 20 for x, _ in pts)   # the far end points back


def test_bearing_rings():
    inner, outer = turntable.bearing_rings()
    d, D, w = P.BEARING_6808
    assert inner.volume + outer.volume == pytest.approx(math.pi / 4 * (D**2 - d**2) * w, rel=1e-6)
    assert outer.bounding_box().max.Z == pytest.approx(w)


def test_bearing_locations():
    for loc, z in zip(turntable.bearing_locations(), P.TT_BEARING_Z):
        assert tuple(loc.position) == pytest.approx((P.ARM_PAD_X, 0.0, z))


def test_coupling_room():
    assert turntable.coupling_room() == pytest.approx((39.5, 79.35, 16.0))
