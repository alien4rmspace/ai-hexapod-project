import math

import pytest
from build123d import Align, Cylinder, Location

from cad import params as P
from cad import vendor_parts

SERVOS = {"sts3215": P.STS3215_GEOM, "sts3250": P.STS3250_GEOM}


def _housing(name, solid):
    """The housing alone: a servo loses what stands above its top inside the horn diameter,
    what hangs below its bottom under the output axis (rear boss and idler horn) and the
    cable connectors below its bottom."""
    g = SERVOS.get(name)
    if g is None:
        return solid
    r, h = g.horn_d / 2 + 0.5, g.body[2]
    top = (Align.CENTER, Align.CENTER, Align.MIN)
    bottom = (Align.CENTER, Align.CENTER, Align.MAX)
    horn = Cylinder(r, 50, align=top)
    rear = Cylinder(r, 50, align=bottom).moved(Location((0, 0, -h)))
    cables = Cylinder(10, 50, align=bottom).moved(Location((g.cable_exit[0], g.cable_exit[1], -h)))
    return solid - horn - rear - cables


def test_missing_step_falls_back_to_box(tmp_path, monkeypatch, request):
    monkeypatch.setattr(vendor_parts, "VENDOR_DIR", tmp_path)
    vendor_parts.load.cache_clear()
    request.addfinalizer(vendor_parts.load.cache_clear)  # don't leave the box cached for later tests
    vp = vendor_parts.load("sts3215")
    assert not vp.from_step and vp.mass_g == 55.0
    s = vp.solid.bounding_box().size
    assert (s.X, s.Y, s.Z) == pytest.approx(P.STS3215_GEOM.body, abs=0.01)


@pytest.mark.parametrize("name", ["sts3215", "sts3250", "d500", "jetson"])
def test_step_matches_datasheet(name):
    vp = vendor_parts.load(name)
    if not vp.from_step:
        pytest.skip(f"{name}: no STEP yet")
    s = _housing(name, vp.solid).bounding_box().size
    assert (s.X, s.Y, s.Z) == pytest.approx(P.VENDOR[name].size, abs=0.5)


def test_servo_frame_convention():
    vp = vendor_parts.load("sts3215")
    far_end = P.STS3215_GEOM.body[0] - P.STS3215_GEOM.shaft_from_end
    assert not vp.solid.is_inside((far_end - 5, 0, 1)) and vp.solid.is_inside((5, 0, -5))
    assert vp.solid.bounding_box().min.X == pytest.approx(-P.STS3215_GEOM.shaft_from_end, abs=0.5)


def test_sts3215_geom_matches_step():
    vp = vendor_parts.load("sts3215")
    if not vp.from_step:
        pytest.skip("sts3215: no STEP yet")
    g, s = P.STS3215_GEOM, vp.solid
    # horn: top face at horn_h, rim at horn_d / 2
    r = g.horn_d / 2
    assert s.is_inside((r - 1, 0, g.horn_h - 0.2)) and not s.is_inside((r - 1, 0, g.horn_h + 0.2))
    assert not s.is_inside((r + 0.5, 0, g.horn_h - 0.2))
    # horn bolt holes on the bolt circle (at 45 deg to x in this STEP), horn material either side
    for k in range(g.horn_bolts):
        a = math.radians(45 + 360 / g.horn_bolts * k)
        for rr, solid in ((g.horn_bolt_circle / 2, False), (g.horn_bolt_circle / 2 + 2, True)):
            assert s.is_inside((rr * math.cos(a), rr * math.sin(a), g.horn_h - 0.5)) is solid
    # case holes: open 0.5 mm into the hole, housing material one hole diameter beside it
    for x, y, z in g.case_holes:
        dz = -0.5 if z > -g.body[2] / 2 else 0.5
        assert not s.is_inside((x, y, z + dz))
        assert s.is_inside((x + g.case_hole_d, y, z + dz))
    # cable exit: mouth of the connector recess in the bottom cover, between the two connectors
    x, y, z = g.cable_exit
    assert not s.is_inside((x, y, z + 0.5)) and not s.is_inside((x, y, z - 0.5))  # recess, open below
    assert s.is_inside((x + 4, y, z + 0.5))                                        # cover on its far-end side
    for py in (-7.6, -5.2, -2.8, 2.8, 5.2, 7.6):                                   # connector pins below it
        assert s.is_inside((x, y + py, z - 1))


def test_vendor_sizes():
    assert P.VENDOR["sts3215"].size == P.STS3215_GEOM.body
    assert P.VENDOR["sts3250"].size == P.STS3250_GEOM.body
    assert P.VENDOR["sts3250"].file == "" and "unverified" in P.VENDOR["sts3250"].source
    assert P.VENDOR["battery"].size == (P.BATT_L, P.BATT_W, P.BATT_H)


def test_unknown_part():
    with pytest.raises(KeyError):
        vendor_parts.load("nope")
