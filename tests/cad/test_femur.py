import math

import pytest
from build123d import Align, Cylinder, Location, Vector

from cad import params as P
from cad import vendor_parts
from cad.fasteners import nut_wall_violations, screw_length
from cad.parts import femur as femur_mod


def _at(loc, x, y, z):
    """A point given in loc's frame, in the femur frame."""
    return (loc * Location((x, y, z))).position


@pytest.fixture(scope="module")
def femur():
    return femur_mod.build()


def test_axes(femur):
    # build123d 0.13's Vector has no to_tuple(); tuple() is the same check
    assert tuple(femur.datums["femur_axis"].position) == pytest.approx((0, 0, 0))
    assert tuple(femur.datums["knee_axis"].position) == pytest.approx((P.FEMUR_LEN, 0, 0))
    assert tuple(femur.datums["femur_axis"].direction) == pytest.approx((0, 1, 0))
    assert tuple(femur.datums["knee_axis"].direction) == pytest.approx((0, 1, 0))


def test_bearing_seat_is_open(femur):
    c = femur.datums["femur_bearing"].position
    assert not femur.solid.is_inside(c)
    assert femur.solid.is_inside(c + Vector(0, 0, P.BRG_OD / 2 + 1.5))


def test_tibia_servo_fits(femur):
    servo = vendor_parts.load("sts3215").solid.moved(femur.datums["tibia_servo"])
    assert (femur.solid & servo).volume < 1.0


def test_prints_flat_in_bed(femur):
    bb = femur.solid.moved(femur.print_location).bounding_box()
    assert bb.min.Z == pytest.approx(0, abs=1e-6)
    assert max(bb.size.X, bb.size.Y, bb.size.Z) <= P.BED[0] - P.BED_MARGIN * 2


def test_nut_walls_and_bom(femur):
    assert nut_wall_violations(femur.solid, femur.nut_pockets) == []
    assert femur.nuts == len(femur.nut_pockets) and femur.screws


# --- joint contract for Tasks 8 and 9 ---

def test_part_registry(femur):
    from cad import parts
    assert parts.PART_COUNTS["femur"] == 6
    assert parts.build_all()["femur"] is femur


@pytest.mark.parametrize("femur_deg", range(-60, 91, 15))
def test_clears_hip_servo_over_range(femur, femur_deg):
    """The STS3250 stays put (coxa frame) while the femur turns about -y."""
    servo = vendor_parts.load("sts3250").solid.moved(femur.datums["femur_servo"])
    turned = femur.solid.moved(Location((0, 0, 0), (0, -femur_deg, 0)))
    assert (turned & servo).volume < 1.0


def test_hip_horn_interface_fits_step(femur):
    """The STS3215 STEP (horn, centre screw) in the STS3250's place: hub and recess clear it."""
    stand_in = vendor_parts.load("sts3215").solid.moved(femur.datums["femur_servo"])
    assert (femur.solid & stand_in).volume < 1.0


def test_horn_screw_holes_on_bolt_circle(femur):
    g, loc = P.STS3250_GEOM, femur.datums["femur_servo"]
    s = femur_mod.pitch_stack(g)
    for k in range(g.horn_bolts):
        a = math.radians(45 + 360 / g.horn_bolts * k)
        r = g.horn_bolt_circle / 2
        hole = lambda rr, z: _at(loc, rr * math.cos(a), rr * math.sin(a), z)
        assert not femur.solid.is_inside(hole(r, g.horn_h + 0.5))            # through the hub
        assert not femur.solid.is_inside(hole(r, s.horn_cheek_out - 0.5))     # counterbore
        assert femur.solid.is_inside(hole(r + 2.5, g.horn_h + 0.5))           # hub material beside it


def test_knee_axle(femur):
    head, nut = femur.datums["knee_axle"], femur.nut_pockets[0]
    # screw and nut pocket on the knee axis; the pocket opens toward the servo and runs back
    # toward the head, so tightening pulls the nut onto the pocket bottom
    assert (head.position.X, head.position.Z) == pytest.approx((P.FEMUR_LEN, 0))
    assert (nut.position.X, nut.position.Z) == pytest.approx((P.FEMUR_LEN, 0))
    assert nut.z_axis.direction.dot(head.z_axis.direction) == pytest.approx(-1)
    along = (nut.position - head.position).dot(head.z_axis.direction)
    grip = along - P.M3_NUT_DEPTH
    assert femur.screws == [screw_length(grip)]
    # the screw, full length, stays clear of the knee servo and passes through femur material
    screw = Cylinder(1.5, femur.screws[0], align=(Align.CENTER, Align.CENTER, Align.MIN)).moved(head)
    servo = vendor_parts.load("sts3215").solid.moved(femur.datums["tibia_servo"])
    assert (screw & servo).volume < 0.01
    assert femur.solid.is_inside(_at(head, 0, 2.5, along - P.M3_NUT_DEPTH - 1.0))


def test_knee_stack_centred_on_leg_plane(femur):
    s, loc = femur_mod.pitch_stack(P.STS3215_GEOM), femur.datums["tibia_servo"]
    horn_out = _at(loc, 0, 0, s.horn_cheek_out).Y
    idler_out = _at(loc, 0, 0, s.idler_cheek_out).Y
    assert horn_out == pytest.approx(-idler_out)
    assert femur.datums["knee_bearing"].position.Y == pytest.approx(_at(loc, 0, 0, s.bearing_centre).Y)
