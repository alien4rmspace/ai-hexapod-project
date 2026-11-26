import math

import pytest
from build123d import Align, Box, Cylinder, Location, Vector

from cad import params as P
from cad import vendor_parts
from cad.fasteners import nut_wall_violations, screw_length
from cad.parts import femur as femur_mod
from tests.cad.paths import path_overlaps, rider_stand_in, servo_without_centre_screw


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
        a = math.radians(g.horn_bolt_angle + 360 / g.horn_bolts * k)
        r = g.horn_bolt_circle / 2
        hole = lambda rr, z: _at(loc, rr * math.cos(a), rr * math.sin(a), z)
        assert not femur.solid.is_inside(hole(r, g.horn_h + 0.5))            # through the hub
        assert not femur.solid.is_inside(hole(r, s.horn_cheek_out - 0.5))     # counterbore
        # hub wall outboard of the hole: MIN_WALL, and the hub ends at hub_d
        wall_r = r + P.HORN_SCREW_CLEAR / 2 + P.MIN_WALL
        assert femur.solid.is_inside(hole(wall_r - 0.2, g.horn_h + 0.5))
        assert not femur.solid.is_inside(hole(s.hub_d / 2 + 0.2, g.horn_h + 0.5))


def test_hub_and_plate_hole_contract():
    """Task 8's plate hole comes from pitch_stack: it clears the hub, which keeps MIN_WALL; the
    rider's centre hole passes the horn's centre-screw head (R19)."""
    for g in (P.STS3215_GEOM, P.STS3250_GEOM):
        s = femur_mod.pitch_stack(g)
        assert s.hub_d >= g.horn_bolt_circle + P.HORN_SCREW_CLEAR + 2 * P.MIN_WALL
        assert s.plate_hole_d == pytest.approx(max(s.hub_d, g.horn_d) + 2 * P.PITCH_HORN_CLEAR)
        assert s.centre_hole_d >= P.HORN_CENTRE_HEAD_D + P.FIT_SLIP


def test_hip_hub_centre_hole_runs_through(femur):
    """R19: the horn's centre screw goes in last, through the femur's hub and horn cheek."""
    g, loc = P.STS3250_GEOM, femur.datums["femur_servo"]
    s = femur_mod.pitch_stack(g)
    for z in (g.horn_h + 0.2, s.horn_cheek_in + 0.5, s.horn_cheek_out - 0.2):
        assert not femur.solid.is_inside(_at(loc, 0, 0, z))
    r = s.centre_hole_d / 2 + 0.4                                   # between the horn screws
    for z in (g.horn_h + 1.0, (s.horn_cheek_in + s.horn_cheek_out) / 2):
        assert femur.solid.is_inside(_at(loc, r, 0, z))


def test_knee_plate_slot_opens_toward_the_tibia(femur):
    """R19: the knee plate's hub hole runs out as a slot toward where the tibia comes from (against
    KNEE_INSERT_DIR); MIN_WALL beside it, and no sliver thinner than that left past it."""
    s, loc = femur_mod.pitch_stack(P.STS3215_GEOM), femur.datums["tibia_servo"]
    y = _at(loc, 0, 0, s.plate_out / 2).Y
    axis, d = Vector(P.FEMUR_LEN, y, 0), Vector(*P.KNEE_INSERT_DIR)
    side = Vector(d.Z, 0, -d.X)                                     # across the slot, in the joint plane
    r_hole, H = s.plate_hole_d / 2, P.FEMUR_HALF_H
    for t in (5.0, r_hole + 1.0, H + 0.5):
        assert not femur.solid.is_inside(axis - d * t)
    for sgn in (-1, 1):
        assert femur.solid.is_inside(axis - d * 5.0 + side * (sgn * (r_hole + P.MIN_WALL - 0.3)))
    t_end = math.sqrt(H ** 2 - (r_hole + P.MIN_WALL) ** 2)          # the round end's prong reaches MIN_WALL
    assert not femur.solid.is_inside(axis - d * (t_end + 1.5) + side * (r_hole + 1.0))


def test_knee_insertion_path_is_clear(femur):
    """R19 (b): a rider built from the pitch stack (the tibia's stand-in), at KNEE_INSERT_DEG, slides
    along KNEE_INSERT_DIR from clear of the femur to seated without touching the femur or the knee
    STS3215 (horn on; its centre screw goes in last)."""
    g, loc = P.STS3215_GEOM, femur.datums["tibia_servo"]
    s = femur_mod.pitch_stack(g)
    sim = P.KNEE_INSERT_DEG - 90.0                                   # sim tibia angle; zero hangs along -z
    hang = (Location((0, 0, 0), (0, -sim, 0)) * Location((0, 0, -1))).position
    u = (loc.inverse() * Location(tuple(hang))).position - loc.inverse().position
    assert abs(u.Z) < 1e-9
    rider = rider_stand_in(s, (u.X, u.Y)).moved(loc)
    servo = servo_without_centre_screw(vendor_parts.load("sts3215").solid, g).moved(loc)
    assert path_overlaps(rider, [femur.solid, servo], P.KNEE_INSERT_DIR) == []


def test_case_screw_counterbores_keep_min_wall(femur):
    g, loc = P.STS3215_GEOM, femur.datums["tibia_servo"]
    s = femur_mod.pitch_stack(g)
    holes = femur_mod.case_screw_holes(g)
    assert len(holes) == 4
    for x, y, z in holes:
        top = z > -g.body[2] / 2
        out, face_out = (1.0, s.plate_out) if top else (-1.0, s.arm_out)
        z_mid = (z + out * P.SERVO_SCREW_GRIP + face_out) / 2       # half-way up the counterbore
        assert not femur.solid.is_inside(_at(loc, x, y, z_mid))
        r = P.SERVO_SCREW_CBORE_D / 2 + P.MIN_WALL - 0.25
        for k in range(8):
            a = math.radians(45 * k)
            assert femur.solid.is_inside(_at(loc, x + r * math.cos(a), y + r * math.sin(a), z_mid))


# --- print pose (R14): on the +z face, no supports ---

def test_prints_on_its_top_face(femur):
    pl = femur.print_location
    down = (pl * Location((0, 0, 1))).position - pl.position
    assert tuple(down) == pytest.approx((0, 0, -1))          # femur +z faces the bed
    posed = femur.solid.moved(pl)
    first_layer = posed & Box(400, 400, 0.2, align=(Align.CENTER, Align.CENTER, Align.MIN))
    assert first_layer.volume / 0.2 > 2000                    # mm^2 on the bed


def test_round_ends_meet_the_bed_at_45(femur):
    """The hip cheeks' and knee box's round ends get fills, so nothing near the bed overhangs."""
    H, L = P.FEMUR_HALF_H, P.FEMUR_LEN
    x, z = 0.3 * H, H - 0.3                                   # outside the r = H disc, inside the fill
    assert math.hypot(x, z) > H
    s, loc = femur_mod.pitch_stack(P.STS3250_GEOM), femur.datums["femur_servo"]
    for z0, z1 in ((s.idler_cheek_out, s.idler_cheek_in), (s.horn_cheek_in, s.horn_cheek_out)):
        y = _at(loc, 0, 0, (z0 + z1) / 2).Y                   # mid-plane of each hip cheek
        assert femur.solid.is_inside(Vector(-x, y, z))
    assert femur.solid.is_inside(Vector(L + x, 0, z))


def test_bearing_seat_teardrop_roof(femur):
    """The seat is open 22.5 deg either side of its roof (print up = femur -z), press fit below."""
    c = femur.datums["femur_bearing"].position
    r = (P.BRG_OD + P.FIT_PRESS) / 2 + 0.2
    a = math.radians(22.5)
    for sx in (-1, 1):
        assert not femur.solid.is_inside(c + Vector(sx * r * math.sin(a), 0, -r * math.cos(a)))
        assert femur.solid.is_inside(c + Vector(sx * r * math.sin(a), 0, r * math.cos(a)))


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


@pytest.mark.parametrize("geom,datum", [(P.STS3250_GEOM, "femur_servo"), (P.STS3215_GEOM, "tibia_servo")])
def test_holders_centred_on_leg_plane(femur, geom, datum):
    """At both pitch joints the holder (bracket at the hip, femur at the knee) straddles y = 0."""
    s, loc = femur_mod.pitch_stack(geom), femur.datums[datum]
    assert _at(loc, 0, 0, s.plate_out).Y == pytest.approx(-_at(loc, 0, 0, s.arm_out).Y)


def test_bearing_datums_follow_the_stack(femur):
    for geom, servo, bearing, axle in ((P.STS3250_GEOM, "femur_servo", "femur_bearing", "femur_axle"),
                                       (P.STS3215_GEOM, "tibia_servo", "knee_bearing", "knee_axle")):
        s, loc = femur_mod.pitch_stack(geom), femur.datums[servo]
        assert tuple(femur.datums[bearing].position) == pytest.approx(tuple(_at(loc, 0, 0, s.bearing_centre)))
        assert tuple(femur.datums[axle].position) == pytest.approx(tuple(_at(loc, 0, 0, s.axle_head)))


def test_idler_cheek_lip_keeps_min_wall(femur):
    """R17: the idler cheek seats the bearing and keeps a MIN_WALL lip outboard of it."""
    s, loc = femur_mod.pitch_stack(P.STS3250_GEOM), femur.datums["femur_servo"]
    assert s.axle_head - s.idler_cheek_out == pytest.approx(P.MIN_WALL)
    r = (P.PITCH_LIP_D / 2 + (P.BRG_OD + P.FIT_PRESS) / 2) / 2           # in the lip ring
    for z in (s.axle_head - 0.2, s.idler_cheek_out + 0.2):
        assert femur.solid.is_inside(_at(loc, 0, r, z))                   # servo +y = femur +z: below the roof
        assert not femur.solid.is_inside(_at(loc, 0, 0, z))               # the lip hole
    assert not femur.solid.is_inside(_at(loc, 0, r, s.axle_head + 0.2))   # the seat


def test_knee_cavity_open_below(femur):
    """Nothing spans between the knee plates under the servo (it slides in from +x, the tibia folds there)."""
    for y in (-15.0, 0.0, 10.0):
        for z in (-P.FEMUR_KNEE_UNDER - 1.0, -P.FEMUR_HALF_H + 0.25):
            assert not femur.solid.is_inside(Vector(P.FEMUR_LEN, y, z))
