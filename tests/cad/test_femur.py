import math

import pytest
from build123d import Align, Box, Cylinder, Location, Vector

from cad import params as P
from cad import vendor_parts
from cad.fasteners import NutSlot, nut_wall_violations, screw_length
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


# The knee insertion path (R19 (b), R22) is tested with the real tibia in test_tibia.py.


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
    # screw and nut slot on the knee axis; the slot's +z runs toward the head, so tightening
    # pulls the nut onto its far face (head seat = the clamped bearing's inner race, R22)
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
    assert s.lip_in - s.idler_cheek_out == pytest.approx(P.MIN_WALL)
    assert s.idler_cheek_in - s.lip_in == pytest.approx(P.BRG_W)
    r = (P.PITCH_LIP_D / 2 + (P.BRG_OD + P.FIT_PRESS) / 2) / 2           # in the lip ring
    for z in (s.lip_in - 0.2, s.idler_cheek_out + 0.2):
        assert femur.solid.is_inside(_at(loc, 0, r, z))                   # servo +y = femur +z: below the roof
        assert not femur.solid.is_inside(_at(loc, 0, 0, z))               # the lip hole
    assert not femur.solid.is_inside(_at(loc, 0, r, s.lip_in + 0.2))     # the seat


@pytest.mark.parametrize("geom", [P.STS3215_GEOM, P.STS3250_GEOM])
def test_stack_assembly_play_and_nut_slot(geom):
    """R22: slid on, a rider has PITCH_ASSY_CLEAR of axial play, modelled mid-play: its hub face
    stands half of it off the horn face, its idler cheek (bearing flush) half of it off the
    holder's spacer boss; clamped, the bearing's inner race sits on the boss (the axle's head seat).
    R21: the holder arm holds a side-loaded nut slot with M3_NUT_WALL on each face."""
    s = femur_mod.pitch_stack(geom)
    half = P.PITCH_ASSY_CLEAR / 2
    assert P.PITCH_ASSY_CLEAR > 0
    assert s.hub_face - s.horn_face == pytest.approx(half)
    assert s.boss_end == pytest.approx(s.arm_out - P.PITCH_AXIAL_GAP)
    assert s.boss_end - s.idler_cheek_in == pytest.approx(half)
    assert s.axle_head == pytest.approx(s.boss_end - P.BRG_W)
    assert s.nut_slot_in - s.nut_seat == pytest.approx(P.M3_NUT_DEPTH)
    assert s.arm_in - s.nut_slot_in >= P.M3_NUT_WALL and s.nut_seat - s.arm_out >= P.M3_NUT_WALL
    assert P.PITCH_ARM_T >= P.M3_NUT_H + P.FIT_SLIP + 2 * P.M3_NUT_WALL
    tip = s.axle_head + screw_length(s.axle_grip)
    assert s.nut_seat + P.M3_NUT_H + P.M3_PROTRUDE <= tip + 1e-9 < s.back   # through the nut, short of the servo


def test_knee_nut_slot_is_captured_and_reachable(femur):
    """R21: the knee-axle nut sits in a slot captured on both faces; its channel runs out of the arm
    clear of the knee servo, so the nut goes in with the servo fitted and can't be pushed out."""
    nut = femur.nut_pockets[0]
    assert isinstance(nut, NutSlot)
    d, w = P.M3_NUT_DEPTH, P.M3_NUT_WALL
    r = (P.M3_CLEAR / 2 + P.M3_NUT_AF / 2) / 2                           # between bolt hole and flats
    for z in (-w / 2, d + w / 2):                                        # both faces
        for y in (-r, r):
            assert femur.solid.is_inside(_at(nut, 0, y, z))
    assert not femur.solid.is_inside(_at(nut, 0, r, d / 2))              # the slot
    for x in (4.0, 8.0, 12.0, P.FEMUR_HALF_H - 0.5):                     # channel open to the arm's edge
        assert not femur.solid.is_inside(_at(nut, x, 0, d / 2))
    path = Box(3 * P.FEMUR_HALF_H, P.M3_NUT_AF, d, align=(Align.MIN, Align.CENTER, Align.MIN)).moved(nut)
    servo = vendor_parts.load("sts3215").solid.moved(femur.datums["tibia_servo"])
    assert (path & servo).volume < 0.01


def test_knee_lead_groove(femur):
    """R25: the knee bus lead turns off its plug (BUS_PLUG proud, BUS_LEAD_BEND_R) into a groove
    FEMUR_CABLE_GROOVE deep in the arm's servo-side face that runs from the plug window to the
    far-end wall. The lead lies inside its floor, MIN_WALL of arm stays outside it (where the
    tibia's idler cheek passes), and it is open to the housing back (no sliver of pad left).
    R28: through the far-end wall it is a slot open to the +y side, BUS_CABLE_W wide, so the lead
    (plugs crimped on both ends) lays in from the channel."""
    g, s, loc = P.STS3215_GEOM, femur_mod.pitch_stack(P.STS3215_GEOM), femur.datums["tibia_servo"]
    y = lambda z: _at(loc, 0, 0, z).Y                                    # noqa: E731
    floor = s.arm_in - P.FEMUR_CABLE_GROOVE
    lead_out = g.cable_exit[2] - P.BUS_PLUG[2] - P.BUS_LEAD_BEND_R - P.BUS_LEAD[1] / 2
    assert floor < lead_out                                              # the bent lead fits
    assert floor - s.arm_out >= P.MIN_WALL
    assert P.BUS_CABLE_W > P.BUS_PLUG[0]                                 # a plug lays in sideways
    x_window = femur.datums["knee_cable"].X - P.BUS_PLUG_WINDOW[0] / 2
    x_wall = _at(loc, g.body[0] - g.shaft_from_end + P.SERVO_CLEAR + P.FEMUR_END_WALL_T / 2, 0, 0).X
    for x in (x_wall, 90.0, x_window - 0.5):
        assert not femur.solid.is_inside(Vector(x, y(floor + 0.2), 0)), x
        assert not femur.solid.is_inside(Vector(x, y(s.back - 0.5), 0)), x      # open to the housing back
    for x in (90.0, x_window - 0.5):                                     # the arm keeps its skin
        assert femur.solid.is_inside(Vector(x, y(floor - 0.2), 0)), x
        assert femur.solid.is_inside(Vector(x, y(s.arm_out + 0.2), 0)), x
    c = P.BUS_CABLE_W / 2
    for yy in (y(floor - 0.2), y(s.arm_out + 0.2)):                      # the far-end wall's slot, open to +y
        assert not femur.solid.is_inside(Vector(x_wall, yy, 0))
        assert not femur.solid.is_inside(Vector(x_wall, yy, c - 0.2))
        assert femur.solid.is_inside(Vector(x_wall, yy, c + 0.2))
    # print-up side (-z): rises at PRINT_OVERHANG_DEG from the floor by FEMUR_GROOVE_CHAMFER, then flat,
    # so the flat ceiling overhangs no more than PRINT_TEARDROP_MIN_D off the chamfer (to the housing back)
    d, toward = P.FEMUR_GROOVE_CHAMFER, y(floor + 1.0) - y(floor)        # unit step from the floor toward the servo
    for x in (x_wall, 90.0):
        for k in (0.5, d - 0.5):
            assert not femur.solid.is_inside(Vector(x, y(floor) + toward * k, -c - k + 0.2)), (x, k)
            assert femur.solid.is_inside(Vector(x, y(floor) + toward * k, -c - k - 0.2)), (x, k)
        assert not femur.solid.is_inside(Vector(x, y(s.back - 0.5), -c - d + 0.2)), x
        assert femur.solid.is_inside(Vector(x, y(s.back - 0.5), -c - d - 0.2)), x
    assert abs(y(s.back) - (y(floor) + toward * d)) <= P.PRINT_TEARDROP_MIN_D


def test_bus_lead_tie_slots_through_the_top_flange(femur):
    """R28: the knee lead runs along the femur's top face, tied through FEMUR_TIE_SLOT pairs in the
    top flange at FEMUR_TIE_SLOTS (into the channel's bays, clear of the ribs); the web is whole."""
    slot_w, slot_h, off = P.FEMUR_TIE_SLOT
    y_lo, _ = femur_mod._beam_faces()
    ribs = [(x, x + P.MIN_WALL) for x in P.FEMUR_RIBS]
    for x in P.FEMUR_TIE_SLOTS:
        assert P.FEMUR_HIP_BOX_END <= x - slot_w / 2 and all(x + slot_w / 2 <= r0 or x - slot_w / 2 >= r1
                                                            for r0, r1 in ribs)
        for s in (-1, 1):
            for z in (P.FEMUR_HALF_H - 0.2, P.FEMUR_HALF_H - P.MIN_WALL + 0.2):
                assert not femur.solid.is_inside(Vector(x, s * off, z)), (x, s, z)
            assert femur.solid.is_inside(Vector(x + slot_w / 2 + 0.3, s * off, P.FEMUR_HALF_H - 1.0)), (x, s)
            assert femur.solid.is_inside(Vector(x, y_lo + P.MIN_WALL / 2, s * off)), (x, s)   # web whole


def test_knee_cavity_open_below(femur):
    """Nothing spans between the knee plates under the servo (it slides in from +x, the tibia folds there)."""
    for y in (-15.0, 0.0, 10.0):
        for z in (-P.FEMUR_KNEE_UNDER - 1.0, -P.FEMUR_HALF_H + 0.25):
            assert not femur.solid.is_inside(Vector(P.FEMUR_LEN, y, z))
