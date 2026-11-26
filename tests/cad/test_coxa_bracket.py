import math

import pytest
from build123d import Align, Box, Cylinder, Location, Vector

from cad import params as P
from cad import vendor_parts
from cad.fasteners import NutSlot, nut_wall_violations, screw_length
from cad.parts import coxa_bracket as bracket_mod
from cad.parts import femur as femur_mod
from tests.cad.paths import housing_and_horn, path_overlaps, servo_without_centre_screw


def _at(loc, x, y, z):
    """A point given in loc's frame, in the coxa frame."""
    return (loc * Location((x, y, z))).position


def _same_frame(a, b):
    assert tuple(a.position) == pytest.approx(tuple(b.position))
    assert tuple(a.x_axis.direction) == pytest.approx(tuple(b.x_axis.direction))
    assert tuple(a.z_axis.direction) == pytest.approx(tuple(b.z_axis.direction))


@pytest.fixture(scope="module")
def bracket():
    return bracket_mod.build()


@pytest.fixture(scope="module")
def femur():
    return femur_mod.build()


def test_axes(bracket):
    yaw, fem = bracket.datums["yaw_axis"], bracket.datums["femur_axis"]
    assert tuple(yaw.position) == pytest.approx((0, 0, 0))
    assert tuple(yaw.direction) == pytest.approx((0, 0, 1))
    assert tuple(fem.position) == pytest.approx((P.COXA_LEN, 0, 0))
    assert tuple(fem.direction) == pytest.approx((0, 1, 0))


def test_femur_servo_is_the_femurs(bracket, femur):
    """The coxa frame puts the femur axis at (COXA_LEN, 0, 0): the STS3250 sits where the femur expects it."""
    _same_frame(bracket.datums["femur_servo"], Location((P.COXA_LEN, 0, 0)) * femur.datums["femur_servo"])
    _same_frame(bracket.datums["femur_axle"], Location((P.COXA_LEN, 0, 0)) * femur.datums["femur_axle"])


def test_femur_servo_fits(bracket):
    servo = vendor_parts.load("sts3250").solid.moved(bracket.datums["femur_servo"])
    assert (bracket.solid & servo).volume < 1.0


def test_femur_servo_fits_step_stand_in(bracket):
    """The STS3215 STEP in the STS3250's place: horn, rear horn, bottom bump and plugs clear the
    plate hole and the back gap; its 0.18 mm longer housing still clears the spine."""
    stand_in = vendor_parts.load("sts3215").solid.moved(bracket.datums["femur_servo"])
    assert (bracket.solid & stand_in).volume < 1.0


def test_prints_flat_in_bed(bracket):
    bb = bracket.solid.moved(bracket.print_location).bounding_box()
    assert bb.min.Z == pytest.approx(0, abs=1e-6)
    assert max(bb.size.X, bb.size.Y, bb.size.Z) <= P.BED[0] - P.BED_MARGIN * 2


def test_nut_walls_and_bom(bracket):
    assert nut_wall_violations(bracket.solid, bracket.nut_pockets) == []
    assert bracket.nuts == len(bracket.nut_pockets) and bracket.screws


def test_part_registry(bracket):
    from cad import parts
    assert parts.PART_COUNTS["coxa_bracket"] == 6
    assert parts.build_all()["coxa_bracket"] is bracket
    assert bracket.material == "PETG" and bracket.print_class == "link"


def test_above_body_floor(bracket):
    assert bracket.solid.bounding_box().min.Z >= P.BODY_FLOOR - 1e-6


@pytest.mark.parametrize("femur_deg", range(-60, 91, 15))
def test_femur_clears_bracket(bracket, femur_deg):
    femur = femur_mod.build().solid.moved(
        Location((P.COXA_LEN, 0, 0)) * Location((0, 0, 0), (0, -femur_deg, 0)))
    servo = vendor_parts.load("sts3250").solid.moved(bracket.datums["femur_servo"])
    assert (femur & bracket.solid).volume < 1.0
    assert (femur & servo).volume < 1.0


def test_inside_clevis_radius_where_the_femur_sweeps(bracket):
    """Between the femur's cheeks the bracket keeps inside PITCH_CLEVIS_R - PITCH_CLEVIS_CLEAR
    over the femur range (the femur's bridge wall starts at PITCH_CLEVIS_R)."""
    r_in = P.PITCH_CLEVIS_R - P.PITCH_CLEVIS_CLEAR
    lo, hi = P.FEMUR_RANGE_DEG
    for deg in range(int(lo), int(hi) + 1, 5):
        a = math.radians(deg)
        for r in (r_in + 0.2, r_in + 4, r_in + 12):
            for y in (-20.0, 0.0, 22.0):
                p = Vector(P.COXA_LEN + r * math.cos(a), y, r * math.sin(a))
                assert not bracket.solid.is_inside(p), (deg, r, y)


# --- yaw joint: the pitch stack on end, idler arm on BODY_FLOOR ---

def test_yaw_stack_puts_idler_arm_on_body_floor(bracket):
    s = femur_mod.pitch_stack(P.STS3215_GEOM)
    assert P.COXA_SERVO_Z + s.idler_cheek_out == pytest.approx(P.BODY_FLOOR)
    assert bracket.solid.bounding_box().min.Z == pytest.approx(P.BODY_FLOOR)
    # the coxa axle's head (Task 11's screw) sits in the idler arm's lip, not below it
    assert bracket.datums["coxa_axle"].position.Z - P.M3_HEAD_H >= P.BODY_FLOOR - 1e-6


def test_coxa_datums_follow_the_stack(bracket):
    g, s = P.STS3215_GEOM, femur_mod.pitch_stack(P.STS3215_GEOM)
    servo = bracket.datums["coxa_servo"]
    assert tuple(servo.position) == pytest.approx((0, 0, P.COXA_SERVO_Z))
    assert tuple(servo.x_axis.direction) == pytest.approx(P.COXA_SERVO_X_DIR)
    assert tuple(servo.z_axis.direction) == pytest.approx(P.COXA_SERVO_Z_DIR)
    _same_frame(bracket.datums["coxa_horn"], servo * Location((0, 0, g.horn_h)))
    _same_frame(bracket.datums["coxa_idler"], servo * Location((0, 0, s.bearing_centre)))
    _same_frame(bracket.datums["coxa_axle"], servo * Location((0, 0, s.axle_head)))


@pytest.mark.parametrize("coxa_deg", range(-45, 46, 15))
def test_coxa_servo_clears_bracket(bracket, coxa_deg):
    """The coxa STS3215 (STEP) is body-fixed; the bracket turns about the yaw axis."""
    servo = vendor_parts.load("sts3215").solid.moved(bracket.datums["coxa_servo"])
    turned = bracket.solid.moved(Location((0, 0, 0), (0, 0, coxa_deg)))
    assert (turned & servo).volume < 1.0


@pytest.mark.parametrize("coxa_deg", [-45, 0, 45])
def test_body_envelope_stays_free(bracket, coxa_deg):
    """Body plates and everything between them may fill r < COXA_SPINE_X - PITCH_AXIAL_GAP from the
    bottom plate's underside to the top plate's top, except the top plate's hole round the hub."""
    s = femur_mod.pitch_stack(P.STS3215_GEOM)
    z0, z1 = P.COXA_SERVO_Z + s.arm_out, P.COXA_SERVO_Z + s.plate_out
    r = P.COXA_SPINE_X - P.PITCH_AXIAL_GAP
    zone = Cylinder(r, z1 - z0, align=(Align.CENTER, Align.CENTER, Align.MIN)).moved(Location((0, 0, z0)))
    hole = Cylinder(s.plate_hole_d / 2, s.plate_out, align=(Align.CENTER, Align.CENTER, Align.MIN))
    zone = zone - hole.moved(Location((0, 0, P.COXA_SERVO_Z)))
    turned = bracket.solid.moved(Location((0, 0, 0), (0, 0, coxa_deg)))
    assert (turned & zone).volume < 0.01


def test_coxa_bearing_seat(bracket):
    """623 seat coaxial with the yaw axis, inner face flush with the arm top, MIN_WALL lip below
    that the axle head sits in."""
    s, servo = femur_mod.pitch_stack(P.STS3215_GEOM), bracket.datums["coxa_servo"]
    c = bracket.datums["coxa_idler"].position
    assert (c.X, c.Y) == pytest.approx((0, 0))
    assert not bracket.solid.is_inside(c)
    assert bracket.solid.is_inside(c + Vector(P.BRG_OD / 2 + 1.5, 0, 0))
    r = (P.PITCH_LIP_D / 2 + (P.BRG_OD + P.FIT_PRESS) / 2) / 2       # in the lip ring
    for z in (s.lip_in - 0.2, s.idler_cheek_out + 0.2):
        assert bracket.solid.is_inside(_at(servo, r, 0, z))
        assert not bracket.solid.is_inside(_at(servo, 0, 0, z))       # the lip hole
    assert not bracket.solid.is_inside(_at(servo, r, 0, s.lip_in + 0.2))     # the seat
    assert not bracket.solid.is_inside(_at(servo, r, 0, s.idler_cheek_in + 0.2))  # open toward the plate


def test_coxa_bearing_seat_teardrop_roof(bracket):
    """Printed on the +y face: the seat is open 22.5 deg either side of its roof (-y), press fit below."""
    c = bracket.datums["coxa_idler"].position
    r = (P.BRG_OD + P.FIT_PRESS) / 2 + 0.2
    a = math.radians(22.5)
    for sx in (-1, 1):
        assert not bracket.solid.is_inside(c + Vector(sx * r * math.sin(a), -r * math.cos(a), 0))
        assert bracket.solid.is_inside(c + Vector(sx * r * math.sin(a), r * math.cos(a), 0))


def test_coxa_horn_screw_holes_on_bolt_circle(bracket):
    g, loc = P.STS3215_GEOM, bracket.datums["coxa_servo"]
    s = femur_mod.pitch_stack(g)
    for k in range(g.horn_bolts):
        a = math.radians(g.horn_bolt_angle + 360 / g.horn_bolts * k)
        r = g.horn_bolt_circle / 2
        hole = lambda rr, z: _at(loc, rr * math.cos(a), rr * math.sin(a), z)  # noqa: E731
        assert not bracket.solid.is_inside(hole(r, g.horn_h + 0.5))            # through the hub
        assert not bracket.solid.is_inside(hole(r, s.horn_cheek_out - 0.5))    # counterbore
        wall_r = r + P.HORN_SCREW_CLEAR / 2 + P.MIN_WALL
        assert bracket.solid.is_inside(hole(wall_r - 0.2, g.horn_h + 0.5))
        assert not bracket.solid.is_inside(hole(s.hub_d / 2 + 0.2, g.horn_h + 0.5))
    # R19: the horn's centre screw goes in last, through the hub and the horn arm
    for z in (g.horn_h + 0.2, s.horn_cheek_in + 0.5, s.horn_cheek_out - 0.2):
        assert not bracket.solid.is_inside(_at(loc, 0, 0, z))
    r = s.centre_hole_d / 2 + 0.4                                   # between the horn screws
    for z in (g.horn_h + 1.0, (s.horn_cheek_in + s.horn_cheek_out) / 2):
        assert bracket.solid.is_inside(_at(loc, r, 0, z))


# --- femur joint: the bracket holds the STS3250 ---

def test_femur_axle(bracket):
    head, nut = bracket.datums["femur_axle"], bracket.nut_pockets[0]
    assert (head.position.X, head.position.Z) == pytest.approx((P.COXA_LEN, 0))
    assert (nut.position.X, nut.position.Z) == pytest.approx((P.COXA_LEN, 0))
    assert nut.z_axis.direction.dot(head.z_axis.direction) == pytest.approx(-1)
    along = (nut.position - head.position).dot(head.z_axis.direction)
    assert bracket.screws == [screw_length(along - P.M3_NUT_DEPTH)]
    screw = Cylinder(1.5, bracket.screws[0], align=(Align.CENTER, Align.CENTER, Align.MIN)).moved(head)
    servo = vendor_parts.load("sts3250").solid.moved(bracket.datums["femur_servo"])
    assert (screw & servo).volume < 0.01
    assert bracket.solid.is_inside(_at(head, 0, 2.5, along - P.M3_NUT_DEPTH - 1.0))


def test_femur_nut_slot_is_captured_and_reachable(bracket):
    """R21: the femur-axle nut sits in a slot captured on both faces; its channel runs out of the
    arm's near end clear of the STS3250, so the nut goes in with the servo fitted and can't be
    pushed out by the screw."""
    nut = bracket.nut_pockets[0]
    assert isinstance(nut, NutSlot)
    d, w = P.M3_NUT_DEPTH, P.M3_NUT_WALL
    r = (P.M3_CLEAR / 2 + P.M3_NUT_AF / 2) / 2                           # between bolt hole and flats
    for z in (-w / 2, d + w / 2):                                        # both faces
        for y in (-r, r):
            assert bracket.solid.is_inside(_at(nut, 0, y, z))
    assert not bracket.solid.is_inside(_at(nut, 0, r, d / 2))            # the slot
    reach = bracket.solid.bounding_box().max.X - P.COXA_LEN
    for x in (3.0, 6.0, reach - 0.3):                                    # channel open to the near end
        assert not bracket.solid.is_inside(_at(nut, x, 0, d / 2))
    path = Box(3 * P.PITCH_CLEVIS_R, P.M3_NUT_AF, d, align=(Align.MIN, Align.CENTER, Align.MIN)).moved(nut)
    servo = vendor_parts.load("sts3250").solid.moved(bracket.datums["femur_servo"])
    assert (path & servo).volume < 0.01


def test_plate_hole_passes_the_femur_hub(bracket):
    s, loc = femur_mod.pitch_stack(P.STS3250_GEOM), bracket.datums["femur_servo"]
    for z in (0.2, s.plate_out - 0.2):
        assert not bracket.solid.is_inside(_at(loc, s.plate_hole_d / 2 - 0.2, 0, z))
        assert bracket.solid.is_inside(_at(loc, s.plate_hole_d / 2 + 0.2, 0, z))


def test_hip_plate_slot_opens_toward_the_femur(bracket):
    """R19: the plate's hub hole runs out as a slot toward where the femur comes from (against
    HIP_INSERT_DIR); MIN_WALL prongs either side, trimmed square where they would get thinner."""
    s, loc = femur_mod.pitch_stack(P.STS3250_GEOM), bracket.datums["femur_servo"]
    y = _at(loc, 0, 0, s.plate_out / 2).Y
    axis, d = Vector(P.COXA_LEN, y, 0), Vector(*P.HIP_INSERT_DIR)
    side = Vector(d.Z, 0, -d.X)                                     # across the slot, in the joint plane
    r_hole = s.plate_hole_d / 2
    for t in (5.0, r_hole + 1.0, P.PITCH_CLEVIS_R - 0.5):
        assert not bracket.solid.is_inside(axis - d * t)
    t_end = math.sqrt((P.PITCH_CLEVIS_R - P.PITCH_CLEVIS_CLEAR) ** 2 - (r_hole + P.MIN_WALL) ** 2)
    for sgn in (-1, 1):
        for t in (2.0, t_end - 0.5):
            assert bracket.solid.is_inside(axis - d * t + side * (sgn * (r_hole + P.MIN_WALL - 0.3)))
        assert not bracket.solid.is_inside(axis - d * (t_end + 0.5) + side * (sgn * (r_hole + 1.5)))


@pytest.mark.parametrize("shift", [-P.PITCH_ASSY_CLEAR / 2, P.PITCH_ASSY_CLEAR / 2])
def test_femur_insertion_path_is_clear(bracket, shift):
    """R19 (a), R22: the femur, at HIP_INSERT_FEMUR_DEG, slides along HIP_INSERT_DIR from clear of
    the bracket to seated without touching the bracket or the STS3250 (housing and horn; the horn's
    centre screw goes in last), anywhere in its axial play: shifted half of PITCH_ASSY_CLEAR either
    way along the femur axis."""
    femur = femur_mod.build().solid.moved(
        Location((P.COXA_LEN, shift, 0)) * Location((0, 0, 0), (0, -P.HIP_INSERT_FEMUR_DEG, 0)))
    servo = housing_and_horn(vendor_parts.load("sts3250").solid, P.STS3250_GEOM)
    assert path_overlaps(femur, [bracket.solid, servo.moved(bracket.datums["femur_servo"])],
                         P.HIP_INSERT_DIR) == []


@pytest.mark.parametrize("shift", [-P.PITCH_ASSY_CLEAR / 2, P.PITCH_ASSY_CLEAR / 2])
def test_bracket_insertion_path_is_clear(bracket, shift):
    """R19, R22, the contract Task 11 builds to: at zero yaw the bracket slides along COXA_INSERT_DIR
    onto body-plate stand-ins from the yaw stack (top plate with its hub hole slotted by `hub_slot`,
    bottom plate with the spacer boss) and the coxa STS3215 (horn on, centre screw not yet in),
    anywhere in its axial play: shifted half of PITCH_ASSY_CLEAR either way along the yaw axis."""
    g, s = P.STS3215_GEOM, femur_mod.pitch_stack(P.STS3215_GEOM)
    loc = bracket.datums["coxa_servo"]
    z = lambda v: P.COXA_SERVO_Z + v                                 # noqa: E731
    r = P.COXA_SPINE_X - P.PITCH_AXIAL_GAP

    def disc(rad, z0, z1):
        return Cylinder(rad, z1 - z0, align=(Align.CENTER, Align.CENTER, Align.MIN)).moved(Location((0, 0, z0)))

    top = disc(r, z(0), z(s.plate_out)) - femur_mod.hub_slot(s, loc, P.COXA_INSERT_DIR, reach=r + 1.0)
    bottom = disc(r, z(s.arm_out), z(s.arm_in)) + disc(P.PITCH_SPACER_D / 2, z(s.boss_end), z(s.arm_out))
    servo = servo_without_centre_screw(vendor_parts.load("sts3215").solid, g).moved(loc)
    rider = bracket.solid.moved(Location((0, 0, shift)))
    assert path_overlaps(rider, [top, bottom, servo], P.COXA_INSERT_DIR) == []


def test_case_screw_counterbores_keep_min_wall(bracket):
    g, loc = P.STS3250_GEOM, bracket.datums["femur_servo"]
    s = femur_mod.pitch_stack(g)
    holes = femur_mod.case_screw_holes(g)
    assert len(holes) == 4
    for x, y, z in holes:
        top = z > -g.body[2] / 2
        out, face_out = (1.0, s.plate_out) if top else (-1.0, s.arm_out)
        face = 0.0 if top else -g.body[2]                  # housing face the screw passes
        seat = face + out * P.SERVO_SCREW_GRIP
        z_mid = (seat + face_out) / 2
        assert not bracket.solid.is_inside(_at(loc, x, y, z_mid))
        assert not bracket.solid.is_inside(_at(loc, x, y, face_out - out * 0.2))     # opens at the face
        r = P.SERVO_SCREW_CBORE_D / 2 + P.MIN_WALL - 0.25
        for k in range(8):
            a = math.radians(45 * k)
            assert bracket.solid.is_inside(_at(loc, x + r * math.cos(a), y + r * math.sin(a), z_mid))
        # SERVO_SCREW_GRIP of print under the head, measured from the housing face (the placeholder
        # housing models no recess at the hole mouths)
        r_under = (P.SERVO_SCREW_CLEAR + P.SERVO_SCREW_CBORE_D) / 4
        for depth in (0.2, P.SERVO_SCREW_GRIP - 0.2):
            assert bracket.solid.is_inside(_at(loc, x + r_under, y, face + out * depth))


def test_back_case_screw_pads_fill_the_gap(bracket):
    """Round each back case screw a pad fills the gap between housing and arm and runs on into the
    roof or floor (so it prints off those walls), leaving the through-hole open."""
    g, loc = P.STS3250_GEOM, bracket.datums["femur_servo"]
    s = femur_mod.pitch_stack(g)
    z_gap = (s.back + s.arm_in) / 2
    floor_top = P.COXA_SERVO_Z + femur_mod.pitch_stack(P.STS3215_GEOM).idler_cheek_in
    for x, y, z in femur_mod.case_screw_holes(g):
        if z > -g.body[2] / 2:
            continue
        p = _at(loc, x, y, z_gap)
        r = P.SERVO_SCREW_CBORE_D / 2 + 0.5
        assert not bracket.solid.is_inside(p)                                      # the hole
        assert bracket.solid.is_inside(p + Vector(r, 0, 0))
        wall_z = floor_top + 0.05 if p.Z < 0 else g.body[1] / 2 + P.SERVO_CLEAR - 0.05
        assert bracket.solid.is_inside(Vector(p.X, p.Y, wall_z))                    # joins the wall
    # nothing in the housing's clearance: the pads stay in the back gap
    servo = vendor_parts.load("sts3250").solid.moved(loc)
    grown = Box(g.body[0] + 2 * P.SERVO_CLEAR - 0.1, g.body[1] + 2 * P.SERVO_CLEAR - 0.1, g.body[2] - 0.1,
                align=(Align.MIN, Align.CENTER, Align.MAX))   # housing plus its clearance, short of the walls
    grown = grown.moved(loc * Location((-g.shaft_from_end - P.SERVO_CLEAR + 0.05, 0, -0.05)))
    assert (bracket.solid & grown).volume < 0.01
    slabs = 2 * 0.05 * g.body[0] * g.body[1]                  # the grown box stops short of top and back
    assert (servo - grown).volume < slabs + 0.01              # (it does cover the housing)


def test_servo_slides_in_from_the_near_end(bracket):
    """Nothing of the bracket in the STS3250's path out along +x (fitted before its horn)."""
    g = P.STS3250_GEOM
    far = g.body[0] - g.shaft_from_end                          # servo x of the far end
    box = Box(g.body[0] + 2 * P.PITCH_CLEVIS_R, g.body[1], g.body[2], align=(Align.MAX, Align.CENTER, Align.MAX))
    path = box.moved(bracket.datums["femur_servo"] * Location((far, 0, 0)))   # housing, run out past the plate
    assert (bracket.solid & path).volume < 1.0


# --- bus cable ---

def test_bus_cable_route(bracket):
    """STS3250 plugs -> arm window -> groove on the arm's servo face -> passage through the spine;
    the knee-bound lead leaves through a notch in the arm; zip-tie slot pairs through the spine
    above the roof are the clip points, with the spine's outer face free there."""
    s, loc = femur_mod.pitch_stack(P.STS3250_GEOM), bracket.datums["femur_servo"]
    cable = bracket.datums["femur_cable"]
    assert tuple(cable) == pytest.approx(tuple(_at(loc, *P.STS3250_GEOM.cable_exit)))
    y_groove = _at(loc, 0, 0, s.arm_in - P.FEMUR_CABLE_GROOVE / 2).Y      # in the groove
    for x in (P.COXA_SPINE_X + 0.5, P.COXA_SPINE_X + P.COXA_SPINE_T / 2, cable.X - 6.0):
        assert not bracket.solid.is_inside(Vector(x, y_groove, 0))
    assert not bracket.solid.is_inside(Vector(cable.X, _at(loc, 0, 0, s.arm_out + 0.5).Y, 0))   # window
    x_notch = sum(P.COXA_KNEE_CABLE_X) / 2
    assert not bracket.solid.is_inside(Vector(x_notch, _at(loc, 0, 0, s.arm_out + 0.5).Y, 0))   # notch
    x_mid = P.COXA_SPINE_X + P.COXA_SPINE_T / 2
    off = P.FEMUR_TIE_SLOT[2]
    for z in P.COXA_TIE_Z:
        x_out = _buttress_x(z) + 1.0                                         # past the buttress face
        assert bracket.solid.is_inside(Vector(x_mid, P.COXA_TIE_Y, z))       # the bar the tie wraps
        assert bracket.solid.is_inside(Vector(x_out - 1.5, P.COXA_TIE_Y, z))
        for sy in (-1, 1):
            for x in (x_mid, x_out - 1.5, x_out):                            # slot open right through
                assert not bracket.solid.is_inside(Vector(x, P.COXA_TIE_Y + sy * off, z))


def test_bus_lead_slot_lays_in_from_outside(bracket):
    """R28: stock leads have plugs crimped on both ends, so from the plug window to the spine's
    inner face the leads' slot runs right through the arm and the spine, open on their -y face,
    BUS_CABLE_W wide (a plug lays in sideways)."""
    s, loc = femur_mod.pitch_stack(P.STS3250_GEOM), bracket.datums["femur_servo"]
    y_out = _at(loc, 0, 0, s.arm_out + 0.2).Y                            # just inside the outer face
    x_window = bracket.datums["femur_cable"].X - P.BUS_PLUG_WINDOW[0] / 2
    c = P.BUS_CABLE_W / 2
    assert P.BUS_CABLE_W > P.BUS_PLUG[0]
    for x in (P.COXA_SPINE_X + 0.5, P.COXA_SPINE_X + P.COXA_SPINE_T / 2, sum(P.COXA_KNEE_CABLE_X) / 2,
              x_window - 0.5):
        assert not bracket.solid.is_inside(Vector(x, y_out, 0)), x
        assert not bracket.solid.is_inside(Vector(x, y_out, c - 0.2)), x
        assert bracket.solid.is_inside(Vector(x, y_out, c + 0.2)), x


def test_knee_lead_tie_beside_the_slot_exit(bracket):
    """A zip-tie slot pair through the arm at COXA_KNEE_TIE_X, COXA_KNEE_TIE_Z either side of the
    lead line, anchors the knee lead just before it leaves the arm's slot at COXA_KNEE_EXIT_X for the
    hip loop (both in COXA_KNEE_CABLE_X). MIN_WALL of arm stays between each tie slot and the lead
    slot."""
    s, loc = femur_mod.pitch_stack(P.STS3250_GEOM), bracket.datums["femur_servo"]
    x = P.COXA_KNEE_TIE_X
    x0, x1 = P.COXA_KNEE_CABLE_X
    lead, tie = P.BUS_LEAD[1] / 2, P.FEMUR_TIE_SLOT[0] / 2
    assert x0 <= P.COXA_KNEE_EXIT_X - lead and P.COXA_KNEE_EXIT_X + lead <= x - tie and x + tie <= x1
    slot_w, slot_h, _ = P.FEMUR_TIE_SLOT
    c = P.BUS_CABLE_W / 2
    assert P.COXA_KNEE_TIE_Z - slot_h / 2 - c >= P.MIN_WALL
    for y in (_at(loc, 0, 0, s.arm_in - 0.2).Y, _at(loc, 0, 0, s.arm_out + 0.2).Y):   # right through the arm
        for sz in (-1, 1):
            assert not bracket.solid.is_inside(Vector(x, y, sz * P.COXA_KNEE_TIE_Z)), (y, sz)
            assert bracket.solid.is_inside(Vector(x, y, sz * (c + P.MIN_WALL / 2))), (y, sz)   # the ligament
            assert bracket.solid.is_inside(Vector(x + slot_w / 2 + 0.3, y, sz * P.COXA_KNEE_TIE_Z)), (y, sz)


def _buttress_x(z):
    """x of the spine buttress's sloping outer face at height z (above the roof)."""
    s = femur_mod.pitch_stack(P.STS3215_GEOM)
    z_top = P.COXA_SERVO_Z + s.horn_cheek_out
    z_roof = P.STS3250_GEOM.body[1] / 2 + P.SERVO_CLEAR + P.COXA_ROOF_T
    return P.COXA_SPINE_X + P.COXA_SPINE_T + P.COXA_SPINE_BRACE * (z_top - z) / (z_top - z_roof)


def test_spine_buttress_spans_the_width(bracket):
    """The spine's brace above the roof runs the bracket's full width, so it prints off the bed."""
    z_roof = P.STS3250_GEOM.body[1] / 2 + P.SERVO_CLEAR + P.COXA_ROOF_T
    z = z_roof + 2.0
    for y in (-23.5, 0.0, 23.5):
        assert bracket.solid.is_inside(Vector(_buttress_x(z) - 0.3, y, z))
        assert not bracket.solid.is_inside(Vector(_buttress_x(z) + 0.3, y, z))


# --- print pose: on the plate's outer face (+y), no supports ---

def test_prints_on_its_plate_face(bracket):
    pl = bracket.print_location
    down = (pl * Location((0, 1, 0))).position - pl.position
    assert tuple(down) == pytest.approx((0, 0, -1))          # coxa +y faces the bed
    posed = bracket.solid.moved(pl)
    first_layer = posed & Box(400, 400, 0.2, align=(Align.CENTER, Align.CENTER, Align.MIN))
    assert first_layer.volume / 0.2 > 1500                    # mm^2 on the bed


def test_arm_round_ends_rise_at_45(bracket):
    """The horn and idler arms meet the bed (y = +24) and rise to their round ends at the print limit."""
    s = femur_mod.pitch_stack(P.STS3215_GEOM)
    y_bed = _at(bracket.datums["femur_servo"], 0, 0, femur_mod.pitch_stack(P.STS3250_GEOM).plate_out).Y
    r, a = P.COXA_ARM_END_R, math.radians(P.PRINT_OVERHANG_DEG)
    tangent = Vector(-r * math.cos(a), r * math.sin(a), 0)                 # chamfer meets the round end
    foot = Vector(tangent.X + (y_bed - tangent.Y) * math.tan(a), y_bed, 0)  # chamfer meets the bed
    mid, inward = (tangent + foot) * 0.5, Vector(math.cos(a), -math.sin(a), 0)
    for z in (P.COXA_SERVO_Z + (s.horn_cheek_in + s.horn_cheek_out) / 2, P.COXA_SERVO_Z + s.idler_cheek_in - 1.0):
        at_z = Vector(0, 0, z)
        assert bracket.solid.is_inside(Vector(foot.X + 5.0, y_bed - 0.2, z))   # on the bed
        assert not bracket.solid.is_inside(Vector(foot.X - 1.0, y_bed - 0.2, z))
        assert bracket.solid.is_inside(mid + inward * 0.3 + at_z)              # the chamfer
        assert not bracket.solid.is_inside(mid - inward * 0.3 + at_z)
