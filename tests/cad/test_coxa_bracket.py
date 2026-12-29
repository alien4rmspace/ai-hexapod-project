import dataclasses
import math

import pytest
from build123d import Align, Box, Cylinder, GeomType, Location, Vector

from cad import leg, mass_report
from cad import params as P
from cad import vendor_parts
from cad.fasteners import nut_wall_violations, screw_length
from cad.part import first_layer_area, fits_bed, overhangs, probe_misses
from cad.parts import coxa_bracket
from cad.parts import coxa_bracket as bracket_mod
from cad.parts import crush_rib
from cad.parts import femur as femur_mod
from cad.paths import hits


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


def test_femur_servo_fits():
    """The STS3250 in its seat, and the STS3215 STEP standing in for it (horn, rear horn, bottom bump and plugs clear
    the plate hole and the back gap; its 0.18 mm longer housing still clears the spine)."""
    assert bracket_mod.servo_fit_overlaps() == []


def test_prints_flat_in_bed(bracket):
    assert fits_bed(bracket)


def test_nut_walls_and_bom(bracket):
    assert nut_wall_violations(bracket.solid, bracket.nut_pockets) == []
    assert bracket.nuts == len(bracket.nut_pockets) and bracket.screws


def test_part_registry(bracket):
    from cad import parts
    assert parts.PART_COUNTS["coxa_bracket"] == 6
    assert parts.build_all()["coxa_bracket"] is bracket
    assert bracket.material == P.LEG_MATERIAL and bracket.print_class == "link"


def test_above_body_floor(bracket):
    assert bracket.solid.bounding_box().min.Z >= P.BODY_FLOOR - 1e-6


@pytest.mark.parametrize("femur_deg", range(-60, 91, 15))
def test_femur_clears_bracket(bracket, femur_deg):
    assert bracket_mod.femur_range_overlaps(femur_deg) == []


def test_inside_clevis_radius_where_the_femur_sweeps(bracket):
    """Between the femur's cheeks the bracket keeps inside PITCH_CLEVIS_R - PITCH_CLEVIS_CLEAR
    over the femur range (the femur's bridge wall starts at PITCH_CLEVIS_R)."""
    assert probe_misses(bracket, bracket_mod.clevis_probes()) == []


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


@pytest.mark.parametrize("coxa_deg", leg.coxa_sweep())
def test_coxa_servo_clears_bracket(bracket, coxa_deg):
    """The coxa STS3215 (STEP) is body-fixed; the bracket turns about the yaw axis."""
    servo = vendor_parts.load("sts3215").solid.moved(bracket.datums["coxa_servo"])
    turned = bracket.solid.moved(Location((0, 0, 0), (0, 0, coxa_deg)))
    assert (turned & servo).volume < 1.0


@pytest.mark.parametrize("coxa_deg", [P.COXA_RANGE_DEG[0], 0, P.COXA_RANGE_DEG[1]])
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
        assert not bracket.solid.is_inside(hole(r + P.HORN_SCREW_CLEAR / 2 - 0.05, g.horn_h + 0.5))      # snug: its edge
        assert bracket.solid.is_inside(hole(r + P.HORN_SCREW_CLEAR / 2 + 0.05, g.horn_h + 0.5))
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
    assert bracket_mod.axle_screw_overlap() < P.CLEAR_VOL
    assert bracket.solid.is_inside(_at(head, 0, 2.5, along - P.M3_NUT_DEPTH - 1.0))


def test_femur_nut_slot_is_captured_and_reachable():
    """R21: the femur-axle nut sits in a slot captured on both faces; its channel runs out of the arm's near end clear
    of the STS3250, so the nut goes in with the servo fitted and can't be pushed out by the screw."""
    assert bracket_mod.nut_slot_problems() == []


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
def test_femur_insertion_path_is_clear(shift):
    """R19 (a), R22: the femur, at HIP_INSERT_FEMUR_DEG, slides along HIP_INSERT_DIR from clear of the bracket to
    seated without touching the bracket or the STS3250 (housing and horn; the horn's centre screw goes in last),
    anywhere in its axial play: shifted half of PITCH_ASSY_CLEAR either way along the femur axis."""
    assert bracket_mod.femur_insertion_overlaps(shift) == []


@pytest.mark.parametrize("shift", [-P.PITCH_ASSY_CLEAR / 2, P.PITCH_ASSY_CLEAR / 2])
def test_bracket_insertion_path_is_clear(shift):
    """R19, R22, the contract Task 11 builds to: at zero yaw the bracket slides along COXA_INSERT_DIR onto body-plate
    stand-ins from the yaw stack (top plate with its hub hole slotted by `hub_slot`, bottom plate with the spacer
    boss) and the coxa STS3215 (horn on, centre screw not yet in), anywhere in its axial play: shifted half of
    PITCH_ASSY_CLEAR either way along the yaw axis."""
    assert bracket_mod.insertion_overlaps(shift) == []


def test_case_screw_counterbores_keep_min_wall(bracket):
    assert len(femur_mod.case_screw_holes(P.STS3250_GEOM)) == 4
    assert probe_misses(bracket, bracket_mod.counterbore_probes()) == []


def test_case_screws_are_snug_with_4_mm_under_their_heads(bracket):
    """R65's screw fix (the bracket study's s6), so the case screws, not the crush ribs, carry the STS3250's reaction:
    all four (the far-end pair on each face) pass snug COXA_CASE_SCREW_HOLE holes (2.2: the supplied M2 self-tapper's
    2.0 thread still clears one as printed, about 0.1 under, so its head clamps), with COXA_CASE_SCREW_GRIP (4) of print
    under each head, measured from the housing's face: print just inside the grip, none just past it. The plate is no
    thicker, so its pair's heads sit on its outer face; the arm's pair are counterbored past the grip. The hole is every
    servo mount's since 2026-12-29 (the joint-fits design); the grip is the bracket's own."""
    assert (P.COXA_CASE_SCREW_HOLE, P.COXA_CASE_SCREW_GRIP) == (2.2, 4.0)
    assert (P.SERVO_SCREW_CLEAR, P.SERVO_SCREW_GRIP) == (2.2, 3.0)
    g, loc, solid = P.STS3250_GEOM, bracket.datums["femur_servo"], bracket.solid
    s, r, grip, d = femur_mod.pitch_stack(g), P.COXA_CASE_SCREW_HOLE / 2, P.COXA_CASE_SCREW_GRIP, 0.05
    r_head = (r + P.SERVO_SCREW_CBORE_D / 2) / 2                              # under the head, beside the hole
    counterbored = []
    for x, y, z in femur_mod.case_screw_holes(g):
        top = z > -g.body[2] / 2
        up, face, face_out = (1.0, 0.0, s.plate_out) if top else (-1.0, -g.body[2], s.arm_out)
        for k in range(8):                                                    # the hole, half-way through the grip
            a = math.pi / 4 * k
            for rr, inside in ((r - d, False), (r + d, True)):
                p = _at(loc, x + rr * math.cos(a), y + rr * math.sin(a), face + up * grip / 2)
                assert solid.is_inside(p) == inside, (x, y, z, k, rr)
        for depth, inside in ((0.1, True), (grip - 0.1, True), (grip + 0.1, False)):   # the grip under the head
            assert solid.is_inside(_at(loc, x + r_head, y, face + up * depth)) == inside, (x, y, z, depth)
        if abs(face_out - face) > grip:
            counterbored.append(top)
            mid = (face + up * grip + face_out) / 2                               # in the counterbore
            assert not solid.is_inside(_at(loc, x + P.SERVO_SCREW_CBORE_D / 2 - d, y, mid))
        else:
            assert face_out - face == pytest.approx(grip)                         # the plate: its outer face
    assert counterbored == [False, False]                                     # the arm's pair only


def _horn_corner():
    """(x_spine, z of the horn arm's underside, y of the print-top face, y of the bed face) in the coxa frame."""
    s, loc = femur_mod.pitch_stack(P.STS3250_GEOM), bracket_mod.build().datums["femur_servo"]
    z_horn_in = P.COXA_SERVO_Z + femur_mod.pitch_stack(P.STS3215_GEOM).horn_cheek_in
    return P.COXA_SPINE_X, z_horn_in, _at(loc, 0, 0, s.arm_out).Y, _at(loc, 0, 0, s.plate_out).Y


def test_horn_arm_corner_is_filleted(bracket):
    """R65 (the owner's option A, the bracket study's weakest spot): a concave fillet COXA_HORN_FILLET_R under the horn
    arm where it meets the spine's inner face, kept outside r = COXA_SPINE_X of the yaw axis, so it is solid just inside
    the spine's face and just under the arm's underside near both edges (open there on b4a04a4's bracket) and absent
    at y = 0; the underside's edge round (print-top, -y) and bed chamfer (+y) filled back over it."""
    assert (P.COXA_HORN_FILLET_R, P.COXA_HORN_FILLET_DROP) == (10.0, 6.0)
    x, z, y_top, y_bed = _horn_corner()
    assert y_top < 0 < y_bed
    for y in (y_top + 0.3, y_top + 3.0, y_bed - 3.0, y_bed - 0.3):           # near both edges
        assert bracket.solid.is_inside(Vector(x - 0.5, y, z - 0.5)), y
        assert bracket.solid.is_inside(Vector(x - 6.0, y, z - 0.3)), y
        assert not bracket.solid.is_inside(Vector(x - 6.0, y, z - 2.0)), y   # the arc: r 10 about (x - 10, z - 10)
    assert not bracket.solid.is_inside(Vector(x - 0.5, 0.0, z - 0.5))         # r < COXA_SPINE_X: none at y = 0
    for y in (y_top + 0.3, y_bed - 0.3):                                     # the round and the chamfer filled back
        assert bracket.solid.is_inside(Vector(x - 0.5, y, z + 0.3)), y


def test_horn_arm_fillet_stops_above_the_coxa_lead(bracket):
    """The fillet's lowest point is COXA_HORN_FILLET_DROP under the horn arm's underside (z 32.15; the coxa lead leaves
    the spine's inner face at z 30.75): nothing of the bracket inside the spine's face below that, and the fillet
    reaches it near the edges."""
    x, z, y_top, y_bed = _horn_corner()
    z_low = z - P.COXA_HORN_FILLET_DROP
    assert z_low == pytest.approx(32.15)
    below = Box(P.COXA_HORN_FILLET_R + 1.0, y_bed - y_top + 2.0, 3.0, align=(Align.MAX, Align.CENTER, Align.MAX))
    assert hits(bracket.solid, below.moved(Location((x - 0.01, 0.0, z_low - 0.01)))) == pytest.approx(0.0, abs=1e-6)
    for y in (y_top + 0.3, y_bed - 0.3):
        assert bracket.solid.is_inside(Vector(x - 0.3, y, z_low + 0.1)), y
        assert not bracket.solid.is_inside(Vector(x - 0.3, y, z_low - 0.1)), y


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
    grown = bracket_mod.housing_clearance_box()               # housing plus its clearance, short of the walls
    assert bracket_mod.case_pad_overlap() < P.CLEAR_VOL
    slabs = 2 * 0.05 * g.body[0] * g.body[1]                  # the grown box stops short of top and back
    assert (servo - grown).volume < slabs + 0.01              # (it does cover the housing)


def test_servo_slides_in_from_the_near_end():
    """Nothing of the bracket in the STS3250's path out along +x (fitted before its horn)."""
    assert bracket_mod.servo_path_overlap() <= P.COLLISION_VOL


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
    assert first_layer_area(bracket) > 1500                   # mm^2 on the bed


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


def test_rear_boss_room_behind_the_sts3250():
    """Minor 6: the holder arm stands PITCH_BACK_GAP off the STS3250's back; its rear boss needs idler_boss_h plus a
    PITCH_AXIAL_GAP running gap there. The placeholder box models no boss, so only this check sees idler_boss_h; a
    measured boss too tall for the gap fails it."""
    room, need, modelled = bracket_mod.rear_boss_room()
    assert room == pytest.approx(P.PITCH_BACK_GAP)
    assert need == pytest.approx(P.STS3250_GEOM.idler_boss_h + P.PITCH_AXIAL_GAP)
    assert room >= need and not modelled


def test_a_tall_rear_boss_fails_its_row(monkeypatch):
    from cad import checks
    monkeypatch.setattr(P, "STS3250_GEOM", P.STS3250_GEOM._replace(idler_boss_h=P.PITCH_BACK_GAP))
    room, need, _ = bracket_mod.rear_boss_room()
    assert need > room
    row = checks.rear_boss_row()
    assert row.hard and not row.ok and "models no boss" in row.value


# --- the leg redesign's Task 8 (spec s7.3): windows, a rounded outline, crush ribs on the STS3250 ---

def test_spine_buttress_and_roof_are_windowed(bracket):
    cuts = coxa_bracket.windows()
    assert len(cuts) >= 3 and not any(bracket.solid.is_inside(c.center()) for c in cuts)


def test_bosses_stay_solid(bracket):
    assert probe_misses(bracket, coxa_bracket.wall_probes()) == []    # every bolt and axle boss keeps MIN_WALL


def test_sts3250_ribs_grip():
    assert coxa_bracket.rib_problems() == []


def test_bracket_is_lighter():
    assert mass_report.part_mass_g("coxa_bracket") <= 78.0             # spec 7.3: 85.5 g -> about 73 g


def test_windows_print_without_supports(bracket):
    """Today's bracket already has two faces the scan flags (Step 1); the windows may add none."""
    back = bracket.print_location.inverse()
    flagged = [(back * Location(p)).position for _, p in overhangs(bracket, bridge=P.PRINT_BRIDGE_MAX)]
    assert len(flagged) <= 2
    assert not [p for p in flagged if min(c.distance_to(p) for c in coxa_bracket.windows()) < 0.5]


def test_window_roofs_bridge_short(bracket):
    """overhangs() passes a flat roof on its smaller plan size, for a window's roof the wall's depth. Each window's
    flat roof in print (a face toward the bed, coxa +y) spans at most PRINT_BRIDGE_MAX both ways."""
    cuts = coxa_bracket.windows()
    roofs = [f for f in bracket.solid.faces() if f.geom_type == GeomType.PLANE and f.normal_at().Y > 0.99
             and min(c.distance_to(f.center()) for c in cuts) < 0.01]
    assert roofs                                                       # the spine's windows have flat roofs
    for f in roofs:
        bb = f.bounding_box()
        assert max(bb.size.X, bb.size.Z) <= P.PRINT_BRIDGE_MAX, f.center()


def test_windows_keep_their_frames():
    """Each window keeps COXA_WINDOW_FRAME (MIN_WALL) of frame round it: wall_probes holds a probe just inside the frame
    off every edge of every window, and the window's middle is open."""
    labels = [p.label for p in coxa_bracket.wall_probes()]
    assert P.COXA_WINDOW_FRAME == P.MIN_WALL
    assert sum(label.startswith("window ") for label in labels) >= 3 * len(coxa_bracket.windows())


def test_outline_rounded_like_the_femur(bracket):
    """R COXA_EDGE_R (FEMUR_EDGE_R) on the long edges of the print-top face (coxa -y), a COXA_BED_CHAMFER
    (FEMUR_BED_CHAMFER) on the bed face's (+y): the horn arm's top and underside, the roof's top, the floor's
    underside and the idler arm's top."""
    s, loc = femur_mod.pitch_stack(P.STS3250_GEOM), bracket.datums["femur_servo"]
    y_top, y_bed = _at(loc, 0, 0, s.arm_out).Y, _at(loc, 0, 0, s.plate_out).Y
    sc = femur_mod.pitch_stack(P.STS3215_GEOM)
    z_roof = P.STS3250_GEOM.body[1] / 2 + P.SERVO_CLEAR + P.COXA_ROOF_T
    z_idler_in = P.COXA_SERVO_Z + sc.idler_cheek_in
    r, c = P.COXA_EDGE_R, P.COXA_BED_CHAMFER
    assert (r, c) == (P.FEMUR_EDGE_R, P.FEMUR_BED_CHAMFER)
    for x, z, inward in ((20.0, P.COXA_SERVO_Z + sc.horn_cheek_out, -1), (20.0, P.COXA_SERVO_Z + sc.horn_cheek_in, 1),
                         (60.0, z_roof, -1), (60.0, z_idler_in - P.COXA_FLOOR_T, 1), (20.0, z_idler_in, -1)):
        def inside(y, dz):
            return bracket.solid.is_inside(Vector(x, y, z + inward * dz))
        assert not inside(y_top + 0.4, 0.4) and inside(y_top + r + 0.5, 0.4), (x, z)       # the round
        assert not inside(y_bed - 0.3, 0.3) and inside(y_bed - 0.3, c + 0.5), (x, z)       # the chamfer


def test_sts3250_ribs_fused_on_and_left_out_of_the_fits(bracket):
    """A rib on the roof and one on the floor centred at COXA_RIB_X along the STS3250 (its output end) on the housing's
    mid-height, each plane SERVO_CLEAR off the placeholder housing's face, from the bracket's own servo datum. Each
    runs along the slide-in (coxa -x) from its lead-in at its +x end, where the housing enters, its apex
    CRUSH_RIB_SKEW toward print-up (coxa -y); the floor's has a seat across the 0.14 mm between the floor and that
    plane. Fused on into one solid; without_ribs is the bracket before that fuse."""
    g, hip = P.STS3250_GEOM, bracket.datums["femur_servo"]
    bare, extra = bracket_mod.without_ribs(), 0.0
    ribs = bracket_mod.sts3250_ribs()
    assert sorted(r.label for r in ribs) == ["bracket floor", "bracket roof"]
    for r in ribs:
        rib = crush_rib.solid(r)
        side = math.copysign(1.0, r.plane.origin.Z)
        assert tuple(r.plane.x_dir) == pytest.approx((-1, 0, 0))                      # along the slide-in
        assert tuple(r.plane.z_dir) == pytest.approx((0, 0, -side))                   # toward the servo
        assert r.plane.y_dir.Y * r.skew == pytest.approx(-P.CRUSH_RIB_SKEW)           # apex toward print-up
        assert abs(r.plane.origin.Z) == pytest.approx(g.body[1] / 2 + P.SERVO_CLEAR)
        assert r.plane.origin.X - r.length / 2 == pytest.approx(_at(hip, P.COXA_RIB_X, 0, 0).X)   # lead-in at +x
        assert r.plane.origin.Y == pytest.approx(_at(hip, 0, 0, -g.body[2] / 2).Y)
        assert r.length == P.COXA_RIB_L
        assert hits(bracket.solid, rib) == pytest.approx(rib.volume, rel=1e-3)
        assert hits(bare, rib) < 0.5 * rib.volume
        extra += rib.volume - hits(bare, rib)
    assert len(bracket.solid.solids()) == 1                                            # not floating
    assert extra > 0 and bracket.solid.volume - bare.volume == pytest.approx(extra, rel=1e-3)


def test_ribs_print_lying_down(bracket):
    """In the bracket's print pose the ribs lie horizontal (along x, across print-up). Skewed, each rib's own faces are
    within PRINT_OVERHANG_DEG; centred they would not be. No face the scan flags on the bracket is near a rib or the
    floor rib's seat."""
    for r in coxa_bracket.sts3250_ribs():
        for rib, prints in ((r, True), (r._replace(skew=0.0), False)):
            alone = dataclasses.replace(bracket, solid=crush_rib.solid(rib))
            assert (overhangs(alone, bridge=0.0) == []) == prints, (r.label, rib.skew)
    back = bracket.print_location.inverse()
    flagged = [(back * Location(p)).position for _, p in overhangs(bracket, bridge=P.PRINT_BRIDGE_MAX)]
    ribs = [crush_rib.solid(r) for r in coxa_bracket.sts3250_ribs()]
    assert len(flagged) <= 2 and not [p for p in flagged if min(r.distance_to(p) for r in ribs) < 1.0]


def test_bracket_rib_row(monkeypatch):
    from cad import checks
    row = checks.bracket_rib_row()
    assert row.name == checks.BRACKET_RIB_ROW == "crush ribs: STS3250 in the bracket (R48)"
    assert row.hard and row.ok and "UNVERIFIED STS3250 placeholders" in row.value
    monkeypatch.setattr(bracket_mod, "rib_problems", lambda: ["bracket roof: 0.000 mm^3 in the servo"])
    row = checks.bracket_rib_row()
    assert row.hard and not row.ok and "bracket roof" in row.value
