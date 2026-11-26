import math

import pytest
from build123d import Location, Vector

from cad import params as P
from cad.fasteners import nut_wall_violations, screw_length
from cad.part import first_layer_area, fits_bed, probe_misses
from cad.parts import coxa_bracket as bracket_mod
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


def test_servo_fits():
    """The knee STS3215 in its holder, and the STS3215 STEP (horn, centre screw) standing in for the STS3250 at the hip:
    the hub and its recess clear it."""
    assert femur_mod.servo_fit_overlaps() == []


def test_prints_flat_in_bed(femur):
    assert fits_bed(femur)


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
    """The STS3250 stays put (coxa frame) while the femur turns about -y (coxa_bracket.femur_range_overlaps: the
    femur at the bracket's femur axis against the STS3250 in its seat there)."""
    assert [o for o in bracket_mod.femur_range_overlaps(femur_deg) if o[0] == "sts3250"] == []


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
    assert len(femur_mod.case_screw_holes(P.STS3215_GEOM)) == 4
    assert probe_misses(femur, femur_mod.counterbore_probes()) == []


# --- print pose (R14): on the +z face, no supports ---

def test_prints_on_its_top_face(femur):
    pl = femur.print_location
    down = (pl * Location((0, 0, 1))).position - pl.position
    assert tuple(down) == pytest.approx((0, 0, -1))          # femur +z faces the bed
    assert first_layer_area(femur) > 2000                     # mm^2 on the bed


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
    assert femur_mod.axle_screw_overlap() < P.CLEAR_VOL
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
    s = femur_mod.pitch_stack(P.STS3250_GEOM)
    assert s.lip_in - s.idler_cheek_out == pytest.approx(P.MIN_WALL)
    assert s.idler_cheek_in - s.lip_in == pytest.approx(P.BRG_W)
    assert probe_misses(femur, femur_mod.lip_probes()) == []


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


def test_knee_nut_slot_is_captured_and_reachable():
    """R21: the knee-axle nut sits in a slot captured on both faces; its channel runs out of the arm clear of the knee
    servo, so the nut goes in with the servo fitted and can't be pushed out."""
    assert femur_mod.nut_slot_problems() == []


def test_knee_lead_groove():
    """R25: the knee bus lead turns off its plug into a groove FEMUR_CABLE_GROOVE deep in the arm's servo-side face
    from the plug window to the far-end wall: the lead lies inside its floor, MIN_WALL of arm stays outside it, it is
    open to the housing back. R28: through the far-end wall it is a slot open to +y, BUS_CABLE_W wide, so the lead
    lays in from the channel; its print-up side is chamfered (femur.knee_groove_problems)."""
    assert femur_mod.knee_groove_problems() == []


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
    assert probe_misses(femur, femur_mod.knee_cavity_probes()) == []


