import copy
import dataclasses
import math
from collections import Counter

import numpy as np
import pytest
from build123d import Location, Vector, export_stl

from cad import checks, mass_report, stiffness, vendor_parts
from cad import params as P
from cad.fasteners import nut_wall_violations, screw_length
from cad.part import first_layer_area, fits_bed, overhangs, probe_misses
from cad.parts import coxa_bracket as bracket_mod
from cad.parts import crush_rib
from cad.parts import femur as femur_mod
from cad.parts.femur import _beam_faces
from cad.paths import hits

WEB_Y = min(_beam_faces()) + P.MIN_WALL / 2               # the -y web's mid-plane
needs_servo_step = pytest.mark.skipif(not vendor_parts.load("sts3215").from_step,
                                      reason="cad/vendor/STS3215_03a.step isn't here")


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


def test_screw_holes_are_snug(femur):
    """The joint-fits design (2026-12-29): the servo case screws' holes are 2.2 mm (M2) and the horn screws' 3.2 (M3),
    so a screw whose clamp has relaxed lets the joint shift by 0.2 mm at most. Probed on the solid 0.05 either side of each
    hole's edge: the knee servo's four case screws half-way through the print under their heads, the hip horn's four in
    the hub."""
    assert (P.SERVO_SCREW_CLEAR, P.HORN_SCREW_CLEAR) == (2.2, 3.2)
    assert P.COXA_CASE_SCREW_HOLE == P.SERVO_SCREW_CLEAR
    gk, gh = P.STS3215_GEOM, P.STS3250_GEOM
    probes = [(femur.datums["tibia_servo"], x, y, z + (0.5 if z > -gk.body[2] / 2 else -0.5) * P.SERVO_SCREW_GRIP,
               P.SERVO_SCREW_CLEAR / 2) for x, y, z in femur_mod.case_screw_holes(gk)]
    s, r = femur_mod.pitch_stack(gh), gh.horn_bolt_circle / 2
    for k in range(gh.horn_bolts):
        a = math.radians(gh.horn_bolt_angle + 360 / gh.horn_bolts * k)
        probes.append((femur.datums["femur_servo"], r * math.cos(a), r * math.sin(a), (s.hub_face + s.horn_cheek_in) / 2,
                       P.HORN_SCREW_CLEAR / 2))
    for at, x, y, z, hole in probes:
        for k in range(8):
            c, q = math.cos(k * math.pi / 4), math.sin(k * math.pi / 4)
            for off, inside in ((-0.05, False), (0.05, True)):
                p = (at * Location((x + (hole + off) * c, y + (hole + off) * q, z))).position
                assert femur.solid.is_inside(p) == inside, (x, y, z, k, off)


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


def test_plug_window_is_closed_below_by_the_bar(femur):
    """Bar A (the owner's choice, 2026-12-04, from the neck study): the knee's bus-plug window is cut at its nominal
    BUS_PLUG_WINDOW, 9 x 24 mm about the plug (z +-12), open to both faces of the arm, its four corners rounded at
    FEMUR_PLUG_WINDOW_R (2 mm: the joint-fits design, 2026-12-29), and a FEMUR_PLUG_BAR_T bar closes it below, the arm's
    full thickness from the window's one side to the other, so the neck has a bottom chord. Reopen the window below and
    this fails."""
    seat = femur_mod.belly_seat()
    x0, x1 = seat.stops[1], seat.stops[1] + P.BUS_PLUG_WINDOW[0]
    z_bar = seat.z_under + P.FEMUR_PLUG_BAR_T
    assert P.FEMUR_PLUG_BAR_T == pytest.approx(3.5) and z_bar == pytest.approx(-P.BUS_PLUG_WINDOW[1] / 2)
    assert (x0, x1) == pytest.approx((101.45, 110.45)) and (seat.arm_y, seat.out_y) == pytest.approx((17.5, 24.5))

    def solid(*box):
        common = femur.solid & femur_mod._box(*box)
        return 0.0 if common is None else common.volume
    bar = (x1 - x0) * (seat.out_y - seat.arm_y) * P.FEMUR_PLUG_BAR_T
    assert solid(x0, x1, seat.arm_y, seat.out_y, seat.z_under, z_bar) == pytest.approx(bar, rel=1e-6)   # the bar
    r = P.FEMUR_PLUG_WINDOW_R
    corners = 4 * (1 - math.pi / 4) * r ** 2 * (seat.out_y - seat.arm_y)         # what the rounded corners leave
    assert r == 2.0
    assert solid(x0, x1, seat.arm_y - 0.5, seat.out_y + 0.5, z_bar, -z_bar) == pytest.approx(corners, rel=1e-6)
    for x in (x0 + r, (x0 + x1) / 2, x1 - r):
        for y in (seat.arm_y + 0.1, seat.out_y - 0.1):
            assert femur.solid.is_inside(Vector(x, y, z_bar - 0.1))
            assert not femur.solid.is_inside(Vector(x, y, z_bar + 0.1))
            assert not femur.solid.is_inside(Vector(x, y, -z_bar - 0.1))
    for x in (x0 - 0.1, x1 + 0.1):                     # the window's ends, the arm beside them (above the lead groove)
        assert femur.solid.is_inside(Vector(x, (seat.arm_y + seat.out_y) / 2, -z_bar - 1.0))


def test_bus_lead_tie_slots_through_the_top_flange(femur):
    """R28: the knee lead runs along the femur's top face, tied through FEMUR_TIE_SLOT pairs in the
    top flange at FEMUR_TIE_SLOTS (into the channel's bays, clear of the ribs). The web has no cable hole: its truss
    windows (the leg redesign's Task 4) are lightening, the lead passes none of them."""
    slot_w, slot_h, off = P.FEMUR_TIE_SLOT
    ribs = [(x, x + P.MIN_WALL) for x in P.FEMUR_RIBS]
    for x in P.FEMUR_TIE_SLOTS:
        assert P.FEMUR_HIP_BOX_END <= x - slot_w / 2 and all(x + slot_w / 2 <= r0 or x - slot_w / 2 >= r1
                                                            for r0, r1 in ribs)
        for s in (-1, 1):
            for z in (P.FEMUR_HALF_H - 0.2, P.FEMUR_HALF_H - P.MIN_WALL + 0.2):
                assert not femur.solid.is_inside(Vector(x, s * off, z)), (x, s, z)
            assert femur.solid.is_inside(Vector(x + slot_w / 2 + 0.3, s * off, P.FEMUR_HALF_H - 1.0)), (x, s)


def test_knee_cavity_open_below(femur):
    """Nothing spans between the knee plates under the servo (it slides in from +x, the tibia folds there)."""
    assert probe_misses(femur, femur_mod.knee_cavity_probes()) == []


# --- the leg redesign's Task 4: truss web, ring ribs and frames, rounded and chamfered edges ---

def test_web_is_a_warren_truss(femur):
    for (x0, z0), (x1, z1) in femur_mod.web_diagonals():
        assert abs(math.degrees(math.atan2(abs(z1 - z0), abs(x1 - x0))) - 60.0) < 1.0
        for t in (0.25, 0.5, 0.75):
            assert femur.solid.is_inside(Vector(x0 + t * (x1 - x0), WEB_Y, z0 + t * (z1 - z0)))
    nodes = {round(x) for d in femur_mod.web_diagonals() for x, _ in d}
    assert {41, 57, 73} <= nodes


def test_windows_are_open(femur):
    pts = femur_mod.window_points()
    assert len(pts["web"]) >= 3 and len(pts["ribs"]) == len(P.FEMUR_RIBS)
    assert len(pts["hip_walls"]) == 2 and len(pts["hip_sides"]) == 2
    assert not [p for group in pts.values() for p in group if femur.solid.is_inside(p)]
    assert all(abs(p.Y - WEB_Y) < P.MIN_WALL / 2 for p in pts["web"])


def test_tie_slots_clear_of_the_nodes():
    reach = P.FEMUR_TIE_SLOT[0] / 2 + P.FEMUR_WEB_DIAG_W / (2 * math.sin(math.radians(60)))  # slot + diagonal's foot
    for x in P.FEMUR_TIE_SLOTS:
        assert min(abs(x - n) for n in P.FEMUR_WEB_NODES_TOP) >= reach


def test_ribs_are_rings_that_reach_the_flange(femur):
    y_mid = sum(_beam_faces()) / 2
    for x in P.FEMUR_RIBS:                               # a frame round the window, fused to the bottom flange
        assert femur.solid.is_inside(Vector(x + P.MIN_WALL / 2, y_mid, P.FEMUR_HALF_H - P.MIN_WALL - 1.0))
        assert femur.solid.is_inside(Vector(x + 0.2, y_mid, femur_mod.underside_z(x + 0.2) + P.MIN_WALL + 0.05))


def test_web_shear_stiffness_in_the_tables():
    x0, x1, ga = femur_mod.web_ga()
    k = math.sin(math.radians(60)) ** 2 * math.cos(math.radians(60))
    assert ga == pytest.approx(P.LEG_E * P.FEMUR_WEB_DIAG_W * P.MIN_WALL * k)
    rows = stiffness.link_tables()["femur"]
    assert all((r.ga == ga) == (x0 <= r.s < x1) for r in rows)


def test_edges_rounded_and_chamfered(femur):
    x = 60.0
    zb = femur_mod.underside_z(x)
    for y, inward in ((min(_beam_faces()), 1.0), (max(_beam_faces()), -1.0)):
        assert not femur.solid.is_inside(Vector(x, y + inward * 0.4, zb + 0.4))           # R FEMUR_EDGE_R
        assert femur.solid.is_inside(Vector(x, y + inward * (P.FEMUR_EDGE_R + 0.5), zb + 0.4))
        assert not femur.solid.is_inside(Vector(x, y + inward * 0.3, P.FEMUR_HALF_H - 0.3))  # bed-side chamfer


def test_prints_without_supports_or_long_bridges(femur):
    assert overhangs(femur, bridge=P.PRINT_BRIDGE_MAX) == []


def _stl_edges(solid, tolerance: float, path) -> Counter:
    """How many triangles share each edge of the solid's (binary) STL at `tolerance`, its vertices merged at 1e-4 mm
    (the final review's rv_manifold)."""
    export_stl(solid, str(path), tolerance=tolerance)
    data = path.read_bytes()
    n = int(np.frombuffer(data[80:84], np.uint32)[0])
    record = np.dtype([("n", "<f4", 3), ("v", "<f4", (3, 3)), ("a", "<u2")])
    keys = np.round(np.frombuffer(data[84:84 + 50 * n], dtype=record)["v"].astype(float) / 1e-4).astype(np.int64)
    edges: Counter = Counter()
    for a, b, c in (tuple(map(tuple, t)) for t in keys):
        edges.update(tuple(sorted(e)) for e in ((a, b), (b, c), (c, a)))
    return edges


@pytest.mark.parametrize("tolerance", (0.1, 0.01))
def test_no_knife_edges(femur, tolerance, tmp_path):
    """The final review (F2): every edge of the femur's tessellation is shared by exactly two triangles. A knife edge,
    two bodies of the solid meeting on a line (shared by four), reads as non-manifold in a slicer: the hip cheeks'
    side windows ended on the bridge wall's hollow face (x 24), so the cheek past each window met the wall on a line;
    they end FEMUR_SIDE_WINDOW_GAP short of it. A copy is meshed: the cached solid keeps the meshes other tests leave
    on it (the overhang scan's), which a coarser export only adds to, cracked (cad.arm's shadow meshes do the same).
    The build writes STEP, which a slicer meshes afresh."""
    edges = _stl_edges(copy.deepcopy(femur.solid), tolerance, tmp_path / "femur.stl")
    assert {e: n for e, n in edges.items() if n != 2} == {}
    assert len(edges) > 10000


def test_femur_is_lighter():
    assert mass_report.part_mass_g("femur") <= 100.0                   # spec 7.1: 110.6 g -> about 97 g


def test_lc_rows_still_pass_with_the_windows():
    rows = {r.name: r for r in checks.stiffness_checks()}
    assert rows[checks.LC2_STRENGTH_ROW].ok and rows[checks.LC3_STRENGTH_ROW].ok




# --- the leg redesign's Task 7 (spec s7.1, R48): crush ribs on the knee servo ---

@needs_servo_step
def test_knee_ribs_grip_the_servo():
    assert femur_mod.rib_problems() == []
    ribs = femur_mod.knee_ribs()
    assert len(ribs) == len(P.KNEE_RIB_X) + len(P.KNEE_ARM_RIB_X)     # the top flange's now; the plate's in Task 10
    assert all(r.plane.origin.X < 107.5 for r in ribs)                # none at the output end: the hub slot on (7.1)


def test_knee_ribs_fused_on_and_left_out_of_the_fits(femur):
    """Each rib runs from its lead-in at the +x end (the servo enters from +x), its plane SERVO_CLEAR off the STS3215
    STEP's housing face (0.05 into the top flange), and is fused on; without_ribs is the femur before that fuse, which
    fuses on the belly plate ear's ribs too (femur.belly_ribs, test_belly_plate.py)."""
    bare, extra = femur_mod.without_ribs(), 0.0
    for r in femur_mod.knee_ribs():
        rib = crush_rib.solid(r)
        assert tuple(r.plane.x_dir) == pytest.approx((-1, 0, 0)) and tuple(r.plane.z_dir) == pytest.approx((0, 0, -1))
        assert r.plane.origin.Z == pytest.approx(P.ARM_PAN_HOUSING[1] + P.SERVO_CLEAR)
        assert r.length == P.KNEE_RIB_L and r.plane.origin.X - r.length / 2 in P.KNEE_RIB_X
        assert hits(femur.solid, rib) == pytest.approx(rib.volume, rel=1e-3)
        assert 0 < hits(bare, rib) < 0.5 * rib.volume                  # its root in the flange, not floating
        extra += rib.volume - hits(bare, rib)
    assert extra > 0
    for r in femur_mod.belly_ribs():
        rib = crush_rib.solid(r)
        assert hits(femur.solid, rib) == pytest.approx(rib.volume, rel=1e-3)
        extra += rib.volume - hits(bare, rib)
    assert femur.solid.volume - bare.volume == pytest.approx(extra, rel=1e-3)


def test_no_arm_side_ribs(monkeypatch):
    """KNEE_ARM_RIB_X is empty (its comment): a y rib on the arm's face would print lying down, over
    PRINT_OVERHANG_DEG, and the far-end case-screw pads already hold the housing's back."""
    assert P.KNEE_ARM_RIB_X == ()
    monkeypatch.setattr(P, "KNEE_ARM_RIB_X", (96.0,))
    with pytest.raises(ValueError, match="KNEE_ARM_RIB_X"):
        femur_mod.knee_ribs()


@needs_servo_step
def test_knee_rib_row(monkeypatch):
    row = checks.knee_rib_row()
    assert row.name == checks.KNEE_RIB_ROW and row.hard and row.ok
    monkeypatch.setattr(femur_mod, "rib_problems", lambda: ["femur top x 90: 0.000 mm^3 in the servo"])
    row = checks.knee_rib_row()
    assert not row.ok and "femur top x 90" in row.value


def test_knee_rib_row_names_a_missing_step(monkeypatch):
    """The ribs are set against the STS3215 STEP's measured housing (femur.knee_ribs): without it, the datasheet box
    standing in, the row fails naming the file, not the ribs."""
    load = vendor_parts.load
    monkeypatch.setattr(vendor_parts, "load", lambda name: dataclasses.replace(load(name), from_step=False))
    row = checks.knee_rib_row()
    assert row.name == checks.KNEE_RIB_ROW and row.hard and not row.ok
    assert "cad/vendor/STS3215_03a.step" in row.value and "femur top" not in row.value


def test_housing_zone_is_the_knee_box():
    """The knee servo's housing counts in the femur's torsion from the far-end wall's servo-side face to the knee."""
    assert femur_mod.housing_zone() == (pytest.approx(84.5), P.FEMUR_LEN)
