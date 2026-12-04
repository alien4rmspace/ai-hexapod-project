"""The leg redesign's Task 10 (spec s7.1, R48's locating floor): the belly plate closing the femur's knee box. The
user's choice (a), as ruled: one M3 heat-set insert in the arm and a hinge lip in a groove along the plate wall, the
plate locked along x by its ear's ends in the arm's rebate and its lip's ends in the stopped groove."""
import dataclasses
import math

import pytest
from build123d import Vector

from cad import build, checks, leg, mass_report, paths, stiffness, vendor_parts
from cad import params as P
from cad.build import fastener_bom
from cad.part import first_layer_area, overhangs, probe_misses
from cad.parts import PART_COUNTS, build_all
from cad.parts import belly_plate, crush_rib, femur as femur_mod, tibia as tibia_mod
from hexapod.config import LEG_NAMES

needs_servo_step = pytest.mark.skipif(not vendor_parts.load("sts3215").from_step,
                                      reason="cad/vendor/STS3215_03a.step isn't here")


# --- the brief's tests (Step 2) ---

def test_plate_sits_under_the_servo_inside_the_flank_strip():
    bb = belly_plate.build().solid.bounding_box()
    assert bb.min.Z == pytest.approx(P.BELLY_PLATE_Z, abs=0.05) and bb.min.Z >= -P.FEMUR_HALF_H
    assert P.BELLY_PLATE_X[0] - 0.01 <= bb.min.X and bb.max.X <= P.BELLY_PLATE_X[1] + 0.01


def test_plate_keeps_the_knee_end_clear():
    solid = femur_mod.link_solid()
    assert all(solid.is_inside(p.point) == p.inside for p in femur_mod.knee_cavity_probes())


@needs_servo_step
def test_plate_fits_with_the_servo_and_the_tibia():
    servo = vendor_parts.load("sts3215").solid.moved(femur_mod.build().datums["tibia_servo"])
    assert paths.hits(belly_plate.build().solid, servo) == pytest.approx(
        sum(crush_rib.designed_crush(r) for r in belly_plate.ribs()), rel=0.1)
    assert tibia_mod.femur_end_overlaps(P.TIBIA_FOLD_DEG) == []


def test_plate_rides_with_the_femur():                                # Review Focus 3
    assert [label for label, _ in leg.link_solids()["femur"]][-1] == "belly_plate"


def test_plate_fixings_reachable_with_the_tibia_on():                  # Review Focus 1
    ok = [any(paths.hits(path, tibia_mod.knee_posed(tibia_mod.link_solid(), k)) < P.CLEAR_VOL
              for k in range(int(P.KNEE_RANGE_DEG[0]), int(P.KNEE_RANGE_DEG[1]) + 1, 10))
          for path in belly_plate.fixing_paths()]
    assert ok and all(ok)


def test_plate_prints_flat_and_is_light():
    part = belly_plate.build()
    assert first_layer_area(part) >= P.PRINT_FIRST_LAYER_MIN and overhangs(part) == []
    assert mass_report.part_mass_g("belly_plate") <= 6.0               # spec 7.1: about 4 g


def test_lc2_target_with_the_housing():
    lat = {r.case.stance: r.lateral_mm for r in stiffness.case_results(True) if r.case.kind == "LC2"}
    assert max(lat.values()) <= P.LATERAL_DEFLECTION_TARGET           # spec 8: 1.41 / 1.48


def test_lc2_without_the_housing_beats_today():                        # Review Focus 2
    lat = {r.case.stance: r.lateral_mm for r in stiffness.case_results(False) if r.case.kind == "LC2"}
    assert lat["walk"] < 6.07 and lat["low"] < 5.38                    # spec 8: 3.85 / 3.63


# --- the part ---

def test_part_registry_and_print_pose():
    part = belly_plate.build()
    assert PART_COUNTS["belly_plate"] == 6 and build_all()["belly_plate"] is part
    assert (part.name, part.material, part.print_class) == ("belly_plate", "PETG", "link")
    assert part.solid.moved(part.print_location).bounding_box().min.Z == pytest.approx(0.0, abs=1e-6)
    assert tuple(part.print_location.orientation) == pytest.approx((0, 0, 0))   # not turned: outer face down, ribs up


def test_plate_top_lies_servo_clear_under_the_housing():
    seat = femur_mod.belly_seat()
    assert P.BELLY_PLATE_Z + P.BELLY_PLATE_T == pytest.approx(seat.z_top)
    assert seat.z_top == pytest.approx(-(P.ARM_PAN_HOUSING[1] + P.SERVO_CLEAR))
    assert P.BELLY_PLATE_Z == pytest.approx(-P.FEMUR_KNEE_UNDER - 0.4)          # 0.4 below the knee box (s7.1)


@needs_servo_step
def test_plate_ribs_oppose_the_top_flanges():
    """One rib at each KNEE_RIB_X on the plate's top, its plane placed from the knee servo's datum, SERVO_CLEAR off the
    STEP's housing face (its top face), standing up (+z), so it prints upright: no skew."""
    part, ribs = belly_plate.build(), belly_plate.ribs()
    assert sorted(r.plane.origin.X - r.length / 2 for r in ribs) == pytest.approx(sorted(P.KNEE_RIB_X))
    for r in ribs:
        assert tuple(r.plane.z_dir) == pytest.approx((0, 0, 1)) and tuple(r.plane.x_dir) == pytest.approx((-1, 0, 0))
        assert r.plane.origin.Z == pytest.approx(-(P.ARM_PAN_HOUSING[1] + P.SERVO_CLEAR)) and r.skew == 0.0
        assert r.plane.origin.Y == pytest.approx(femur_mod.knee_ribs()[0].plane.origin.Y)   # the housing's mid-height
        rib = crush_rib.solid(r)
        assert paths.hits(part.solid, rib) == pytest.approx(rib.volume, rel=1e-3)     # fused on
    assert belly_plate.fit_problems() == []


# --- the fixing (rulings 1 to 4) ---

def test_one_insert_in_the_arm_between_the_counterbore_and_the_window():
    """Ruling 1: one M3 heat-set insert, HEAT_SET_INSERT_D across, 4.0 mm in x to the arm-side lower case-screw
    counterbore and to the plug window, the arm's mid-line in y (1.5 mm each side, a named thin-wall exception), its
    hole HEAT_SET_INSERT_DEPTH deep from the rebate's ceiling, MIN_WALL under the knee lead groove's ceiling."""
    seat, femur = femur_mod.belly_seat(), femur_mod.build()
    x, y = seat.insert
    r = P.HEAT_SET_INSERT_D / 2
    assert (x, y) == pytest.approx((95.45, 21.0))
    assert x - r - 89.45 == pytest.approx(4.0) and 101.45 - (x + r) == pytest.approx(4.0)
    assert y - r - seat.arm_y == pytest.approx(1.5) and seat.out_y - (y + r) == pytest.approx(1.5)
    assert P.HEAT_SET_INSERT_L == 4.0 and P.HEAT_SET_INSERT_DEPTH > P.HEAT_SET_INSERT_L
    groove_ceiling = -P.BUS_CABLE_W / 2 - P.FEMUR_GROOVE_CHAMFER
    assert groove_ceiling - (seat.z_top + P.HEAT_SET_INSERT_DEPTH) >= P.MIN_WALL
    assert probe_misses(femur, femur_mod.insert_probes()) == []
    assert femur.inserts == 1 and "belly_insert" in femur.datums


def test_screw_is_the_shortest_that_engages_the_insert():
    """Ruling 4: the head counterbored BELLY_SCREW_CBORE into the plate, its outer face at z -17; the screw the
    shortest stocked M3 that engages M3_D of the insert, its tip short of the hole's end."""
    seat, part = femur_mod.belly_seat(), belly_plate.build()
    head = P.BELLY_PLATE_Z + P.BELLY_SCREW_CBORE                      # the head's seat
    assert head - P.M3_HEAD_H == pytest.approx(-17.0)
    (n,) = part.screws
    assert n == belly_plate.screw_length() == 5
    assert head + n - seat.z_top >= P.M3_D and head + n < seat.z_top + P.HEAT_SET_INSERT_DEPTH
    assert n == min(m for m in P.M3_LENGTHS if head + m - seat.z_top >= P.M3_D)
    x, y = seat.insert
    assert not part.solid.is_inside(Vector(x, y, P.BELLY_PLATE_Z + 0.2))          # the counterbore
    assert not part.solid.is_inside(Vector(x, y, seat.z_top - 0.2))              # the clearance hole
    assert part.solid.is_inside(Vector(x + (P.M3_CLEAR / 2 + P.M3_HEAD_D / 2) / 2, y, seat.z_top - 0.2))


def test_ear_fills_the_rebate_and_locks_along_x():
    """Ruling 2: the ear fills the arm's rebate (2.6 mm, up to the plate's top) less FIT_SLIP, its outer face 0.4 below
    the arm; arm stands at both of the rebate's ends, so the ear's ends lock the plate along x."""
    seat, femur, plate = femur_mod.belly_seat(), femur_mod.build().solid, belly_plate.build().solid
    (x0, x1), c, y = seat.rebate, P.FIT_SLIP / 2, (seat.arm_y + seat.out_y) / 2
    assert seat.z_top - seat.z_under == pytest.approx(2.6) and x1 - x0 == pytest.approx(2 * P.BELLY_EAR_HALF)
    z = seat.z_under + 0.3
    assert femur.is_inside(Vector(x0 - 0.2, y, z)) and femur.is_inside(Vector(x1 + 0.2, y, z))    # the stops
    assert not femur.is_inside(Vector((x0 + x1) / 2 + 2.5, y, z))                               # the rebate
    assert plate.is_inside(Vector(x0 + c + 0.1, y, z)) and plate.is_inside(Vector(x1 - c - 0.1, y, z))
    assert not plate.is_inside(Vector(x0 + c - 0.05, y, z)) and not plate.is_inside(Vector(x1 - c + 0.05, y, z))
    assert plate.is_inside(Vector(x1 - c - 0.1, seat.out_y - 0.1, P.BELLY_PLATE_Z + 0.1))      # square, flush
    assert x1 + 2.3 == pytest.approx(101.45)                         # the stop before the plug window


def test_lip_in_a_stopped_groove_locks_along_x():
    """Ruling 3: the lip runs in the BELLY_GROOVE_D groove along the plate wall's inner face from the far-end wall to
    BELLY_GROOVE_END_X, stopped at both ends (the far-end wall, 1.5 mm of wall before the hub slot)."""
    seat, femur, plate = femur_mod.belly_seat(), femur_mod.build().solid, belly_plate.build().solid
    c, y = P.FIT_SLIP / 2, seat.wall_y - P.BELLY_GROOVE_D / 2
    z = seat.groove_top - P.BELLY_LIP_PLAY - 0.15                    # under the lip's top
    assert (seat.x0, seat.x1) == pytest.approx((84.5, 106.0))
    assert not femur.is_inside(Vector(95.0, y, z)) and plate.is_inside(Vector(95.0, y, z))
    assert femur.is_inside(Vector(seat.x0 - 0.2, y, z)) and femur.is_inside(Vector(seat.x1 + 0.2, y, z))
    assert plate.is_inside(Vector(seat.x0 + c + 0.1, y, z)) and plate.is_inside(Vector(seat.x1 - c - 0.1, y, z))
    assert not plate.is_inside(Vector(seat.x1 - c + 0.05, y, z))
    hub_slot = P.FEMUR_LEN - femur_mod.pitch_stack(P.STS3215_GEOM).plate_hole_d / 2
    assert hub_slot - seat.x1 == pytest.approx(1.5)


@pytest.mark.parametrize("x", (88.0, 104.0))
def test_groove_and_lip_print_at_45(x):
    """The hinge line (y + z = seat.hinge) is the groove's lower face and the lip's, and the plate's bed chamfer on its
    -y edge: PRINT_OVERHANG_DEG from vertical in both parts' print poses (the femur upside down, the plate as built),
    the groove's top flat facing up in the femur's print; neither part's overhang scan finds a face."""
    seat, femur, plate = femur_mod.belly_seat(), femur_mod.build().solid, belly_plate.build().solid
    n = 0.15 / math.sqrt(2)
    for y in (seat.wall_y - 0.2, seat.wall_y - 0.8):                  # across the groove's lower face
        z = seat.hinge - y
        assert femur.is_inside(Vector(x, y - n, z - n)) and not femur.is_inside(Vector(x, y + n, z + n))
    c = P.FIT_SLIP / 2
    for y in (seat.wall_y + c - 0.2, seat.wall_y + c + 0.5):          # the lip's lower face and the chamfer under it
        z = seat.hinge - y
        assert plate.is_inside(Vector(x, y + n, z + n)) and not plate.is_inside(Vector(x, y - n, z - n))
    assert overhangs(belly_plate.build()) == []
    assert overhangs(femur_mod.build(), bridge=P.PRINT_BRIDGE_MAX) == []


def test_plate_seats_and_swings_in_on_its_lip():
    """Seated, the plate shares nothing with the femur; lip first, tilted BELLY_SWING_DEG, it swings up into its seat
    about the hinge (the groove's mouth) clear of the femur all the way."""
    assert paths.hits(belly_plate.build().solid, femur_mod.build().solid) < P.CLEAR_VOL
    assert belly_plate.swing_overlaps() == []


def test_bom_one_insert_and_one_screw_per_leg():
    parts = build_all()
    screws, _ = fastener_bom(parts)
    legs = len(LEG_NAMES)
    assert parts["femur"].inserts == 1 and build.insert_count(parts) == legs
    assert parts["belly_plate"].screws == [5] and screws[5] == legs
    text = build.bom_markdown(parts)
    assert f"| M3 x 5 | {legs} | belly_plate {legs} |" in text
    assert f"| M3 heat-set insert (M3 x {P.HEAT_SET_INSERT_L:g}) | {legs} | femur {legs} |" in text


# --- the link (ruling 6) and the rows (ruling 5) ---

def test_sections_take_the_plate_over_the_anchored_span_only():
    seat, solid = femur_mod.belly_seat(), femur_mod.link_solid()
    z = P.BELLY_PLATE_Z + P.BELLY_PLATE_T / 2
    assert stiffness._link_solid("femur") is solid
    assert solid.is_inside(Vector(90.0, 0.0, z)) and solid.is_inside(Vector(seat.x1 - 0.5, 0.0, z))
    assert not solid.is_inside(Vector(seat.x1 + 0.5, 0.0, z)) and not femur_mod.without_ribs().is_inside(
        Vector(90.0, 0.0, z))
    assert solid.is_inside(Vector(seat.x0 + 0.05, seat.wall_y + 0.05, z))     # fits closed: fused to the walls
    assert solid.is_inside(Vector(seat.x1 - 0.5, seat.wall_y - 0.5, seat.groove_top - 0.05))
    assert solid.is_valid


def test_plate_row():
    r = belly_plate.retention()
    assert r.edge_n == pytest.approx(r.shear_flow * (r.span[1] - r.span[0]))
    assert r.shear_flow == pytest.approx(r.torque / (2 * r.area))
    assert r.ear_mpa == pytest.approx(r.edge_n / r.ear_mm2) and r.lip_mpa == pytest.approx(r.edge_n / r.lip_mm2)
    assert r.friction_n == pytest.approx(P.BELLY_SCREW_PRELOAD_N * P.BELLY_FRICTION)
    row = checks.plate_row()
    assert row.name == checks.PLATE_ROW == "belly plate: retention at LC3" and not row.hard
    assert row.ok == (max(r.ear_mpa, r.lip_mpa) <= r.allowable)
    assert f"{r.edge_n:.1f} N" in row.value and "isn't anchored" in row.value and "neck" in row.value
    assert checks.PLATE_ROW in {x.name for x in checks.stiffness_checks()}


@needs_servo_step
def test_plate_fit_row():
    row = checks.belly_fit_row()
    assert row.name == checks.BELLY_FIT_ROW and row.hard and row.ok, row.value
    assert row.name in {x.name for x in checks.fit_checks()}


def test_plate_fit_row_names_a_missing_step(monkeypatch):
    load = vendor_parts.load
    monkeypatch.setattr(vendor_parts, "load", lambda name: dataclasses.replace(load(name), from_step=False))
    row = checks.belly_fit_row()
    assert row.name == checks.BELLY_FIT_ROW and row.hard and not row.ok
    assert "cad/vendor/STS3215_03a.step" in row.value
