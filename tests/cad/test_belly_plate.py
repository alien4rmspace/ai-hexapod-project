"""The leg redesign's Task 10 (spec s7.1, R48's locating floor): the belly plate closing the femur's knee box. The
user's choice (a), as ruled: one M3 heat-set insert in the arm and a hinge lip in a groove along the plate wall, the
plate locked along x without play by its ear's ends in the arm's rebate (crush ribs) and its lip's ends in the stopped
groove (line to line). Fix round 1: the lip's keys, the ear's ribs, the M3 x 6, the user's 5 mm inserts, PLATE_ROW's
load path and the plate-span sensitivity."""
import dataclasses
import math

import pytest
from build123d import Vector

from cad import arm, build, checks, leg, mass_report, paths, so101, stiffness, vendor_parts
from cad import params as P
from cad.build import fastener_bom
from cad.part import first_layer_area, overhangs, probe_misses
from cad.parts import PART_COUNTS, build_all
from cad.parts import belly_plate, crush_rib, femur as femur_mod, tibia as tibia_mod
from hexapod.config import LEG_NAMES

needs_servo_step = pytest.mark.skipif(not vendor_parts.load("sts3215").from_step,
                                      reason="cad/vendor/STS3215_03a.step isn't here")
needs_arm_steps = pytest.mark.skipif(not so101.official_steps_present(), reason=arm.official_steps_missing())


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
    assert max(lat.values()) <= P.LATERAL_DEFLECTION_TARGET           # spec 8: 1.41 / 1.48; R67: 2.47 / 2.48


def test_lc2_without_the_housing():                                     # Review Focus 2
    """Spec 8's fallback, the ribs loose: at 180 mm it beat the one-piece leg's 6.07 / 5.38 mm. The 210 mm tibia (R67)
    reads 6.30 / 5.74, over that bar, which was the old leg at 180 mm; approach A accepts the longer leg's sideways sag.
    Pinned here, so a change that adds to it shows."""
    lat = {r.case.stance: r.lateral_mm for r in stiffness.case_results(False) if r.case.kind == "LC2"}
    assert lat["walk"] < 6.35 and lat["low"] < 5.8                     # spec 8: 3.85 / 3.63


# --- the part ---

def test_part_registry_and_print_pose():
    part = belly_plate.build()
    assert PART_COUNTS["belly_plate"] == 6 and build_all()["belly_plate"] is part
    assert (part.name, part.material, part.print_class) == ("belly_plate", P.LEG_MATERIAL, "link")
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
    """Ruling 1 and the user's parts list: one M3 heat-set insert, 5 mm across and 4 mm long (HEAT_SET_INSERT_OD, _L),
    in a HEAT_SET_INSERT_D hole (the user's coupon: 4.5), 3.5 mm of arm in x from its outside to the arm-side lower
    case-screw counterbore and to the plug window; the link's skin (5 walls x PRINT_LINE_W = 2.1 mm, a named thin-wall
    exception) outside it in y on the arm's outer face and on a boss off the arm's servo-side face, which keeps
    SERVO_CLEAR off the STS3215's back; the hole HEAT_SET_INSERT_DEPTH deep from the rebate's ceiling, MIN_WALL under
    the knee lead groove's ceiling."""
    seat, femur = femur_mod.belly_seat(), femur_mod.build()
    x, y = seat.insert
    r = P.HEAT_SET_INSERT_OD / 2
    assert (P.HEAT_SET_INSERT_OD, P.HEAT_SET_INSERT_L, P.HEAT_SET_INSERT_D) == (5.0, 4.0, 4.5)
    assert seat.skin == pytest.approx(2.1) and (x, y) == pytest.approx((95.45, 19.9))
    assert x - r - 89.45 == pytest.approx(3.5) and 101.45 - (x + r) == pytest.approx(3.5)
    assert seat.out_y - (y + r) == pytest.approx(seat.skin) and y - r - seat.boss_y == pytest.approx(seat.skin)
    assert seat.boss_y == pytest.approx(15.3) and seat.arm_y - seat.boss_y == pytest.approx(2.2)
    z = seat.z_top + P.HEAT_SET_INSERT_L / 2
    for dx in (-r - seat.skin + 0.2, 0.0, r + seat.skin - 0.2):        # the boss along the insert's x
        assert femur.solid.is_inside(Vector(x + dx, seat.boss_y + 0.2, z))
    assert not femur.solid.is_inside(Vector(x + r + seat.skin + 0.2, seat.boss_y + 0.2, z))   # and no further to +x
    assert x - r - seat.skin < seat.pad[1]                             # to -x it runs into the case-screw pad
    servo = vendor_parts.load("sts3215").solid.moved(femur.datums["tibia_servo"])
    boss = femur_mod._box(x - r - seat.skin, x + r + seat.skin, seat.boss_y - P.SERVO_CLEAR, seat.arm_y, seat.z_top,
                          seat.z_top + P.HEAT_SET_INSERT_DEPTH + seat.arm_y - seat.boss_y)
    assert paths.hits(boss, servo) == 0.0                              # SERVO_CLEAR off the housing's back
    assert P.HEAT_SET_INSERT_DEPTH > P.HEAT_SET_INSERT_L
    groove_ceiling = -P.BUS_CABLE_W / 2 - P.FEMUR_GROOVE_CHAMFER
    assert groove_ceiling - (seat.z_top + P.HEAT_SET_INSERT_DEPTH) >= P.MIN_WALL
    assert probe_misses(femur, femur_mod.insert_probes()) == []
    assert femur.inserts == 1 and "belly_insert" in femur.datums


def test_screw_is_the_shortest_that_engages_the_insert():
    """Ruling 4 and the user's parts list (M3 socket screws 6 to 25 mm): the head counterbored BELLY_SCREW_CBORE (0.9)
    into the plate, its outer face at z -18; the screw the shortest stocked M3 that engages M3_D of the insert, its tip
    short of the hole's end: M3 x 6, 3.9 mm in the insert."""
    seat, part = femur_mod.belly_seat(), belly_plate.build()
    head = P.BELLY_PLATE_Z + P.BELLY_SCREW_CBORE                      # the head's seat
    assert P.BELLY_SCREW_CBORE == 0.9 and head - P.M3_HEAD_H == pytest.approx(-18.0)
    assert min(P.M3_LENGTHS) == 6
    (n,) = part.screws
    assert n == belly_plate.screw_length() == 6
    assert head + n - seat.z_top == pytest.approx(3.9) and seat.z_top + P.HEAT_SET_INSERT_DEPTH - (head + n) == \
        pytest.approx(0.6)
    assert head + n - seat.z_top >= P.M3_D and head + n < seat.z_top + P.HEAT_SET_INSERT_DEPTH
    assert n == min(m for m in P.M3_LENGTHS if head + m - seat.z_top >= P.M3_D)
    x, y = seat.insert
    assert not part.solid.is_inside(Vector(x, y, P.BELLY_PLATE_Z + 0.2))          # the counterbore
    assert not part.solid.is_inside(Vector(x, y, seat.z_top - 0.2))              # the clearance hole
    assert part.solid.is_inside(Vector(x + (P.M3_CLEAR / 2 + P.M3_HEAD_D / 2) / 2, y, seat.z_top - 0.2))


def test_ear_fills_the_rebate_and_locks_along_x():
    """Ruling 2: the ear fills the arm's rebate (2.6 mm, up to the plate's top) less FIT_SLIP, its outer face 0.4 below
    the arm; arm stands at both of the rebate's ends, so the ear's ends lock the plate along x. Fix round 1: two crush
    ribs (G1) on each of the rebate's end faces, at the arm's quarter widths, stand across the ear's FIT_SLIP / 2 and
    crush its ends, as designed, so the ear is held without play; upright in the femur's print, their lead-ins at the
    arm's underside, where the ear swings in. Task 12: they crush BELLY_EAR_CRUSH (0.1), half of FIT_CRUSH, for the
    rebate's +x stop (PLATE_ROW), still standing across the ear's FIT_SLIP / 2 into it."""
    seat, femur, plate = femur_mod.belly_seat(), femur_mod.build().solid, belly_plate.build().solid
    (x0, x1), c, y = seat.rebate, P.FIT_SLIP / 2, (seat.arm_y + seat.out_y) / 2
    assert seat.z_top - seat.z_under == pytest.approx(2.6) and x1 - x0 == pytest.approx(2 * P.BELLY_EAR_HALF)
    z = seat.z_under + 0.3
    assert femur.is_inside(Vector(x0 - 0.2, y, z)) and femur.is_inside(Vector(x1 + 0.2, y, z))    # the stops
    assert not femur.is_inside(Vector((x0 + x1) / 2 + 2.5, y, z))                               # the rebate
    assert plate.is_inside(Vector(x0 + c + 0.1, y, z)) and plate.is_inside(Vector(x1 - c - 0.1, y, z))
    assert not plate.is_inside(Vector(x0 + c - 0.05, y, z)) and not plate.is_inside(Vector(x1 - c + 0.05, y, z))
    assert plate.is_inside(Vector(x1 - c - 0.1, seat.out_y - 0.1, P.BELLY_PLATE_Z + 0.1))      # square, flush
    assert x1 + 2.3 == pytest.approx(101.45) == seat.stops[1]         # the stop before the plug window
    ribs = femur_mod.belly_ribs()
    q = (seat.out_y - seat.arm_y) / 4
    assert sorted((r.plane.origin.X, r.plane.origin.Y) for r in ribs) == pytest.approx(
        [(x0, seat.arm_y + q), (x0, seat.out_y - q), (x1, seat.arm_y + q), (x1, seat.out_y - q)])
    for r in ribs:
        assert r.gap == c and r.length == pytest.approx(seat.z_top - seat.z_under) and r.skew == 0.0
        assert r.crush == P.BELLY_EAR_CRUSH == 0.1
        assert crush_rib.solid(r).bounding_box().size.X == pytest.approx(c + 0.1)                # its apex
        assert r.plane.origin.Z == pytest.approx(seat.z_under) and tuple(r.plane.x_dir) == pytest.approx((0, 0, 1))
        assert paths.hits(crush_rib.solid(r), plate) == pytest.approx(crush_rib.designed_crush(r), rel=0.01)
        assert paths.hits(crush_rib.solid(r), femur) == pytest.approx(crush_rib.solid(r).volume, rel=1e-3)  # fused on
    assert crush_rib.crush_problems(ribs, plate, femur) == []


def test_lip_in_a_stopped_groove_locks_along_x():
    """Ruling 3: the lip runs in the BELLY_GROOVE_D groove along the plate wall's inner face from the far-end wall to
    BELLY_GROOVE_END_X, stopped at both ends (the far-end wall, 1.5 mm of wall before the hub slot). Fix round 1: its
    ends meet the stops line to line (no play), and past the plate-side lower case-screw pad (x 85.75 to 96.25, MIN_WALL
    round its counterbore), at both ends, the groove rises to the plate's top and BELLY_LIP_PLAY over it, so the
    plate's whole edge runs in it there (the keys), FIT_SLIP / 2 off the pad's steps."""
    seat, femur, plate = femur_mod.belly_seat(), femur_mod.build().solid, belly_plate.build().solid
    c, y = P.FIT_SLIP / 2, seat.wall_y - P.BELLY_GROOVE_D / 2
    z = seat.groove_top - P.BELLY_LIP_PLAY - 0.15                    # under the lip's top
    assert (seat.x0, seat.x1) == pytest.approx((84.5, 106.0)) and seat.low == pytest.approx((85.75, 96.25))
    assert seat.key_top == pytest.approx(seat.z_top + P.BELLY_LIP_PLAY)
    assert not femur.is_inside(Vector(95.0, y, z)) and plate.is_inside(Vector(95.0, y, z))
    assert femur.is_inside(Vector(seat.x0 - 0.05, y, z)) and femur.is_inside(Vector(seat.x1 + 0.05, y, z))
    assert plate.is_inside(Vector(seat.x0 + 0.05, y, z)) and plate.is_inside(Vector(seat.x1 - 0.05, y, z))
    assert not plate.is_inside(Vector(seat.x1 + 0.05, y, z)) and not plate.is_inside(Vector(seat.x0 - 0.05, y, z))
    assert not plate.is_inside(Vector(seat.x0 + c / 2, seat.wall_y + c + 0.2, z))   # past its -x end, the lip only
    zk = seat.z_top - 0.1                                            # the keys: the plate's top in the groove
    for xk in (seat.x0 + 0.5, seat.x1 - 0.5):
        assert plate.is_inside(Vector(xk, y, zk)) and not femur.is_inside(Vector(xk, y, zk))
        assert not femur.is_inside(Vector(xk, y, seat.key_top - 0.05)) and femur.is_inside(Vector(xk, y, seat.key_top
                                                                                                    + 0.05))
    for xk, out in ((seat.low[0], -1.0), (seat.low[1], 1.0)):        # beside the pad the groove stays low
        assert femur.is_inside(Vector(xk - out * 0.05, y, zk)) and not femur.is_inside(Vector(xk + out * 0.05, y, zk))
        assert not plate.is_inside(Vector(xk + out * (c - 0.05), y, zk)) and plate.is_inside(Vector(
            xk + out * (c + 0.05), y, zk))
    hub_slot = P.FEMUR_LEN - femur_mod.pitch_stack(P.STS3215_GEOM).plate_hole_d / 2
    assert hub_slot - seat.x1 == pytest.approx(1.5) and seat.stops[0] == pytest.approx(hub_slot)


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
    """Seated, the plate shares nothing with the femur but the ribs on the rebate's ends, which crush its ear by
    design; lip first, tilted BELLY_SWING_DEG, it swings up into its seat about the hinge (the groove's mouth) clear of
    the femur all the way (the keys' top corner rises 0.12 of their BELLY_LIP_PLAY at 10 deg)."""
    plate = belly_plate.build().solid
    assert paths.hits(plate, femur_mod.without_ribs()) < P.CLEAR_VOL
    ribs = femur_mod.belly_ribs()
    assert paths.hits(plate, femur_mod.build().solid) == pytest.approx(
        sum(crush_rib.designed_crush(r) for r in ribs), rel=0.02)
    assert belly_plate.swing_overlaps() == []
    seat = femur_mod.belly_seat()
    corner = (seat.groove_floor + P.FIT_SLIP / 2 - seat.wall_y, seat.z_top - (seat.hinge - seat.wall_y))
    a = math.radians(P.BELLY_SWING_DEG)
    assert -corner[0] * math.sin(a) + corner[1] * math.cos(a) - corner[1] == pytest.approx(0.12, abs=0.005)


def test_plate_goes_on_with_the_tibia_at_the_fitting_knee():
    """The final review (F3): cad/README's step 9 fits the plate with the knee at BELLY_FIT_KNEE_DEG or more, where
    step 8 leaves it: its straight approach from below, its tilt and slide-in and its swing clear the tibia link there
    (belly_plate.tibia_overlaps, in BELLY_FIT_ROW). Folded tighter they don't: at 60 deg the approach meets it (the
    review's rv_swing: 30 to 60 deg hit, at 75 a far approach grazes it)."""
    assert P.BELLY_FIT_KNEE_DEG == 90.0
    assert belly_plate.tibia_overlaps() == []
    assert any("below" in where for where, _ in belly_plate.tibia_overlaps(60.0))


def test_screw_head_clears_the_tibia():
    """The head stands 2.1 mm under the plate (z -18): over KNEE_RANGE_DEG the tibia passes 3.0 mm off it at nearest,
    folded (the idler cheek beside it, knee 28 to 47 deg; 8.0 mm under it at 28 deg)."""
    d, k = belly_plate.head_clearance()
    assert d == pytest.approx(3.0, abs=0.05) and k < 50.0


def test_bom_one_insert_and_one_screw_per_leg():
    parts = build_all()
    screws, _ = fastener_bom(parts)
    legs = len(LEG_NAMES)
    assert parts["femur"].inserts == 1 and build.insert_count(parts) == legs
    assert parts["belly_plate"].screws == [6]
    others = sum(part.screws.count(6) * PART_COUNTS[name] for name, part in parts.items() if name != "belly_plate")
    assert screws[6] == legs + others


@needs_arm_steps
def test_bom_rows_for_the_insert_and_the_screw():
    """The BOM's M3 x 6 and insert rows. The BOM needs the arm's parts cut from the official STEPs too (bom_markdown
    refuses the robot without them), so every printed part is counted here by its build.part_count."""
    parts = {**build_all(), **build.arm_step_parts()}
    screws, _ = fastener_bom(parts)
    legs = len(LEG_NAMES)
    others = sum(part.screws.count(6) * build.part_count(name) for name, part in parts.items() if name != "belly_plate")
    assert screws[6] == legs + others
    text = build.bom_markdown(parts)
    row = next(line for line in text.splitlines() if line.startswith("| M3 x 6 |"))
    assert f"| M3 x 6 | {legs + others} |" in row and f"belly_plate {legs}" in row
    assert "| M3 x 5 |" not in text
    insert = f"M3 heat-set insert, OD {P.HEAT_SET_INSERT_OD:g} x {P.HEAT_SET_INSERT_L:g} mm"
    assert f"| {insert} | {legs} | femur {legs} |" in text
    assert "| M3 heat-set insert, OD 5 x 4 mm |" in text                      # the user's inserts (the final review)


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
    assert solid.is_inside(Vector(seat.x1 - 0.5, seat.wall_y - 0.5, seat.key_top - 0.05))   # the keys fill it
    assert solid.is_valid


def test_plate_row():
    """PLATE_ROW (reported): the shear flow at LC3 along each edge over the anchored span, against each end of the lip
    and of the ear bearing on its stop, measured on the solids and pinned here against the seat's geometry: the lip's
    +x end is the key's section inside the groove (0.85 mm wide, 1.85 tall at the mouth and 1.0 at its floor), its -x
    end that and the strip beside it on the far-end wall; the ear's ends the arm's (7 mm by the rebate's 2.6) and the
    arm's and the pad's (12.1 mm). The in-plane couple's y-bearing pairs on every face each edge bears on, the +x stops
    under the loads each carries at once (fix round 2), the friction at the ear only; the neck isn't anchored. The
    final review: the +y edge's faces are measured on the solids (`arm_faces`), and the groove's +x stop's face, which
    closes first, takes its side's whole y-bearing. Bar A: past the ear the +y edge's face runs on unbroken under the
    plug window, and the rebate's +x stop is the bar's end, held by its root and by the bar, under the ear's crush ribs'
    unrelaxed preload too. Task 12: the ribs crush BELLY_EAR_CRUSH, so the stop holds x1.3 or more under the row's
    guided model and passes with its root taking every x-load too (the bound on the hand share)."""
    seat, r, d = femur_mod.belly_seat(), belly_plate.retention(), belly_plate._PROBE_D
    assert r.edge_n == pytest.approx(r.shear_flow * (r.span[1] - r.span[0]))
    assert r.shear_flow == pytest.approx(r.torque / (2 * r.area))
    ends = {b.where: b for b in r.ends}
    key = 0.85 * (1.85 + 1.0) / 2
    assert ends["lip +x end"].mm2 == pytest.approx(key, abs=1e-3) == r.lip_mm2
    assert ends["lip -x end"].mm2 == pytest.approx(key + 0.15 * (1.85 + 2.0) / 2 - 0.15 ** 2 / 2, abs=0.01)
    assert ends["ear +x end"].mm2 == pytest.approx(7.0 * 2.6, abs=1e-3) == r.ear_mm2
    assert ends["ear -x end"].mm2 == pytest.approx((seat.out_y - seat.pad[0]) * 2.6, abs=1e-3)
    assert all(b.mpa == pytest.approx(r.edge_n / b.mm2) for b in r.ends)
    assert r.lip_mpa == pytest.approx(r.edge_n / key, rel=1e-3) and r.lip_mpa < r.allowable
    assert r.across_allowable == pytest.approx(15.0 / 1.5)
    assert r.lever_y == pytest.approx(21.0 + 20.925) and r.couple_nmm == pytest.approx(r.edge_n * r.lever_y)
    # the couple, by hand: (mm^2, x of its centre) of each face; the keys' faces 0.85 tall, the lip's 0.55 (on the
    # groove's floor and the wall over it), the groove's +x stop's 2.0; the +y edge's, measured, 2.0 + d / 2 (above
    # the edge's bed chamfer, whose top rises across the probe's slab)
    h = 2.0 + d / 2
    lip_past = [(0.95 * 0.55, 95.925), (9.6 * 0.85, 101.2), (1.5 * 2.0, 106.75)]     # x 95.45 to 107.5
    pad = [(7.1 * h, 88.2)]                                                           # x 84.65 to 91.75
    lip_short = [(1.1 * 0.85, 85.05), (9.85 * 0.55, 90.525)]                         # x 84.5 to 95.45
    arm_past = [(2.3 * h, 100.3), (9.0 * h, 105.95), (5.55 * h, 113.225)]   # the rebate's stop, the bar, the arm past
    faces = belly_plate.arm_faces()
    assert [f.where for f in faces] == ["the pad", "the " + r.stops[1].where, "the bar under the plug window",
                                        "the arm past the plug window"]
    spans = ((84.65, 91.75), (99.15, 101.45), (101.45, 110.45), (110.45, 116.0))
    assert len(faces) == len(spans)
    for f, (x0, x1), (m, x) in zip(faces, spans, pad + arm_past):
        assert (f.x0, f.x1) == pytest.approx((x0, x1), abs=1e-3)
        assert f.mm2 == pytest.approx(m, abs=1e-3) and f.x == pytest.approx(x, abs=1e-3)

    def patch(faces):
        a = sum(m for m, _ in faces)
        return a, sum(m * x for m, x in faces) / a
    past, short = r.couples
    for cp, lip, arm in ((past, lip_past, pad), (short, lip_short, arm_past)):
        (al, xl), (aa, xa) = patch(lip), patch(arm)
        assert cp.lip.mm2 == pytest.approx(al) and cp.arm.mm2 == pytest.approx(aa, abs=1e-3)
        assert cp.lever == pytest.approx(abs(xa - xl), abs=1e-3)
        assert cp.newtons == pytest.approx(r.couple_nmm / cp.lever)
        assert cp.lip.mpa == pytest.approx(cp.newtons / al) and cp.arm.mpa == pytest.approx(cp.newtons / aa, rel=1e-3)
        assert sum(n for _, n in cp.shares) == pytest.approx(2 * cp.newtons)
    shares = dict(short.shares)
    assert shares["the arm past the plug window"] == pytest.approx(short.newtons * 5.55 / 16.85, rel=1e-3)
    assert shares["the bar under the plug window"] == pytest.approx(short.newtons * 9.0 / 16.85, rel=1e-3)
    # the stops under both loads at once: the groove's held on three planes, the rebate's the bar's end
    groove, stub = r.stops
    fy_stub = short.newtons * 2.3 / 16.85
    assert (groove.fx, stub.fx) == pytest.approx((r.edge_n, r.edge_n))
    assert groove.fy == pytest.approx(past.newtons) and stub.fy == pytest.approx(fy_stub, rel=1e-3)
    assert dict(past.shares)["the " + groove.where] < groove.fy              # its area's share, the row's old load
    assert r.groove_face.mm2 == pytest.approx(1.5 * 2.0) and r.groove_face.mpa == pytest.approx(past.newtons / 3.0)
    assert r.groove_face.mpa < r.allowable
    assert groove.mm2 == pytest.approx(1.5 * (1.15 + 1.0 + math.sqrt(2)))       # its floor, top and hinge face
    assert groove.tau == pytest.approx(r.edge_n / groove.mm2) and groove.sigma == 0.0 and groove.preload == 0.0
    assert groove.eq == pytest.approx(math.sqrt(3) * groove.tau)
    # the stub, by hand: its ribs' crushed area W (L (1 - g / h) - (g lead / h) ln(h / g)) each and its centre
    # (test_crush_rib), at CRUSH_RIB_FLOW_MPA (the final review, F1)
    st, c = belly_plate.stub_root(), P.FIT_SLIP / 2
    assert (st.lx, st.ly, st.hx, st.hy, st.ribs) == pytest.approx((2.3, 7.0, 1.3, 1.0, 2), abs=1e-4)
    assert (st.bar_mm2, st.bar_l) == pytest.approx((3.5 * 7.0, 9.0), abs=1e-4)      # bar A, measured
    w, g, hr, length, lead = P.CRUSH_RIB_W, c, c + P.BELLY_EAR_CRUSH, 2.6, P.CRUSH_RIB_LEAD
    rib = w * (length * (1 - g / hr) - g * lead / hr * math.log(hr / g))
    t0 = lead * g / hr
    moment = (w * (1 - g / hr) * (length ** 2 - lead ** 2) / 2
              + w * ((lead ** 2 - t0 ** 2) / 2 - g * lead / hr * (lead - t0)))
    assert st.rib_mm2 == pytest.approx(rib, rel=1e-3) and st.rib_h == pytest.approx(2.6 - moment / rib, abs=1e-3)
    assert st.preload == pytest.approx(2 * rib * P.CRUSH_RIB_FLOW_MPA, rel=1e-3) == stub.preload
    assert stub.mm2 == pytest.approx(2.3 * 7.0)

    def share(lever):              # the root, a guided cantilever (bending and shear), beside the bar along its length
        root = 1 / (lever ** 3 / (P.LEG_E * 7.0 * 2.3 ** 3) + lever / (5 / 6 * P.LEG_G * 2.3 * 7.0))
        return root / (root + P.LEG_E * 3.5 * 7.0 / 9.0)
    vx, vp = share(1.3) * r.edge_n, share(st.rib_h) * stub.preload
    assert (st.share(1.3), st.share(st.rib_h)) == pytest.approx((share(1.3), share(st.rib_h)))
    assert 0.5 < share(1.3) < share(st.rib_h) < 0.8              # above the 2D check's 0.34 and 0.46 (scratch); the
    # ribs' lighter crush (BELLY_EAR_CRUSH) puts their preload nearer the root, which so takes more of it
    assert stub.tau == pytest.approx(math.hypot(vx + vp, stub.fy) / (2.3 * 7.0))
    sigma = (vx * 1.3 + vp * st.rib_h) / 2 / (7.0 * 2.3 ** 2 / 6) + stub.fy * 1.0 / (2.3 * 7.0 ** 2 / 6)
    assert stub.sigma == pytest.approx(sigma) and stub.eq == pytest.approx(math.sqrt(sigma ** 2 + 3 * stub.tau ** 2))
    without = belly_plate.stub_stress(stub.fx, stub.fy)[2]
    assert groove.eq <= r.across_allowable and without < stub.eq <= r.across_allowable and r.ok
    # Task 12: x1.3 or more under the guided model; the bounds (the final re-review's), by hand: the root taking every
    # x-load (none along the bar) passes, the row's verdict holding it too; with the shares but its end free to turn
    # (the full lever) it passes as well (reported)
    assert stub.eq * 1.3 <= r.across_allowable
    tau_all = math.hypot(r.edge_n + stub.preload, stub.fy) / (2.3 * 7.0)
    sigma_all = ((r.edge_n * 1.3 + stub.preload * st.rib_h) / 2 / (7.0 * 2.3 ** 2 / 6)
                 + stub.fy * 1.0 / (2.3 * 7.0 ** 2 / 6))
    assert stub.bound == pytest.approx(math.sqrt(sigma_all ** 2 + 3 * tau_all ** 2)) and stub.bound > stub.eq
    assert stub.bound <= r.across_allowable and groove.bound == groove.eq
    sigma_free = (vx * 1.3 + vp * st.rib_h) / (7.0 * 2.3 ** 2 / 6) + stub.fy * 1.0 / (2.3 * 7.0 ** 2 / 6)
    free = belly_plate.stub_stress(stub.fx, stub.fy, stub.preload, guided=False)[2]
    assert free == pytest.approx(math.sqrt(sigma_free ** 2 + 3 * stub.tau ** 2))
    assert stub.eq < free <= r.across_allowable
    # without the bar (the window open below, a stub on its root alone) the ribs' preload would overload it (F1)
    alone = math.hypot(r.edge_n + stub.preload, stub.fy) / (2.3 * 7.0), (
        (r.edge_n * 1.3 + stub.preload * st.rib_h) / (7.0 * 2.3 ** 2 / 6) + stub.fy * 1.0 / (2.3 * 7.0 ** 2 / 6))
    assert math.sqrt(alone[1] ** 2 + 3 * alone[0] ** 2) > r.across_allowable
    # the bar: the x-loads whole along it, its face's share of the couple bending it in y (fixed both ends)
    fy_bar = shares["the bar under the plug window"]
    bar = (r.edge_n + stub.preload) / 24.5 + fy_bar * 9.0 / 12 / (3.5 * 7.0 ** 2 / 6)
    assert r.bar.mm2 == pytest.approx(24.5) and r.bar.mpa == pytest.approx(bar) and bar < r.allowable
    # round 1's patch (the stub alone past the screw, 87 N of the couple on it) overloads it: the re-review's finding
    lever_1 = 100.3 - patch(lip_short)[1]
    assert r.couple_nmm / lever_1 == pytest.approx(85.2, abs=0.1)              # 87.0 at the 180 mm tibia (R67)
    assert belly_plate.stub_stress(r.edge_n, r.couple_nmm / lever_1)[2] > r.across_allowable
    assert r.friction_n == pytest.approx(P.BELLY_SCREW_PRELOAD_N * P.BELLY_FRICTION)
    row = checks.plate_row()
    assert row.name == checks.PLATE_ROW == "belly plate: retention at LC3" and not row.hard and row.ok == r.ok
    assert f"{r.edge_n:.1f} N" in row.value and "isn't anchored" in row.value and "neck" in row.value
    assert "at the ear (the +y edge) only" in row.value and "couple" in row.value
    assert "the arm past the plug window" in row.value and "held by its root" in row.value
    assert "so not a stub" in row.value and f"{r.bar.mpa:.1f} MPa along the layers" in row.value
    assert f"sigma_eq {stub.eq:.1f}" in row.value and f"sigma_eq {groove.eq:.1f}" in row.value
    assert "closes first" in row.value and f"{r.groove_face.mpa:.1f} MPa" in row.value
    assert f"{stub.preload:.1f} N" in row.value and f"{without:.1f} without the preload" in row.value
    assert f"BELLY_EAR_CRUSH {P.BELLY_EAR_CRUSH:g} mm" in row.value and "(the bound on that share)" in row.value
    assert f"sigma_eq {stub.bound:.1f} (x{r.across_allowable / stub.bound:.2f})" in row.value
    assert f"(x{r.across_allowable / stub.eq:.2f};" in row.value and f"the full lever), {free:.1f}" in row.value
    assert checks.PLATE_ROW in {x.name for x in checks.stiffness_checks()}


def test_the_rebate_stop_is_the_bars_end_and_the_arm_past_the_window_stands_whole():
    """The re-review's probes (fix round 2), on the solids, for bar A: under the plug window a bar FEMUR_PLUG_BAR_T
    thick runs from the rebate's +x stop to the arm past the window, so the stop is the bar's end, held by its root
    and by the bar (`stub_root`), not a stub; under the plate's top its sides are open (the rebate on its -x side, the
    servo's back gap and the outside on its y sides), and the window above the bar is open to the knee axle's height
    (its corners rounded at FEMUR_PLUG_WINDOW_R). The arm past the window stands whole from the underside up through
    the plate's top. The plate's +y edge stands FIT_SLIP / 2 off the stop, the bar and the arm past the window, and
    off the pad; its -y edge as far off the groove's +x stop's face."""
    seat, femur, plate = femur_mod.belly_seat(), femur_mod.without_ribs(), belly_plate._plate(P.FIT_SLIP / 2)
    c, z = P.FIT_SLIP / 2, -13.9
    x_stub, y_mid = (seat.rebate[1] + seat.stops[1]) / 2, (seat.arm_y + seat.out_y) / 2
    x_end, z_bar = seat.stops[1] + P.BUS_PLUG_WINDOW[0], seat.z_under + P.FEMUR_PLUG_BAR_T
    assert femur.is_inside(Vector(x_stub, y_mid, z))
    for x, y in ((seat.rebate[1] - 0.1, y_mid), (x_stub, seat.arm_y - 0.1), (x_stub, seat.out_y + 0.1)):
        assert not femur.is_inside(Vector(x, y, z))
    for x in (seat.stops[1] + 0.1, (seat.stops[1] + x_end) / 2, x_end - 0.1):     # the bar, the stop's +x side on
        assert all(femur.is_inside(Vector(x, y_mid, zz)) for zz in (seat.z_under + 0.1, z, z_bar - 0.1))
        assert all(not femur.is_inside(Vector(x, y_mid, zz)) for zz in (z_bar + P.FEMUR_PLUG_WINDOW_R + 0.1, 0.0, 9.0))
    for x in (x_end + 0.1, P.BELLY_PLATE_X[1] - 0.1):
        assert femur.is_inside(Vector(x, y_mid, seat.z_under + 0.1))
        assert all(femur.is_inside(Vector(x, yy, zz)) for yy in (seat.arm_y + 0.1, y_mid, seat.out_y - 0.1)
                   for zz in (z, seat.z_top + 0.1, -5.0, 0.0))
    assert belly_plate.stub_root().bar_mm2 == pytest.approx(P.FEMUR_PLUG_BAR_T * (seat.out_y - seat.arm_y))
    for x, face, side in ((x_stub, seat.arm_y, 1), (106.0, seat.arm_y, 1), (113.0, seat.arm_y, 1),
                          (88.0, seat.pad[0], 1), (106.75, seat.wall_y, -1)):
        assert femur.is_inside(Vector(x, face + side * 0.05, z))
        assert not femur.is_inside(Vector(x, face - side * 0.05, z))
        assert plate.is_inside(Vector(x, face - side * (c + 0.05), z))
        assert not plate.is_inside(Vector(x, face - side * (c - 0.05), z))


def test_plate_row_fails_on_a_miss(monkeypatch):
    """The row's ok is every bearing within its allowable and every stop's von Mises within the allowable across the
    layers: an end, a couple's side, the groove's +x stop's face (its side's whole y-bearing), the bar under the plug
    window or either stop over it fails the row, and so does the rebate's stop's bound (its root taking every
    x-load)."""
    r = belly_plate.retention()
    over, past = r.allowable * 1.01, r.across_allowable * 1.01
    c = r.couples[1]
    misses = [r._replace(ends=(r.ends[0], r.ends[1]._replace(mpa=over)) + tuple(r.ends[2:])),
              r._replace(couples=(r.couples[0], c._replace(arm=c.arm._replace(mpa=over)))),
              r._replace(groove_face=r.groove_face._replace(mpa=over)),
              r._replace(bar=r.bar._replace(mpa=over)),
              r._replace(stops=(r.stops[0]._replace(eq=past), r.stops[1])),
              r._replace(stops=(r.stops[0], r.stops[1]._replace(eq=past))),
              r._replace(stops=(r.stops[0], r.stops[1]._replace(bound=past)))]
    assert r.ok and not any(m.ok for m in misses)
    for m in misses:
        monkeypatch.setattr(belly_plate, "retention", lambda m=m: m)
        assert not checks.plate_row().ok


def test_plate_span_row():
    """The sensitivity (fix round 1, reported): the LC2 sideways deflection with the plate fused over the screw-held
    ear's span only (the rebate, x 91.75 to 99.15), without the housing and with it, beside the leg's own model, whose
    numbers are case_results'."""
    seat = femur_mod.belly_seat()
    for housing in (False, True):
        own = {r.case.stance: r.lateral_mm for r in stiffness.case_results(housing) if r.case.kind == "LC2"}
        assert stiffness.lc2_lateral(None, housing) == pytest.approx(own)
        ear = stiffness.lc2_lateral(seat.rebate, housing)
        assert all(ear[k] > own[k] for k in own)                     # less plate, less stiff
    row = {x.name: x for x in checks.stiffness_checks()}[checks.PLATE_SPAN_ROW]
    assert not row.hard and "x 91.75 to 99.15" in row.value and "x 84.5 to 106" in row.value
    ear = stiffness.lc2_lateral(seat.rebate, False)
    assert f"walk {ear['walk']:.2f} mm, low {ear['low']:.2f} mm without" in row.value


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
