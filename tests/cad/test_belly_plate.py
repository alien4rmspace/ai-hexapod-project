"""The leg redesign's Task 10 (spec s7.1, R48's locating floor): the belly plate closing the femur's knee box. The
user's choice (a), as ruled: one M3 heat-set insert in the arm and a hinge lip in a groove along the plate wall, the
plate locked along x without play by its ear's ends in the arm's rebate (crush ribs) and its lip's ends in the stopped
groove (line to line). Fix round 1: the lip's keys, the ear's ribs, the M3 x 6, the user's 5 mm inserts, PLATE_ROW's
load path and the plate-span sensitivity."""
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
    """Ruling 1 and the user's parts list: one M3 heat-set insert, 5 mm across and 4 mm long (HEAT_SET_INSERT_OD, _L),
    in a HEAT_SET_INSERT_D hole (check the datasheet), 3.5 mm of arm in x from its outside to the arm-side lower
    case-screw counterbore and to the plug window; the link's skin (5 walls x PRINT_LINE_W = 2.1 mm, a named thin-wall
    exception) outside it in y on the arm's outer face and on a boss off the arm's servo-side face, which keeps
    SERVO_CLEAR off the STS3215's back; the hole HEAT_SET_INSERT_DEPTH deep from the rebate's ceiling, MIN_WALL under
    the knee lead groove's ceiling."""
    seat, femur = femur_mod.belly_seat(), femur_mod.build()
    x, y = seat.insert
    r = P.HEAT_SET_INSERT_OD / 2
    assert (P.HEAT_SET_INSERT_OD, P.HEAT_SET_INSERT_L, P.HEAT_SET_INSERT_D) == (5.0, 4.0, 4.0)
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
    crush its ends FIT_CRUSH, as designed, so the ear is held without play; upright in the femur's print, their
    lead-ins at the arm's underside, where the ear swings in."""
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
    text = build.bom_markdown(parts)
    row = next(line for line in text.splitlines() if line.startswith("| M3 x 6 |"))
    assert f"| M3 x 6 | {legs + others} |" in row and f"belly_plate {legs}" in row
    assert "| M3 x 5 |" not in text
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
    assert solid.is_inside(Vector(seat.x1 - 0.5, seat.wall_y - 0.5, seat.key_top - 0.05))   # the keys fill it
    assert solid.is_valid


def test_plate_row():
    """PLATE_ROW (reported): the shear flow at LC3 along each edge over the anchored span, against each end of the lip
    and of the ear bearing on its stop, measured on the solids and pinned here against the seat's geometry: the lip's
    +x end is the key's section inside the groove (0.85 mm wide, 1.85 tall at the mouth and 1.0 at its floor), its -x
    end that and the strip beside it on the far-end wall; the ear's ends the arm's (7 mm by the rebate's 2.6) and the
    arm's and the pad's (12.1 mm). The +x stops' shear planes, the in-plane couple's y-bearing pairs, the friction at
    the ear only; the neck isn't anchored."""
    seat, r = femur_mod.belly_seat(), belly_plate.retention()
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
    groove, rebate = r.stops
    assert groove.mm2 == pytest.approx(1.5 * (1.15 + 1.0 + math.sqrt(2)))       # its floor, top and hinge face
    assert rebate.mm2 == pytest.approx(2.3 * 7.0)                                 # its plane under the arm
    assert all(b.mpa == pytest.approx(r.edge_n / b.mm2) for b in r.stops)
    assert r.shear_allowable == pytest.approx(14.0 / 1.5 / math.sqrt(3))
    assert r.lever_y == pytest.approx(21.0 + 20.925) and r.couple_nmm == pytest.approx(r.edge_n * r.lever_y)
    past, short = r.couples
    assert past.lip.mm2 == pytest.approx(0.95 * 0.55 + 9.6 * 0.85) and past.arm.mm2 == pytest.approx(7.1 * 2.0)
    assert short.lip.mm2 == pytest.approx(1.1 * 0.85 + 9.85 * 0.55) and short.arm.mm2 == pytest.approx(2.3 * 2.0)
    for cp in r.couples:
        assert cp.newtons == pytest.approx(r.couple_nmm / cp.lever)
        assert cp.lip.mpa == pytest.approx(cp.newtons / cp.lip.mm2) and cp.arm.mpa == pytest.approx(cp.newtons / cp.arm.mm2)
    assert r.friction_n == pytest.approx(P.BELLY_SCREW_PRELOAD_N * P.BELLY_FRICTION)
    assert r.ok
    row = checks.plate_row()
    assert row.name == checks.PLATE_ROW == "belly plate: retention at LC3" and not row.hard and row.ok == r.ok
    assert f"{r.edge_n:.1f} N" in row.value and "isn't anchored" in row.value and "neck" in row.value
    assert "at the ear (the +y edge) only" in row.value and "Shear-out" in row.value and "couple" in row.value
    assert checks.PLATE_ROW in {x.name for x in checks.stiffness_checks()}


def test_plate_row_fails_on_a_miss(monkeypatch):
    """The row's ok is every bearing and every stop's shear within its allowable: an end, a couple's side or a stop
    over it fails the row."""
    r = belly_plate.retention()
    over = r.allowable * 1.01
    c = r.couples[1]
    misses = [r._replace(ends=(r.ends[0], r.ends[1]._replace(mpa=over)) + tuple(r.ends[2:])),
              r._replace(couples=(r.couples[0], c._replace(arm=c.arm._replace(mpa=over)))),
              r._replace(stops=(r.stops[0]._replace(mpa=r.shear_allowable * 1.01), r.stops[1]))]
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
