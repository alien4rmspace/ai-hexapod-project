"""Task 7 of the arm turntable (spec 5.3, 5.5, 5.10; R8, R9, R22, R23): the unit's check rows
(cad.checks.turntable_checks) and what they read: the pan's tipping and the weight that turns (cad.arm), a bolt group's
tension, the loads at SHOCK_FACTOR times the worst pick, the hanging servo's nose against the body, and the flange
bolts' reach with the arm on, its other joints at zero (cad.turntable). The rows that need the arm's STEPs fail without
them, naming them; their tests skip."""
import dataclasses
import math

import pytest

from cad import arm, checks, so101, turntable, vendor_parts
from cad import params as P
from cad.parts import arm_pan_carrier
from hexapod import arm as shared

needs_steps = pytest.mark.skipif(not so101.steps_present(), reason=arm.steps_missing())
needs_official_steps = pytest.mark.skipif(not so101.official_steps_present(), reason=arm.official_steps_missing())
needs_servo_step = pytest.mark.skipif(not vendor_parts.load("sts3215").from_step,
                                      reason="cad/vendor/STS3215_03a.step isn't here")


# --- the tipping and the weight (cad.arm) ---

def test_tipping_resultant_bounds_its_parts():
    mx, my = arm.pan_tipping_moments()
    assert max(mx, my) <= arm.pan_tipping_moment() <= math.hypot(mx, my) + 1e-9


def test_turning_weight_is_every_turning_link_and_the_item():
    kg = sum(link.inertial.mass for link in so101.links() if link.parent is not None) + P.ARM_ITEM_MASS_G / 1000
    assert arm.turning_weight_n() == pytest.approx(kg * shared.GRAVITY, rel=1e-12)


# --- the shoulder link's inertial from its parts (spec 5.11) ---

@needs_official_steps
def test_shoulder_inertial_is_params():
    i = turntable.shoulder_inertial()
    want = P.SHOULDER_INERTIAL
    assert i.mass == pytest.approx(want[0], rel=1e-6)
    assert i.com == pytest.approx(want[1], abs=1e-9)
    assert i.inertia == pytest.approx(want[2], abs=1e-12)


@needs_official_steps
def test_bracket_box_is_params():
    """The shoulder's third collision box is the new bracket's, refit as ARM_COLLISION's comment fits the official
    meshes: the stock bracket's (42.1 half-tall) reached down round the pan servo; the new one stops at its flange."""
    assert P.ARM_COLLISION["shoulder"][2] == turntable.bracket_box()
    assert turntable.bracket_box() == ("box", (35.4, 23.2, 23.5), (-12.2, 0.0, -14.5), (1.0, 0.0, 0.0, 0.0))


@needs_official_steps
def test_shoulder_fasteners_are_the_booked_ones():
    """Each fastener the shoulder's parts book once (spec 5.11): the hub's three bolts and its two A' nuts, the
    bracket's three nuts, the spacer's two B/B' bolts, its two A' screws and its four nuts on the bolts; a screw at its
    length's M3_SCREW_G_PER_MM, a nut at M3_NUT_MASS_G. None of the servo half's: the horn adapter's A screws and the
    keeper's A nuts are the torso's."""
    import importlib
    parts = [importlib.import_module(f"cad.parts.{n}").build()
             for n in ("arm_pan_hub", "arm_shoulder_bracket", "arm_pan_spacer", "arm_pan_clamp", "arm_pan_disc")]
    screws = sorted(n for p in parts for n in p.screws)
    nuts = sum(p.nuts + p.loose_nuts for p in parts)
    got = turntable.shoulder_fasteners()
    assert sorted(f.length for f in got if f.length) == screws == [8, 8, 10, 10, 10, 25, 25]
    assert sum(1 for f in got if not f.length) == nuts == 9
    for f in got:
        want = f.length * P.M3_SCREW_G_PER_MM if f.length else P.M3_NUT_MASS_G
        assert f.grams == pytest.approx(want, rel=1e-12), f.what
    assert len({f.at for f in got}) == len(got)                  # each in its own place: none counted twice


# --- a bolt group's tension ---

def test_bolt_tension_by_hand():           # 4 bolts on a square of half-side 10, 1000 N*mm: worst at 45 deg
    pts = [(10, 10), (10, -10), (-10, 10), (-10, -10)]
    assert turntable.bolt_tension(pts, 1000.0) == pytest.approx(1000 / (2 * math.sqrt(2) * 10), rel=1e-3)


def test_bolt_tension_from_the_pattern_centroid():
    """The hub's three bolts (r 14 at 90, 180 and 270) have their centroid 14/3 behind the axis: the worst is the rear
    bolt tipping about the y axis, d = 28/3 against the others' 14/3. Moving the pattern changes nothing."""
    pts = [(0.0, 14.0), (-14.0, 0.0), (0.0, -14.0)]
    by_hand = 1000 * (28 / 3) / (2 * (14 / 3) ** 2 + (28 / 3) ** 2)
    assert turntable.bolt_tension(pts, 1000.0) == pytest.approx(by_hand, rel=1e-9)
    assert turntable.bolt_tension([(x + 90, y + 5) for x, y in pts], 1000.0) == pytest.approx(by_hand, rel=1e-9)
    assert turntable.bolt_tension([(0.0, 0.0)], 1000.0) == math.inf        # one bolt can't hold a tipping


# --- the loads (spec 5.10) ---

@needs_official_steps
def test_loads_pass():
    l = turntable.loads()
    assert l.moment_nm == pytest.approx(P.SHOCK_FACTOR * arm.pan_tipping_moment())
    assert l.seat_mpa <= P.PETG_STRENGTH_MPA and l.ledge_mpa <= P.PETG_STRENGTH_MPA
    assert l.hub_bolt_n <= P.M3_CLAMP_N and l.flange_bolt_n <= P.M3_CLAMP_N
    assert l.bracket_mpa <= l.bracket_limit_mpa


def test_loads_follow_the_spec():
    """The axial load is SHOCK_FACTOR times the turning weight; each bearing's radial load the moment over their
    centres' spacing; a seat's stress that over 52 x 7; the ledge's the axial load over the upper ledge's flat
    annulus, where R8 puts the weight (the outer race's face from TT_LEDGE_D out to its OD); the bolts' by
    bolt_tension."""
    l = turntable.loads()
    nmm = l.moment_nm * 1000
    d, D, w = P.BEARING_6808
    assert l.axial_n == pytest.approx(P.SHOCK_FACTOR * arm.turning_weight_n())
    assert l.radial_n == pytest.approx(nmm / (w + P.TT_BEARING_GAP))
    assert l.seat_mpa == pytest.approx(l.radial_n / (D * w))
    assert turntable.upper_ledge_area() == pytest.approx(math.pi / 4 * (D ** 2 - P.TT_LEDGE_D ** 2))
    assert l.ledge_mpa == pytest.approx(l.axial_n / turntable.upper_ledge_area())
    assert l.hub_bolt_n == pytest.approx(turntable.bolt_tension(turntable.hub_bolts(), nmm))
    assert l.flange_bolt_n == pytest.approx(turntable.bolt_tension(turntable.flange_bolts(), nmm))


@needs_official_steps
def test_bracket_section_prints_across_its_layers():
    """The section just over the cut (arm z TT_BRACKET_CUT_Z + 0.5) is level and the bracket prints upright (spec 5.6:
    the flange's underside on the bed), so its bending pulls across the layers: PETG_STRENGTH_MPA. Its stress is the
    worse bending of the two axes plus the axial load over its skin."""
    s, l = turntable.bracket_section(), turntable.loads()
    assert s.z == pytest.approx(P.TT_BRACKET_CUT_Z + 0.5)
    assert s.layer_angle_deg == pytest.approx(0.0, abs=1e-9) and s.limit_mpa == P.PETG_STRENGTH_MPA
    nmm = l.moment_nm * 1000
    assert l.bracket_mpa == pytest.approx(max(nmm * s.cx / s.ix, nmm * s.cy / s.iy) + l.axial_n / s.area)
    assert l.bracket_limit_mpa == s.limit_mpa


def test_loads_without_the_steps(monkeypatch):
    """Without the official STEPs the bracket's figures are None; the rest still come."""
    monkeypatch.setattr(arm, "official_steps_missing", lambda: "fetch the STEPs")
    l = turntable.loads()
    assert l.bracket_mpa is None and l.bracket_limit_mpa is None
    assert l.seat_mpa > 0 and l.hub_bolt_n > 0 and l.flange_bolt_n > 0


# --- the servo's nose under the pad (Review Focus 2; R22) ---

def test_nose_clears_the_body():           # Review Focus 2
    assert turntable.nose_problems() == []


def test_nose_holds_the_window_walls_to_servo_clear(monkeypatch):
    """R22: the servo's housing passes body_top's window at SERVO_CLEAR by design, its output end 0.8 from the window's
    front edge; under the plate it is held to TT_NOSE_CLEAR. A larger SERVO_CLEAR fails on body_top alone."""
    gaps = turntable.nose_gaps()
    walls = [g for g in gaps if g.limit_name == "SERVO_CLEAR"]
    assert [(g.piece, g.body) for g in walls] == [("the servo's housing", "body_top")]
    assert walls[0].mm == pytest.approx(0.8, abs=0.01)
    assert all(g.limit_name == "TT_NOSE_CLEAR" for g in gaps if g not in walls)
    monkeypatch.setattr(P, "SERVO_CLEAR", 0.9)
    bad = turntable.nose_problems()
    assert len(bad) == 1 and "body_top" in bad[0] and "SERVO_CLEAR 0.9" in bad[0]


def test_nose_leads_sit_on_the_clearance():
    """TT_SERVO_TOP_Z puts the leads' bend exactly TT_NOSE_CLEAR over the bottom plate: met to NOSE_TOL."""
    lead = min((g for g in turntable.nose_gaps() if g.body == "body_bottom"), key=lambda g: g.mm)
    assert "lead" in lead.piece
    assert lead.mm == pytest.approx(P.TT_NOSE_CLEAR, abs=turntable.NOSE_TOL)
    assert turntable.NOSE_TOL <= 1e-6


# --- the flange bolts' reach (Review Focus 4) ---

def test_reach_sets_the_other_joints_to_zero():
    """R23: the reach poses the arm's other joints at zero, not ARM_STOW_DEG (the stow folds the arm over the pad, so
    before a swap the arm is set to zero); the key's way still runs up to ARM_KEEPOUT's top; the row names the pose."""
    assert turntable.REACH_REST_DEG == (0.0,) * (len(P.ARM_STOW_DEG) - 1)
    top = turntable.key_way(*turntable.flange_bolts()[0]).bounding_box().max.Z
    assert top == pytest.approx(P.BODY_TOP_Z + P.ARM_KEEPOUT[2])
    assert checks.TT_REACH_ROW == "pan unit flange bolts reachable with the arm on (its other joints at zero)"


@needs_steps
def test_flange_bolts_reachable():         # Review Focus 4; R23: the other joints at zero, not ARM_STOW_DEG
    assert turntable.bolt_reach_problems() == []


# --- the rows ---

def test_rows_gathered_after_the_arms():
    assert checks.CHECKS.index(checks.turntable_checks) == checks.CHECKS.index(checks.arm_checks) + 1
    assert checks.TT_BRACKET_ROW in checks.ARM_OFFICIAL_STEP_ROWS
    assert {checks.TT_BRACKET_ROW, checks.TT_REACH_ROW} <= set(checks.ARM_STEP_ROWS)


@needs_steps
@needs_servo_step
def test_rows_hard_as_designed():
    rows = {r.name: r for r in checks.turntable_checks()}
    assert tuple(rows) == (checks.TT_BEARING_ROW, checks.TT_SEAT_ROW, checks.TT_HUB_BOLT_ROW, checks.TT_FLANGE_BOLT_ROW,
                           checks.TT_BRACKET_ROW, checks.TT_TWIST_ROW, checks.TT_SIDE_ROW, checks.TT_FLOAT_ROW,
                           checks.TT_STALL_ROW, checks.TT_CARRIER_ROW, checks.TT_NOSE_ROW, checks.TT_RUN_ROW,
                           checks.TT_REACH_ROW)
    hard = {checks.TT_SEAT_ROW, checks.TT_HUB_BOLT_ROW, checks.TT_FLANGE_BOLT_ROW, checks.TT_BRACKET_ROW,
            checks.TT_TWIST_ROW, checks.TT_SIDE_ROW, checks.TT_STALL_ROW, checks.TT_CARRIER_ROW, checks.TT_NOSE_ROW,
            checks.TT_RUN_ROW, checks.TT_REACH_ROW}
    assert {n for n, r in rows.items() if r.hard} == hard
    assert all(r.ok for r in rows.values())


# --- the pan servo in its carrier (the final review's F2) ---

@needs_servo_step
def test_carrier_row(monkeypatch):
    """The carrier's servo fit is a hard row, as every other servo holder's is (the coxa bracket's, the femur's, the
    knee's, the STS3250's, the coxa cradle's): arm_pan_carrier.fit_problems, its crush ribs, its SERVO_CLEAR and its
    pads; the row gives the ribs' count and the closest gap."""
    row = checks.tt_carrier_row()
    assert row.name == checks.TT_CARRIER_ROW and row.hard and row.ok
    assert f"{len(arm_pan_carrier.ribs())} ribs" in row.value
    assert f"{arm_pan_carrier.servo_gap():.3f} mm" in row.value
    monkeypatch.setattr(arm_pan_carrier, "fit_problems", lambda: ["arm_pan_carrier +y x 30: 0.000 mm^3 in the servo"])
    row = checks.tt_carrier_row()
    assert row.hard and not row.ok and "arm_pan_carrier +y x 30" in row.value


def test_carrier_row_names_a_missing_step(monkeypatch):
    """The carrier's ribs and pads are set against the STS3215 STEP's measured housing: without it, the datasheet box
    standing in, the row fails hard naming the file (as knee_rib_row and cradle_row do), before any rib is checked."""
    load = vendor_parts.load
    monkeypatch.setattr(vendor_parts, "load", lambda name: dataclasses.replace(load(name), from_step=False))
    monkeypatch.setattr(arm_pan_carrier, "fit_problems", lambda: pytest.fail("the ribs were checked without the STEP"))
    row = checks.tt_carrier_row()
    assert row.name == checks.TT_CARRIER_ROW and row.hard and not row.ok
    assert "cad/vendor/STS3215_03a.step" in row.value and "ribs," not in row.value


def test_step_rows_fail_naming_the_fetch(monkeypatch):
    """Without the STEPs the bracket's row fails naming the official STEPs, the reach's naming the whole arm's files
    (arm.steps_missing: the reach poses every link), both hard."""
    monkeypatch.setattr(arm, "official_steps_missing", lambda: "fetch the STEPs")
    monkeypatch.setattr(arm, "steps_missing", lambda: "fetch the STEPs and the camera")
    bracket = checks.tt_bracket_row(turntable.loads())
    reach = checks.tt_reach_row()
    assert (bracket.name, bracket.ok, bracket.hard, bracket.value) == (checks.TT_BRACKET_ROW, False, True,
                                                                         "fetch the STEPs")
    assert (reach.name, reach.ok, reach.hard, reach.value) == (checks.TT_REACH_ROW, False, True,
                                                               "fetch the STEPs and the camera")


def test_coupling_rows_read_the_design():
    """The coupling's four rows read cad.pan_coupling.design(), which counts the spacer's twist (R9)."""
    from cad import pan_coupling
    r = pan_coupling.design()
    rows = {x.name: x for x in checks.coupling_rows()}
    assert f"{r.twist_deg:.3f} deg" in rows[checks.TT_TWIST_ROW].value
    assert f"{r.side_n:.2f} N" in rows[checks.TT_SIDE_ROW].value
    assert f"{r.float_n:.2f} N" in rows[checks.TT_FLOAT_ROW].value
    assert f"{r.stall_mpa:.1f} MPa" in rows[checks.TT_STALL_ROW].value
    assert all(x.ok for x in rows.values())
