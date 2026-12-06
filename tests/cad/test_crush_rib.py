"""cad.parts.crush_rib (G1 of the 2026-12-02 grip and STS3250 design): a rib's form and its designed crush (main's rib
test from tests/cad/test_arm_base.py, needing no arm part), and the leg redesign's Task 7 crush_problems."""
import math

import pytest
from build123d import Align, Box, Location, Plane, Vector

from cad import params as P
from cad.part import BuiltPart, overhangs
from cad.parts import crush_rib

SERVO = Box(20, 10, 10)        # a box "servo", centred on the origin: its -z face on z = -5


def _test_rib(length=20.0):
    return crush_rib.Rib("t", Plane(origin=(0, 0, 0), x_dir=(1, 0, 0), z_dir=(0, 0, 1)), length)


def test_rib_shape():
    r = _test_rib()
    bb = crush_rib.solid(r).bounding_box()
    assert bb.size.X == pytest.approx(20.0) and bb.size.Y == pytest.approx(P.CRUSH_RIB_W)
    assert bb.size.Z == pytest.approx(P.CRUSH_RIB_H)
    assert P.CRUSH_RIB_H == pytest.approx(P.SERVO_CLEAR + P.FIT_CRUSH)    # FIT_CRUSH may be tuned (cad/README)
    assert crush_rib.solid(r).volume == pytest.approx(
        0.5 * P.CRUSH_RIB_W * P.CRUSH_RIB_H * (20.0 - P.CRUSH_RIB_LEAD / 2), rel=1e-6)
    full = 0.5 * P.CRUSH_RIB_W * P.FIT_CRUSH ** 2 / P.CRUSH_RIB_H       # the tip's section past SERVO_CLEAR
    assert full * (20.0 - P.CRUSH_RIB_LEAD) < crush_rib.designed_crush(r) < full * 20.0


def test_a_rib_stands_its_own_gap():
    """A rib across another fit's gap than SERVO_CLEAR (Rib.gap: the belly plate's ear, FIT_SLIP / 2 off the femur's
    rebate) stands that gap and FIT_CRUSH off its wall, and its designed crush is its tip past the gap. SERVO_CLEAR is
    the default (every servo's rib)."""
    assert _test_rib().gap == P.SERVO_CLEAR
    gap = P.FIT_SLIP / 2
    r = _test_rib()._replace(gap=gap)
    h = gap + P.FIT_CRUSH
    assert crush_rib.solid(r).bounding_box().size.Z == pytest.approx(h)
    assert crush_rib.solid(r).volume == pytest.approx(0.5 * P.CRUSH_RIB_W * h * (20.0 - P.CRUSH_RIB_LEAD / 2), rel=1e-6)
    full = 0.5 * P.CRUSH_RIB_W * P.FIT_CRUSH ** 2 / h                    # the tip's section past the gap
    assert full * (20.0 - P.CRUSH_RIB_LEAD) < crush_rib.designed_crush(r) < full * 20.0


def test_a_rib_takes_its_own_crush():
    """Task 12: a rib may crush less than FIT_CRUSH (Rib.crush: the belly plate's ear's BELLY_EAR_CRUSH, half of it,
    for the thin stop its preload bears on): its apex stands its gap and that crush off its wall, its designed crush is
    its tip past the gap, and a holder seating it so crushes as designed (crush_problems, exact). FIT_CRUSH is the
    default (every servo's rib)."""
    assert _test_rib().crush == P.FIT_CRUSH and P.BELLY_EAR_CRUSH == pytest.approx(P.FIT_CRUSH / 2)
    gap, crush = P.FIT_SLIP / 2, P.BELLY_EAR_CRUSH
    r = _test_rib()._replace(gap=gap, crush=crush)
    h = gap + crush
    assert crush_rib.solid(r).bounding_box().size.Z == pytest.approx(h)
    assert crush_rib.solid(r).volume == pytest.approx(0.5 * P.CRUSH_RIB_W * h * (20.0 - P.CRUSH_RIB_LEAD / 2), rel=1e-6)
    full = 0.5 * P.CRUSH_RIB_W * crush ** 2 / h                          # the tip's section past the gap
    assert full * (20.0 - P.CRUSH_RIB_LEAD) < crush_rib.designed_crush(r) < full * 20.0
    rib, holder = _held(gap, design=gap, crush=crush)
    assert crush_rib.crush_problems([rib], SERVO, holder) == []
    heavy, holder = _held(gap, design=gap)               # printed to FIT_CRUSH: past the light design, in the servo
    problems = crush_rib.crush_problems([heavy._replace(crush=crush)], SERVO, holder)
    assert any("the holder less its ribs" in p for p in problems)


def test_a_ribs_contact_is_its_section_on_the_mating_face():
    """crush_rib.contact (the final review, F1): the rib's section in its mating face's plane (local z = gap), the
    patch it bears on once crushed flat, which stands at CRUSH_RIB_FLOW_MPA (its standing preload, crush_rib.preload).
    By hand: its width W (1 - g / a) wherever the apex a stands past g, so W (L (1 - g / h) - (g lead / h) ln(h / g))
    in all; its centre on the rib's centre line, nearer its full end than its lead-in's. The belly plate's ear's rib
    (FIT_SLIP / 2 off its face, 2.6 long, crushing BELLY_EAR_CRUSH) and a servo's."""
    r = _test_rib(2.6)._replace(gap=P.FIT_SLIP / 2, crush=P.BELLY_EAR_CRUSH)
    g, h, lead, w, length = r.gap, r.gap + r.crush, P.CRUSH_RIB_LEAD, P.CRUSH_RIB_W, r.length
    area, centre = crush_rib.contact(r)
    assert area == pytest.approx(w * (length * (1 - g / h) - g * lead / h * math.log(h / g)), rel=1e-4)
    t0 = lead * g / h                                                   # where the lead-in's apex passes the gap
    moment = (w * (1 - g / h) * (length ** 2 - lead ** 2) / 2
              + w * ((lead ** 2 - t0 ** 2) / 2 - g * lead / h * (lead - t0)))
    assert tuple(centre) == pytest.approx((moment / area, 0.0, g), abs=1e-4)
    assert crush_rib.preload(r) == pytest.approx(area * P.CRUSH_RIB_FLOW_MPA)
    assert P.CRUSH_RIB_FLOW_MPA == 50.0
    assert crush_rib.contact(_test_rib())[0] == pytest.approx(P.CRUSH_RIB_W * (
        20.0 * (1 - P.SERVO_CLEAR / P.CRUSH_RIB_H)
        - P.SERVO_CLEAR * P.CRUSH_RIB_LEAD / P.CRUSH_RIB_H * math.log(P.CRUSH_RIB_H / P.SERVO_CLEAR)), rel=1e-4)


# --- the skewed section (the leg redesign's Task 8: the coxa bracket's ribs print lying down) ---

def _lying(r):
    """The rib alone in a print pose laying it down: along print x, its local y up, the wall it stands on vertical."""
    turn = Location((0, 0, 0), (90, 0, 0))                      # local y -> print +z, local z -> print -y
    bb = crush_rib.solid(r).moved(turn).bounding_box()
    return BuiltPart(name="rib", solid=crush_rib.solid(r), material="PETG", print_class="link",
                     print_location=Location((0, 0, -bb.min.Z)) * turn, datums={}, screws=[], nuts=0, nut_pockets=[])


def test_a_skewed_rib_prints_lying_down():
    """Lying down (running across print-up on a standing wall), a rib whose apex stands CRUSH_RIB_SKEW toward print-up
    has its down-facing flank at PRINT_OVERHANG_DEG from vertical (it drops CRUSH_RIB_H over CRUSH_RIB_H), and its
    lead-in's flanks no steeper: the overhang scan finds nothing. Centred, the flank is atan(0.7 / 0.5) = 54.5 deg."""
    assert P.CRUSH_RIB_SKEW == pytest.approx(0.2)
    assert P.CRUSH_RIB_SKEW + P.CRUSH_RIB_W / 2 == pytest.approx(P.CRUSH_RIB_H)          # 45 deg
    skewed = _test_rib()._replace(skew=P.CRUSH_RIB_SKEW)
    assert overhangs(_lying(skewed), bridge=0.0) == []
    assert overhangs(_lying(_test_rib()), bridge=0.0)                                     # the centred rib's flank
    rib, h = crush_rib.solid(skewed), P.CRUSH_RIB_H - 0.02
    assert rib.is_inside(Vector(10, P.CRUSH_RIB_SKEW, h)) and not rib.is_inside(Vector(10, -P.CRUSH_RIB_SKEW, h))


def test_a_skewed_rib_crushes_as_the_centred_one():
    """A skewed section is as wide at every height as the centred one: the same volume, the same designed crush, and
    a skewed rib crushes as designed. Unskewed is the default (main's ribs, the femur's)."""
    centred, skewed = _test_rib(), _test_rib()._replace(skew=P.CRUSH_RIB_SKEW)
    assert centred.skew == 0.0
    assert crush_rib.designed_crush(skewed) == pytest.approx(crush_rib.designed_crush(centred), rel=1e-6)
    assert crush_rib.solid(skewed).volume == pytest.approx(crush_rib.solid(centred).volume, rel=1e-6)
    rib, holder = _held(P.SERVO_CLEAR, skew=P.CRUSH_RIB_SKEW)
    assert crush_rib.crush_problems([rib], SERVO, holder) == []


def test_a_rib_apex_stays_over_its_root():
    with pytest.raises(ValueError, match="apex"):
        crush_rib.solid(_test_rib()._replace(skew=P.CRUSH_RIB_W / 2))

# --- crush_problems (the leg redesign's Task 7) ---

def _held(gap: float, wall_into: float = 0.0, skew: float = 0.0, design: float = P.SERVO_CLEAR,
          crush: float = P.FIT_CRUSH):
    """A 10 mm rib on a wall's face `gap` under SERVO's -z face, along -x from its lead-in at x 8, its apex `skew` off
    centre, designed to stand across a gap of `design` and crush `crush`, and its holder: the wall, 3 thick, standing
    wall_into into the servo, with the rib fused on."""
    rib = crush_rib.Rib(f"rib {gap:g} off", Plane(origin=(8.0, 0, -5.0 - gap), x_dir=(-1, 0, 0), z_dir=(0, 0, 1)), 10.0,
                        skew, design, crush)
    wall = Box(30, 20, 3, align=(Align.CENTER, Align.CENTER, Align.MAX)).moved(Location((0, 0, -5.0 - gap + wall_into)))
    return rib, wall + crush_rib.solid(rib)


def test_crush_problems_pass_a_rib_that_crushes_as_designed():
    rib, holder = _held(P.SERVO_CLEAR)
    assert crush_rib.crush_problems([rib], SERVO, holder) == []


def test_crush_problems_flags_a_rib_that_misses():
    """A rib whose plane stands 1 mm off the box "servo"'s face, short of it: its overlap is 0, so the rib is listed."""
    rib, holder = _held(1.0)
    problems = crush_rib.crush_problems([rib], SERVO, holder)
    assert len(problems) == 1 and rib.label in problems[0]


def test_crush_problems_flags_a_rib_that_crushes_too_much():
    """0.05 mm nearer than SERVO_CLEAR (the femur's top flange against the STS3215 STEP): 1.6 x its designed crush."""
    rib, holder = _held(P.SERVO_CLEAR - 0.05)
    problems = crush_rib.crush_problems([rib], SERVO, holder)
    assert len(problems) == 1 and rib.label in problems[0]


def test_crush_problems_flags_a_holder_in_the_servo():
    """The holder less its ribs must not touch the servo (CLEAR_VOL)."""
    rib, holder = _held(P.SERVO_CLEAR, wall_into=P.SERVO_CLEAR + 0.5)
    problems = crush_rib.crush_problems([rib], SERVO, holder)
    assert any("holder" in p for p in problems) and not any(rib.label in p for p in problems)
