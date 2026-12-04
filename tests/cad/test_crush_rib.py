"""cad.parts.crush_rib (G1 of the 2026-12-02 grip and STS3250 design): a rib's form and its designed crush (main's rib
test from tests/cad/test_arm_base.py, needing no arm part), and the leg redesign's Task 7 crush_problems."""
import pytest
from build123d import Align, Box, Location, Plane

from cad import params as P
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


# --- crush_problems (the leg redesign's Task 7) ---

def _held(gap: float, wall_into: float = 0.0):
    """A 10 mm rib on a wall's face `gap` under SERVO's -z face, along -x from its lead-in at x 8, and its holder: the
    wall, 3 thick, standing wall_into into the servo, with the rib fused on."""
    rib = crush_rib.Rib(f"rib {gap:g} off", Plane(origin=(8.0, 0, -5.0 - gap), x_dir=(-1, 0, 0), z_dir=(0, 0, 1)), 10.0)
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
