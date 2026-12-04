"""The twin-jaw gripper (the 2026-12-03 twin-jaw design): its gears' size, jaw B's pin, and the hold and teeth checks
(spec G1, G2, G6)."""
import math

import pytest
from build123d import Vector
from pytest import approx

from cad import arm, finray, so101, twin_jaw
from cad import params as P
from cad.twin_jaw import (BORE, gear_choice, gear_inner_y, gripper_torque_cap, hold_lever_mm, hold_margin,
                          housing_min_y, involute, item_friction, jaw_b_torque_nm, lewis_y, max_face_mm,
                          pin_clearance_mm, pitch_radius, profile_shift, teeth_torque_nm, tooth_stress_mpa)
from hexapod.arm import GRAVITY
from hexapod.config import arm_servo

needs_steps = pytest.mark.skipif(not so101.official_steps_present(), reason=arm.official_steps_missing())
needs_blade = pytest.mark.skipif(not so101.finray_present(), reason=f"no Fin-Ray STLs: {finray.FETCH}")


# --- the gears (spec G2) ---

@pytest.mark.parametrize("m, n", [(1.0, 40), (2.0, 20), (1.5, 27)])
def test_profile_shift_meets_the_centre_distance(m, n):
    alpha = math.radians(20.0)
    assert involute(alpha) == approx(0.014904, abs=1e-6)        # inv 20 deg, the involute function's table
    x = profile_shift(m, n, 20.2)
    working = math.acos(m * n * math.cos(alpha) / 40.4)
    assert involute(working) - involute(alpha) == approx(2 * math.tan(alpha) * x / n, abs=1e-12)
    if (m, n) == (1.0, 40):
        assert x > 0            # 40 teeth of module 1 span 40 mm, under the 40.4 between the hinges: shifted out
    if (m, n) == (1.5, 27):
        assert x < 0            # 27 of module 1.5 span 40.5, over it: shifted in


def test_lewis_y_is_the_table():
    assert lewis_y(40) == approx(0.384 + 2 / 5 * 0.013)
    assert lewis_y(20) == 0.322 and lewis_y(12) == 0.245
    with pytest.raises(ValueError):
        lewis_y(11)


def test_tooth_stress_is_lewis():
    """Lewis, scaled by (s0 / s)^2 for the real tooth: s0 = pi m / 2, s = m (pi / 2 + 2 x tan 20) - TWIN_GEAR_THIN."""
    assert P.TWIN_GEAR_THIN == 0.15 and P.TWIN_PRESSURE_DEG == 20.0
    # 1.47 N m at r 20.2 mm: F_t = 1.47 / 0.0202 = 72.77 N; m 1, N 40, face 6: Y(40) = 0.384 + 2/5 * 0.013 = 0.3892,
    # Lewis = 72.77 / (6 * 1 * 0.3892) = 72.77 / 2.3352 = 31.163 MPa. Shift x = +0.2073 (40 teeth span 40 < 40.4):
    # s = 1 * (1.5708 + 2 * 0.2073 * 0.36397) - 0.15 = 1.5708 + 0.1509 - 0.15 = 1.5717, s0 = 1.5708,
    # factor (1.5708 / 1.5717)^2 = 0.99885: sigma = 31.163 * 0.99885 = 31.128 MPa
    assert tooth_stress_mpa(1.0, 40, 6.0, 1.47, 20.2) == approx(31.128, abs=0.001)
    # A negative shift: 2.94 N m at r 20.7: F_t = 2.94 / 0.0207 = 142.03 N; m 2, N 21, face 6: Y(21) = 0.328,
    # Lewis = 142.03 / (6 * 2 * 0.328) = 142.03 / 3.936 = 36.085 MPa. Shift x = -0.14147 (21 teeth span 42 > 41.4):
    # s = 2 * (1.5708 - 2 * 0.14147 * 0.36397) - 0.15 = 2 * (1.5708 - 0.10298) - 0.15 = 2.9356 - 0.15 = 2.7856,
    # s0 = 3.1416, factor (3.1416 / 2.7856)^2 = 1.2719: sigma = 36.085 * 1.2719 = 45.896 MPa
    assert tooth_stress_mpa(2.0, 21, 6.0, 2.94, 20.7) == approx(45.896, abs=0.001)


def test_gear_choice_is_params():
    got = gear_choice()
    assert got == (P.TWIN_MODULE, P.TWIN_TEETH, P.TWIN_FACE), \
        f"P.TWIN_MODULE, P.TWIN_TEETH, P.TWIN_FACE are {(P.TWIN_MODULE, P.TWIN_TEETH, P.TWIN_FACE)}; measured {got}"
    assert P.TWIN_TEETH == round(2 * P.TWIN_PITCH_R / P.TWIN_MODULE)


def test_gear_choice_names_each_module_when_none_passes(monkeypatch):
    monkeypatch.setattr(P, "TWIN_MODULES", (1.0,))
    # module 1 on R 20.7: round(41.4) = 41 teeth, at face 6 (the widest that fits) 60.4 MPa (P.TWIN_MODULE's comment)
    with pytest.raises(ValueError, match=r"module 1 \(41 teeth\) 60\.4 MPa"):
        gear_choice()


def test_gear_choice_records_a_module_that_cannot_be_cut(monkeypatch):
    """A module whose stress can't be had (5: round(41.4 / 5) = 8 teeth, under the Lewis table's 12) goes in the
    record, and the search goes on to the next."""
    monkeypatch.setattr(P, "TWIN_MODULES", (5.0, 2.0))
    assert gear_choice() == (2.0, 21, 6.0)
    monkeypatch.setattr(P, "TWIN_MODULES", (5.0,))
    with pytest.raises(ValueError, match=r"module 5 \(8 teeth\).*not 8"):
        gear_choice()


def test_teeth_within_the_in_layer_yield():
    """Hard (spec G6, D2): the whole stall crosses the mesh while an off-centre item meets one jaw alone."""
    assert teeth_torque_nm() == arm_servo("gripper").stall_torque
    assert jaw_b_torque_nm() == teeth_torque_nm() / 2
    assert tooth_stress_mpa(P.TWIN_MODULE, P.TWIN_TEETH, P.TWIN_FACE, teeth_torque_nm()) <= P.PETG_YIELD_MPA


def test_face_fits_inside_the_housing():
    assert P.TWIN_FACE_MIN <= P.TWIN_FACE <= max_face_mm()


# --- the band beside the servo, the housing and the pin (spec G2, R1) ---

@needs_steps
def test_gear_band_clears_the_servo():
    got = gear_inner_y()
    assert got == approx(P.TWIN_GEAR_Y, abs=0.01), f"P.TWIN_GEAR_Y is {P.TWIN_GEAR_Y}; measured {got}"


@needs_steps
def test_housing_width_is_measured():
    assert housing_min_y() == approx(P.TWIN_HOUSING_MIN_Y, abs=0.01)


@needs_steps
def test_bore_is_the_steps():
    follower = twin_jaw.stock_solid(twin_jaw.FOLLOWER)
    y, z, r = BORE
    for k in range(8):
        a = k * math.pi / 4
        for radius, inside in ((r - 0.1, False), (r + 0.5, True)):
            p = Vector(-25.0, y + radius * math.cos(a), z + radius * math.sin(a))
            assert follower.is_inside(p) == inside, (radius, k)


@needs_steps
def test_pitch_radius_is_the_search_result():
    assert pitch_radius() == P.TWIN_PITCH_R
    servo, bore = pin_clearance_mm(P.TWIN_PITCH_R)
    assert servo >= P.SERVO_CLEAR and bore >= P.MIN_WALL, (servo, bore)
    if P.TWIN_PITCH_R > twin_jaw.hinge_a()[0]:          # grown past the search's start: the step before fails
        servo, bore = pin_clearance_mm(P.TWIN_PITCH_R - P.TWIN_R_STEP)
        assert servo < P.SERVO_CLEAR or bore < P.MIN_WALL, (servo, bore)


# --- the hold (spec G6, R7) ---

def test_item_friction_is_the_sims():
    assert item_friction() == 1.0           # neither geom sets friction: MuJoCo's default


def test_item_friction_names_what_it_cannot_find(monkeypatch):
    monkeypatch.setattr(twin_jaw, "_gripper_links", lambda: ("no_such_link",))
    with pytest.raises(ValueError, match="no body 'arm_no_such_link'"):
        item_friction()
    monkeypatch.undo()
    from hexapod.model_builder import load_model
    from hexapod.config import RobotConfig
    monkeypatch.setattr(twin_jaw, "_sim_model", lambda: load_model(RobotConfig()))      # no item in it
    with pytest.raises(ValueError, match="no geom 'item'"):
        item_friction()


def test_lookups_name_what_is_missing():
    with pytest.raises(ValueError, match="no link 'no_such_link'"):
        twin_jaw._official("no_such_link")
    with pytest.raises(ValueError, match="no mesh 'no_such_mesh'"):
        twin_jaw.stock_solid("no_such_mesh")


def test_gripper_torque_cap_is_the_actuators():
    assert gripper_torque_cap() == approx(arm_servo("gripper").stall_torque)


@needs_blade
def test_hold_lever_is_measured():
    assert hold_lever_mm() == approx(P.TWIN_HOLD_LEVER, abs=0.1)


def test_hold_margin_at_least_two(monkeypatch):
    """Hard (spec G6): at the gripper's torque cap, friction on both jaws holds the 150 g item with a margin of 2."""
    assert hold_margin() >= P.TWIN_HOLD_MARGIN
    assert GRAVITY == 9.81 and P.ARM_ITEM_MASS_G == 150.0
    monkeypatch.setattr(twin_jaw, "item_friction", lambda: 0.5)
    monkeypatch.setattr(twin_jaw, "gripper_torque_cap", lambda: 2.0)
    monkeypatch.setattr(P, "TWIN_HOLD_LEVER", 100.0)
    # mu tau / (L m g) = 0.5 * 2.0 N m / (0.100 m * 0.150 kg * 9.81 m/s^2) = 1.0 / 0.14715 = 6.7958
    assert hold_margin() == approx(6.7958, abs=1e-4)
