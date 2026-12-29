"""The twin-jaw gripper (the 2026-12-03 twin-jaw design): its gears' size, jaw B's pin and the stack along it, the
jaws' mirror, jaw B's swing room, the parts' STLs and check rows, the hold and teeth checks, the range and the finger
gaps, the wrist roll's window, and the collision boxes and the tool point (spec G1 to G6, G8 to G10; rulings
S30, S31). Since the 2026-12-06 claw design each jaw carries one TPU claw (cad.claw, cad.parts.gripper_claw) in place
of its two Fin-Ray blades: its mount and screw stack (K2, P2), where it meets the other (K4), its finger box (K7, P4)
and the masses (P5)."""
import math
import struct

import numpy as np
import pytest
from build123d import Edge, Location, Plane, Vector
from pytest import approx

from cad import arm, checks, claw, so101, twin_jaw, urdf
from cad import params as P
from cad.parts import gripper_claw
from cad.twin_jaw import (BORE, gear_choice, gear_inner_y, gripper_torque_cap, hold_lever_mm, hold_margin,
                          housing_min_y, involute, item_friction, jaw_b_torque_nm, lewis_y, max_face_mm,
                          pin_clearance_mm, pitch_radius, profile_shift, teeth_torque_nm, tooth_stress_mpa)
from hexapod import arm as harm
from hexapod.arm import GRAVITY
from hexapod.config import arm_servo

needs_steps = pytest.mark.skipif(not so101.official_steps_present(), reason=arm.official_steps_missing())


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
    # The gears as they are, 20 teeth (the joint-fits design, 2026-12-29): Y(20) = 0.322, Lewis = 142.03 / (12 * 0.322)
    # = 36.757 MPa. Shift x = +0.39148 (20 teeth span 40 < 41.4): s = 2 * (1.5708 + 2 * 0.39148 * 0.36397) - 0.15 =
    # 2 * (1.5708 + 0.28497) - 0.15 = 3.5615, factor (3.1416 / 3.5615)^2 = 0.77809: sigma = 36.757 * 0.77809 = 28.600
    assert tooth_stress_mpa(2.0, 20, 6.0, 2.94, 20.7) == approx(28.600, abs=0.001)


def test_gear_choice_is_params():
    got = gear_choice()
    assert got == (P.TWIN_MODULE, P.TWIN_TEETH, P.TWIN_FACE), \
        f"P.TWIN_MODULE, P.TWIN_TEETH, P.TWIN_FACE are {(P.TWIN_MODULE, P.TWIN_TEETH, P.TWIN_FACE)}; measured {got}"
    assert P.TWIN_TEETH == math.floor(2 * P.TWIN_PITCH_R / P.TWIN_MODULE) == 20
    assert profile_shift(P.TWIN_MODULE, P.TWIN_TEETH, P.TWIN_PITCH_R) > 0       # shifted out: a wider tooth


def test_gear_choice_takes_the_lowest_stress(monkeypatch):
    """The joint-fits design (2026-12-29): of the modules that pass at the narrowest face, the least stressed, not the
    smallest: 1.5 (27 teeth) passes too, at 38.3 MPa, and 2 (20 teeth) takes 28.6. The modules' order doesn't matter."""
    assert tooth_stress_mpa(1.5, 27, 6.0, 2.94, 20.7) == approx(38.270, abs=0.001) and 38.270 < P.PETG_YIELD_MPA
    for modules in ((1.5, 2.0), (2.0, 1.5)):
        monkeypatch.setattr(P, "TWIN_MODULES", modules)
        assert gear_choice() == (2.0, 20, 6.0)
    monkeypatch.setattr(P, "TWIN_MODULES", (1.0, 1.25, 1.5))
    assert gear_choice() == (1.5, 27, 6.0)


def test_gear_choice_takes_the_narrowest_face(monkeypatch):
    """The face comes before the stress: with 0.1 mm steps 6.0, 6.1 and 6.2 all fit (max_face_mm 6.2) and pass, and a
    wider one is less stressed, but 6.0 is picked."""
    monkeypatch.setattr(P, "TWIN_FACE_STEP", 0.1)
    assert twin_jaw._faces() == approx([6.0, 6.1, 6.2])
    assert gear_choice() == (2.0, 20, 6.0)


def test_gear_choice_names_each_module_when_none_passes(monkeypatch):
    monkeypatch.setattr(P, "TWIN_MODULES", (1.0,))
    # module 1 on R 20.7: floor(41.4) = 41 teeth, at face 6 (the widest that fits) 60.4 MPa (P.TWIN_MODULE's comment)
    with pytest.raises(ValueError, match=r"module 1 \(41 teeth\) 60\.4 MPa"):
        gear_choice()


def test_gear_choice_records_a_module_that_cannot_be_cut(monkeypatch):
    """A module whose stress can't be had (5: floor(41.4 / 5) = 8 teeth, under the Lewis table's 12) goes in the
    record, and the search goes on to the next."""
    monkeypatch.setattr(P, "TWIN_MODULES", (5.0, 2.0))
    assert gear_choice() == (2.0, 20, 6.0)
    monkeypatch.setattr(P, "TWIN_MODULES", (5.0,))
    with pytest.raises(ValueError, match=r"module 5 \(8 teeth\).*not 8"):
        gear_choice()


def test_teeth_within_the_in_layer_yield():
    """Hard (spec G6, D2): the whole stall crosses the mesh while an off-centre item meets one jaw alone."""
    assert teeth_torque_nm() == arm_servo("gripper").stall_torque
    assert jaw_b_torque_nm() == teeth_torque_nm() / 2
    stress = tooth_stress_mpa(P.TWIN_MODULE, P.TWIN_TEETH, P.TWIN_FACE, teeth_torque_nm())
    assert stress == approx(28.6, abs=0.05) and stress <= P.PETG_YIELD_MPA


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


# --- the jaws' frames and the gear sectors (spec G1, G2, R5, R6) ---

def _travel_degrees() -> list[float]:
    """Every whole degree in P.TWIN_TRAVEL_DEG, and both its ends."""
    lo, hi = P.TWIN_TRAVEL_DEG
    return sorted({lo, hi, *map(float, range(math.ceil(lo), math.floor(hi) + 1))})


def _turn_z(deg: float) -> np.ndarray:
    c, s = math.cos(math.radians(deg)), math.sin(math.radians(deg))
    return np.array([[c, -s, 0, 0], [s, c, 0, 0], [0, 0, 1, 0], [0, 0, 0, 1.0]])


def test_jaw_names():
    assert twin_jaw.JAWS == ("gripper_jaw_a", "gripper_jaw_b")
    assert twin_jaw.JAW_LINK == {"gripper_jaw_a": "moving_jaw_so101_v1", "gripper_jaw_b": so101.JAW_B}
    assert twin_jaw.JAW_SIGN == {"gripper_jaw_a": 1, "gripper_jaw_b": -1}


def test_jaw_frames_mirror():
    """Jaw B's link frame is jaw A's mirrored in the plane x = mirror_x() (M), its x axis turned back (D) so the frame
    stays right-handed, at every gripper angle (spec G1, R6)."""
    # mirror_x: the moving jaw's x, 20.2, less TWIN_PITCH_R 20.7: -0.5
    assert twin_jaw.mirror_x() == approx(-0.5, abs=1e-9)
    mirror = np.eye(4)
    mirror[0, 0], mirror[0, 3] = -1.0, 2 * twin_jaw.mirror_x()
    flip = np.diag([-1.0, 1.0, 1.0, 1.0])
    mj = next(l for l in so101.official_links() if l.name == twin_jaw.MOVING)
    w, x, y, z = np.asarray(mj.quat) / np.linalg.norm(mj.quat)
    official = np.eye(4)
    official[:3, :3] = [[1 - 2 * (y * y + z * z), 2 * (x * y - w * z), 2 * (x * z + w * y)],
                        [2 * (x * y + w * z), 1 - 2 * (x * x + z * z), 2 * (y * z - w * x)],
                        [2 * (x * z - w * y), 2 * (y * z + w * x), 1 - 2 * (x * x + y * y)]]
    official[:3, 3] = np.asarray(mj.pos) * 1000
    assert twin_jaw.jaw_frames(0.0)[twin_jaw.MOVING] == approx(official, abs=1e-12)
    for deg in (-20.0, 0.0, 35.5, 100.0):
        frames = twin_jaw.jaw_frames(deg)
        assert set(frames) == {twin_jaw.MOVING, so101.JAW_B}
        assert frames[twin_jaw.MOVING] == approx(official @ _turn_z(deg), abs=1e-12)    # the joint's axis is z
        assert frames[so101.JAW_B] == approx(mirror @ frames[twin_jaw.MOVING] @ flip, abs=1e-6), deg


def test_mesh_frames_carry_the_stock_jaws_mesh_pose():
    """Each jaw part sits in its link as the stock moving jaw's mesh does: (0, 0, 18.9) mm, unturned."""
    for deg in (-20.0, 35.5):
        links, meshes = twin_jaw.jaw_frames(deg), twin_jaw.mesh_frames(deg)
        assert set(meshes) == set(twin_jaw.JAWS)
        for jaw in twin_jaw.JAWS:
            want = links[twin_jaw.JAW_LINK[jaw]] @ np.array([[1, 0, 0, 0], [0, 1, 0, 0], [0, 0, 1, 18.9],
                                                            [0, 0, 0, 1.0]])
            assert meshes[jaw] == approx(want, abs=1e-9), jaw


def test_band():
    # TWIN_GEAR_Y -18.1 less TWIN_FACE 6: y -24.1 to -18.1. The jaws' mesh z runs along gripper -y from the mesh
    # origin's y, 18.8 - 18.9 = -0.1: z = -0.1 - y, so 18.0 to 24.0.
    assert twin_jaw.band_y() == approx((-24.1, -18.1), abs=1e-9)
    assert twin_jaw.band_mesh_z() == approx((18.0, 24.0), abs=1e-6)


def _rot(quat) -> np.ndarray:
    """A quaternion (w, x, y, z) as a 3x3 rotation (normalised first)."""
    w, x, y, z = np.asarray(quat, dtype=float) / np.linalg.norm(quat)
    return np.array([[1 - 2 * (y * y + z * z), 2 * (x * y - w * z), 2 * (x * z + w * y)],
                     [2 * (x * y + w * z), 1 - 2 * (x * x + z * z), 2 * (y * z - w * x)],
                     [2 * (x * z - w * y), 2 * (y * z + w * x), 1 - 2 * (x * x + y * y)]])


def test_mirror_solid_negates_mesh_x():
    from build123d import Box
    got = twin_jaw.mirror_solid(Box(2, 4, 6).moved(Location((2.0, 1.0, 3.0))))     # x 1..3, y -1..3, z 0..6
    assert got.is_valid and got.volume == approx(48.0, abs=1e-9)
    box = got.bounding_box()
    assert (box.min.X, box.max.X, box.min.Y, box.max.Y, box.min.Z, box.max.Z) == approx((-3, -1, -1, 3, 0, 6), abs=1e-9)


MIRROR_FUZZ_MM = 1e-3      # mm: the cut's fuzzy tolerance in test_jaw_b_claw_is_jaw_as_mirrored. The jaws' frames mirror
                           # each other to about 1e-5 mm (the XML's six-digit quaternions: the claws' B-rep vertices
                           # agree to 9.5e-6), and OCC's exact cut of two solids whose faces lie that near returns the
                           # whole solid; at 1e-3 it reads 0, a 0.1 mm shift still leaves 200 mm^3 or more, and the
                           # claw unturned on jaw B 5020


def _cut_volume(a, b) -> float:
    """mm^3: a less b, the boolean run with MIRROR_FUZZ_MM's fuzzy tolerance."""
    from OCP.BRepAlgoAPI import BRepAlgoAPI_Cut
    op = BRepAlgoAPI_Cut()
    op.SetFuzzyValue(MIRROR_FUZZ_MM)
    return a._bool_op((a,), (b,), op).volume


@pytest.mark.parametrize("deg", [-4.0, 0.0, 25.0, 60.0, 96.0])
def test_jaw_b_claw_is_jaw_as_mirrored(deg):                     # Review Focus 1: solids, not tessellations, which
    claw = gripper_claw.build().solid                            # needn't be symmetric even when the solid is
    frames = twin_jaw.mesh_frames(deg)
    placed = {jaw: claw.moved(twin_jaw.location(frames[jaw] @ harm._pose(np.asarray(pos, dtype=float), quat)))
              for jaw, ((pos, quat),) in P.TWIN_CLAW_POSES.items()}
    mirrored = placed["gripper_jaw_a"].mirror(Plane.YZ.offset(twin_jaw.mirror_x()))
    assert _cut_volume(mirrored, placed["gripper_jaw_b"]) < 1e-3 * claw.volume
    assert _cut_volume(placed["gripper_jaw_b"], mirrored) < 1e-3 * claw.volume


def test_claw_poses():
    """Plan P1: one claw part per jaw, jaw A's as built (its mesh frame is the claw's) and jaw B's turned a half turn
    about its mesh y, which, the claw being its own mirror through its mid-width, is jaw A's mirrored in x."""
    assert P.TWIN_CLAW_POSES == {"gripper_jaw_a": (((0.0, 0.0, 0.0), (1.0, 0.0, 0.0, 0.0)),),
                                 "gripper_jaw_b": (((0.0, 0.0, 0.0), (0.0, 0.0, 1.0, 0.0)),)}
    assert twin_jaw.CLAW == "gripper_claw" and P.CLAW_SCREWS == 4


def test_gear_radii():
    assert (P.TWIN_MODULE, P.TWIN_TEETH, P.TWIN_PITCH_R, P.TWIN_PRESSURE_DEG, P.TWIN_GEAR_THIN) == (2.0, 20, 20.7, 20.0,
                                                                                                    0.15)
    g = twin_jaw.gear_radii()
    assert set(g) == {"r", "rb", "rf", "ra", "x", "s"}
    # m 2, N 20, R 20.7, a 20 deg:
    # r = 2 * 20 / 2 = 20.0; rb = 20 cos 20 = 20 * 0.9396926 = 18.793852
    # x: cos a' = 2 * 20 * cos 20 / (2 * 20.7) = 37.587705 / 41.4 = 0.9079156, a' = 24.7811 deg, inv a' = 0.0291530,
    #    inv 20 = 0.0149044: x = 20 * (0.0291530 - 0.0149044) / (2 tan 20) = 20 * 0.0142486 / 0.7279405 = 0.391476
    # rf = 20 - 2 * (1.25 - 0.391476) = 20 - 1.717047 = 18.282953
    # ra = min(20 + 2 * (1 + 0.391476), 41.4 - 18.282953 - 0.25 * 2) = min(22.782953, 22.617047) = 22.617047
    # s = 2 * (pi / 2 + 2 * 0.391476 * tan 20) - 0.15 = 2 * (1.5707963 + 0.2849716) - 0.15 = 3.7115358 - 0.15
    #   = 3.561536
    assert g["r"] == 20.0
    assert g["rb"] == approx(18.793852, abs=1e-6)
    assert g["x"] == approx(0.391476, abs=1e-6)
    assert g["rf"] == approx(18.282953, abs=1e-6)
    assert twin_jaw.sector_inner_r() == approx(14.282953, abs=1e-6)     # the sector's inner edge: rf - 2 m, 2 m = 4
    assert g["ra"] == approx(22.617047, abs=1e-6)
    assert g["s"] == approx(3.561536, abs=1e-6)
    assert g["ra"] <= 2 * P.TWIN_PITCH_R - g["rf"] - 0.25 * P.TWIN_MODULE + 1e-9
    assert 2 * twin_jaw.tooth_half_angle(g["r"]) * g["r"] == approx(g["s"])      # the drawn tooth is G6's (S18)
    assert twin_jaw.tooth_half_angle(g["rf"]) == twin_jaw.tooth_half_angle(g["rb"])     # radial below the base circle
    assert 2 * g["ra"] * twin_jaw.tooth_half_angle(g["ra"]) == approx(1.104, abs=0.001)     # mm, the tip: two 0.4 lines
    assert 2 * g["ra"] * twin_jaw.tooth_half_angle(g["ra"]) >= 0.8                          # and more, not pointed


def test_teeth_hand_over_smoothly():
    """The contact ratio (the arc of action over the pitch) stays 1.2 or more: the next pair of teeth is in mesh before
    one leaves it. 2 sqrt(ra^2 - rb^2) - 2 R sin a' over pi m cos a: 2 * 12.582 - 17.353 = 7.811 over 5.904 = 1.323."""
    g = twin_jaw.gear_radii()
    working = math.acos(g["rb"] / P.TWIN_PITCH_R)
    approach = math.sqrt(g["ra"] ** 2 - g["rb"] ** 2)
    ratio = ((2 * approach - 2 * P.TWIN_PITCH_R * math.sin(working))
             / (math.pi * P.TWIN_MODULE * math.cos(math.radians(P.TWIN_PRESSURE_DEG))))
    assert ratio == approx(1.323, abs=0.001) and ratio >= 1.2


def test_root_fillet_joins_the_flank_to_the_root():
    """The joint-fits design (2026-12-29): an arc of TWIN_ROOT_FILLET (0.6 mm) in each tooth's root corner, tangent to
    the root circle and to the flank. Its centre is 0.6 outside the root circle, on the flank moved out by 0.6: on an
    involute that is the same involute turned by 0.6 / rb about the hinge. It joins the flank at rho 18.834, well under
    the least radius the other gear's teeth touch (19.390), so the flank they roll on is as it was."""
    f, g = P.TWIN_ROOT_FILLET, twin_jaw.gear_radii()
    assert f == 0.6
    turn, rho = twin_jaw.root_fillet()
    centre = g["rf"] + f
    assert turn == approx(twin_jaw.tooth_half_angle(centre) + f / g["rb"])
    assert math.degrees(turn) == approx(7.767, abs=1e-3)
    assert turn < math.pi / P.TWIN_TEETH                                   # two fillets fit in a space: 7.77 of 9 deg
    c = np.array([centre * math.cos(turn), centre * math.sin(turn)])
    radii = np.linspace(g["rb"], g["ra"], 20001)
    half = np.array([twin_jaw.tooth_half_angle(r) for r in radii])
    far = np.hypot(radii * np.cos(half) - c[0], radii * np.sin(half) - c[1])
    assert far.min() == approx(f, abs=1e-6)                                   # touches the flank, doesn't cut it
    assert radii[far.argmin()] == approx(rho, abs=1e-3) and rho == approx(18.834, abs=1e-3)
    reach = 2 * math.sqrt(P.TWIN_PITCH_R ** 2 - g["rb"] ** 2) - math.sqrt(g["ra"] ** 2 - g["rb"] ** 2)
    assert rho < math.hypot(g["rb"], reach) == approx(19.390, abs=1e-3)


def test_root_fillet_on_a_radial_flank(monkeypatch):
    """With the base circle well outside the root (21 teeth: rb 19.734, rf 18.217) the fillet's centre lies under the
    base circle, where the flank is radial: its arc is tangent to that line, at sqrt((rf + f)^2 - f^2)."""
    monkeypatch.setattr(P, "TWIN_TEETH", 21)
    g, f = twin_jaw.gear_radii(), P.TWIN_ROOT_FILLET
    turn, rho = twin_jaw.root_fillet()
    assert rho == approx(math.sqrt((g["rf"] + f) ** 2 - f ** 2)) and rho < g["rb"]
    assert (g["rf"] + f) * math.sin(turn - twin_jaw.tooth_half_angle(g["rb"])) == approx(f)


def test_root_fillet_must_fit(monkeypatch):
    monkeypatch.setattr(P, "TWIN_ROOT_FILLET", 1.2)
    with pytest.raises(ValueError, match="TWIN_ROOT_FILLET"):
        twin_jaw.root_fillet()


def test_sector_profile_has_the_root_fillets():
    """On the profile: beside each whole tooth, on both sides, points at 0.6 from the fillet's centre from the root
    circle up to the flank, and none nearer; the arc turns by no more than FILLET_STEP_DEG a point."""
    g, f = twin_jaw.gear_radii(), P.TWIN_ROOT_FILLET
    turn, _rho = twin_jaw.root_fillet()
    for jaw in twin_jaw.JAWS:
        pts = twin_jaw.sector_profile(jaw)
        for c in twin_jaw._tooth_centres(jaw):
            for side in (-1, 1):
                a = c + side * turn
                at = (g["rf"] + f) * np.array([math.cos(a), math.sin(a)])
                far = np.hypot(*(pts - at).T)
                assert far.min() >= f - 1e-9, (jaw, c, side)
                on = pts[np.isclose(far, f, atol=1e-9)] - at
                bearings = np.sort(np.unwrap(np.arctan2(on[:, 1], on[:, 0])))
                assert bearings[-1] - bearings[0] > math.radians(60), (jaw, c, side)
                assert np.diff(bearings).max() <= math.radians(twin_jaw.FILLET_STEP_DEG) + 1e-9, (jaw, c, side)


def _claw_least_x(deg: float) -> float:
    """mm: the least gripper x of jaw A's claw (P.TWIN_CLAW_POSES) at gripper angle deg, placed by build123d Locations
    (not closing_bound_deg's own arithmetic)."""
    solid, frame = gripper_claw.build().solid, twin_jaw.mesh_frames(deg)[twin_jaw.JAWS[0]]
    return min(solid.moved(twin_jaw.location(frame @ harm._pose(np.asarray(pos, dtype=float), quat))).bounding_box().min.X
               for pos, quat in P.TWIN_CLAW_POSES[twin_jaw.JAWS[0]])


def test_travel_starts_where_the_claws_meet():
    """S24, K4: the gripper closes no further than where jaw A's claw reaches the mirror plane (x = mirror_x() in the
    gripper frame): past it it would pass into jaw B's, its mirror image. That is cad.claw.meet_deg(), -4.540 deg
    (measured: the tip corner is put on the plane at CLAW_MEET_AT_DEG), inside CLAW_MEET_DEG; the travel starts at the
    whole degree at or below it, -5, as before."""
    bound = twin_jaw.closing_bound_deg()
    assert bound == claw.meet_deg()
    assert bound == approx(P.CLAW_MEET_AT_DEG, abs=1e-3) and P.CLAW_MEET_AT_DEG == -4.54
    assert _claw_least_x(bound - 0.01) < twin_jaw.mirror_x() < _claw_least_x(bound + 0.01)
    assert P.TWIN_TRAVEL_DEG == (-5.0, 100.0)
    assert P.TWIN_TRAVEL_DEG[0] <= bound < P.TWIN_TRAVEL_DEG[0] + 1


def test_sector_covers_the_travel():
    """At both ends of the travel, widened by the extra teeth, the mesh point lies on each jaw's sector: at its ends.
    To 1e-5 deg, not 1e-6 (as S2 for the frames): the official quaternion's +-1.85362e-08 terms turn the mesh frame in
    its own x-y plane by 4 * 0.707107 * 1.85362e-08 = 5.24e-08 rad = 3.0e-06 deg."""
    tol = 1e-5
    extra = P.TWIN_SECTOR_EXTRA_TEETH * 360 / P.TWIN_TEETH
    point = np.array([twin_jaw.mirror_x(), 0.0, twin_jaw.hinge_a()[1], 1.0])
    for jaw in twin_jaw.JAWS:
        lo, hi = twin_jaw.sector_bearings_deg(jaw)
        assert lo < hi
        got = []
        for theta in (P.TWIN_TRAVEL_DEG[0] - extra, P.TWIN_TRAVEL_DEG[1] + extra):
            local = np.linalg.inv(twin_jaw.mesh_frames(theta)[jaw]) @ point
            bearing = math.degrees(math.atan2(local[1], local[0]))
            mid = (lo + hi) / 2
            bearing = mid + (bearing - mid + 180) % 360 - 180         # the turn of it nearest the sector's middle
            assert lo - tol <= bearing <= hi + tol, (jaw, theta, bearing, lo, hi)
            got.append(bearing)
        assert sorted(got) == approx([lo, hi], abs=tol), jaw


def test_sector_profile_is_the_toothed_rim():
    g = twin_jaw.gear_radii()
    for jaw in twin_jaw.JAWS:
        pts = twin_jaw.sector_profile(jaw)
        assert pts.ndim == 2 and pts.shape[1] == 2
        rho = np.hypot(pts[:, 0], pts[:, 1])
        assert rho.min() == approx(twin_jaw.sector_inner_r(), abs=1e-9)
        assert rho.max() == approx(g["ra"], abs=1e-9)
        bearings = np.degrees(np.arctan2(pts[:, 1], pts[:, 0]))
        lo, hi = twin_jaw.sector_bearings_deg(jaw)
        mid = (lo + hi) / 2
        bearings = mid + (bearings - mid + 180) % 360 - 180
        assert bearings.min() == approx(lo, abs=1e-9) and bearings.max() == approx(hi, abs=1e-9)
        tips = np.isclose(rho, g["ra"], atol=1e-9)
        teeth = np.count_nonzero(tips[1:] & ~tips[:-1]) + int(tips[0])
        assert teeth == 9, jaw        # 20 teeth to the turn, 18 deg apart, over 177 deg (105 of travel + 4 teeth):
        # whole teeth only, each with its root fillets 7.767 deg either side of its centre. A's centres 54..198 (36
        # and 216 overhang 44..221), B's -27..117 (in -41..136)


def test_teeth_mesh_without_interference():
    """No overlap and a gap at every whole degree; the least gap is the designed backlash on one side.

    Each tooth is thinned by TWIN_GEAR_THIN (0.15) at its reference radius r 20.0 (R3), so at the working pitch radius
    R 20.7 the pair's circular backlash is 2 x 0.15 x (20.7 / 20.0) = 0.3105, split evenly between the two flanks
    while the jaws mirror; along the line of action (the working pressure angle, cos a' = 0.9079156, test_gear_radii)
    each side's gap is 0.15 x 1.035 x 0.9079156 = 0.140954. The sampled flanks' chords lie inside the involutes,
    so the profiles' least gap comes out a little wider."""
    bad, gaps = [], []
    for d in _travel_degrees():
        overlap, gap = twin_jaw.teeth_overlap_mm2(d), twin_jaw.teeth_gap_mm(d)
        gaps.append(gap)
        if not (overlap <= 1e-6 and 0 < gap <= 2 * P.TWIN_GEAR_THIN):
            bad.append((d, overlap, gap))
    assert not bad
    assert min(gaps) == approx(0.140954, abs=0.005)


def test_sector_solid_spans_the_band():
    for jaw in twin_jaw.JAWS:
        solid = twin_jaw.sector_solid(jaw)
        assert solid.is_valid
        box = solid.bounding_box()
        assert (box.min.Z, box.max.Z) == approx(twin_jaw.band_mesh_z(), abs=1e-6), jaw
        placed = solid.moved(twin_jaw.location(twin_jaw.mesh_frames(0.0)[jaw])).bounding_box()
        assert (placed.min.Y, placed.max.Y) == approx(twin_jaw.band_y(), abs=1e-5), jaw


@needs_steps
def test_peg_relief_is_measured():
    got = twin_jaw.peg_relief()
    want = (P.TWIN_RELIEF_R, P.TWIN_RELIEF_Y)
    assert got == approx(want, abs=1e-9), f"P.TWIN_RELIEF_R, P.TWIN_RELIEF_Y are {want}; measured {got}"


def test_peg_relief_sits_in_the_web():
    """The relief stays in jaw A's web, under the teeth's root, and inside the band (S19)."""
    g = twin_jaw.gear_radii()
    assert twin_jaw.sector_inner_r() < P.TWIN_RELIEF_R < g["rf"]
    assert twin_jaw.band_y()[0] < P.TWIN_RELIEF_Y < P.TWIN_GEAR_Y


def test_peg_relief_cuts_jaw_a_only():
    """A point in the relief (in jaw A's web, under its servo-side face) is outside jaw A's sector; its mirror is
    inside jaw B's (a plain extrusion, R5). Deeper in the web than the relief, jaw A is solid again."""
    a, b = (twin_jaw.sector_solid(jaw) for jaw in twin_jaw.JAWS)
    rho = (twin_jaw.sector_inner_r() + P.TWIN_RELIEF_R) / 2      # mid-web, under the relief
    z_face, z_far = twin_jaw.band_mesh_z()
    z_relief = twin_jaw.mesh_z(P.TWIN_RELIEF_Y)
    assert z_face < z_relief < z_far
    for bearing in (60.0, 180.0, 210.0):                     # inside jaw A's sector (44 to 221)
        x, y = rho * math.cos(math.radians(bearing)), rho * math.sin(math.radians(bearing))
        assert not a.is_inside(Vector(x, y, (z_face + z_relief) / 2)), bearing
        assert b.is_inside(Vector(-x, y, (z_face + z_relief) / 2)), bearing
        assert a.is_inside(Vector(x, y, (z_relief + z_far) / 2)), bearing


def test_sector_solids_are_copies():
    """sector_solid and sector_envelope cache their solids: moving what they hand out in place leaves the cache be."""
    for get in (twin_jaw.sector_solid, twin_jaw.sector_envelope):
        want = get("gripper_jaw_a").bounding_box()
        get("gripper_jaw_a").move(Location((7.0, 0.0, 0.0)))
        get("gripper_jaw_a").locate(Location((0.0, 5.0, 0.0)))
        got = get("gripper_jaw_a").bounding_box()
        assert (got.min.X, got.min.Y, got.max.X) == approx((want.min.X, want.min.Y, want.max.X), abs=1e-9), get


def test_sector_envelope_holds_every_angle():
    """sector_envelope is the sector revolved a full turn about its hinge: it holds the sector at every angle."""
    for jaw in twin_jaw.JAWS:
        solid, envelope = twin_jaw.sector_solid(jaw), twin_jaw.sector_envelope(jaw)
        assert envelope.is_valid
        assert (solid - envelope).volume < 1e-3, jaw
        box = envelope.bounding_box()
        assert (box.min.Z, box.max.Z) == approx(twin_jaw.band_mesh_z(), abs=1e-6), jaw
        assert box.max.X == approx(twin_jaw.gear_radii()["ra"], abs=1e-6), jaw


@needs_steps
def test_sectors_clear_the_servo():
    """R14, S20: the sectors in the band stay SERVO_CLEAR from the gripper servo over the whole travel: each sector
    revolved a full turn about its hinge (sector_envelope, every angle it can reach) against the placed servo."""
    servo = twin_jaw.stock_solid(twin_jaw.SERVO)
    gaps = {jaw: twin_jaw.sector_envelope(jaw).moved(twin_jaw.location(frame)).distance_to(servo)
            for jaw, frame in twin_jaw.mesh_frames(0.0).items()}
    assert all(gap >= P.SERVO_CLEAR - twin_jaw.CLEAR_TOL for gap in gaps.values()), gaps


# --- jaw A's makings: the stock hub, the claw's carrier and its mount, the band envelope (spec G4, K2, S23) ---

@needs_steps
def test_stock_hub_is_the_pivot():
    """The stock moving jaw's STEP within HORN_SEAT_MM (11) of the hinge: its horn seat, horn screws' holes and back
    pivot, 2804.2 mm^3 (measured), all within 11 of the mesh z axis."""
    hub = twin_jaw.stock_hub()
    assert hub.is_valid
    assert hub.volume == approx(2804.2, abs=1.0)
    assert max(math.hypot(v.X, v.Y) for v in hub.vertices()) <= 11.0 + 1e-6
    hub.move(Location((50.0, 0.0, 0.0)))                          # a copy: the cache stays put
    assert twin_jaw.stock_hub().bounding_box().max.X <= 11.0 + 1e-6


def test_carrier_extent():
    """MIN_WALL (3) round the near ear's clearance bores (r 1.7 at x -+6, y -25.5) across x and below them: x -+10.7,
    y down to -25.5 - 1.7 - 3 = -30.2; z between the ears' outer faces (CLAW_MOUNT["ears"]), -15.5 and 21."""
    assert P.MIN_WALL == 3.0
    assert twin_jaw.carrier_extent() == approx((10.7, -30.2, -15.5, 21.0), abs=1e-9)


def test_carrier_reaches_the_band():                             # P2: it fuses with the band arm as today
    assert twin_jaw.carrier_extent()[3] == P.CLAW_MOUNT["ears"][1] == 21.0


def test_claw_screw_stack():                                     # Review Focus 3
    L = twin_jaw.claw_screw_length()
    lo, hi = P.CLAW_MOUNT["ears"]
    slot_hi = P.CLAW_MOUNT["slot"][1]
    assert L in P.M3_LENGTHS
    assert lo + L - slot_hi >= P.CLAW_THREAD_MIN
    assert hi - (lo + L) >= P.CLAW_THREAD_FLOOR


def test_claw_screw_is_the_shortest_that_threads():
    """P2: an M3x35 from the near ear's face (z -15.5) reaches z 19.5: 9.0 into the far ear past the slot (z 10.5),
    and 1.5 short of its face (21). An M3x30 would thread 4.0, under CLAW_THREAD_MIN 6; with no stocked length that
    both threads and stops short, a ValueError names the stack."""
    assert twin_jaw.claw_screw_length() == 35
    assert P.M3_LENGTHS[P.M3_LENGTHS.index(35) - 1] == 30 and -15.5 + 30 - 10.5 < P.CLAW_THREAD_MIN


def test_claw_screw_length_names_the_stack(monkeypatch):
    monkeypatch.setattr(P, "M3_LENGTHS", (30, 40))       # 30 threads 4.0; 40 reaches 24.5, past the far face at 21
    with pytest.raises(ValueError, match=r"ears \(-15\.5, 21\.0\).*slot \(-10\.5, 10\.5\)"):
        twin_jaw.claw_screw_length()


def test_claw_bores_follow_the_stack():
    """P2: on each screw line (CLAW_MOUNT["lines"], x -+6, y -25.5), a CLAW_CLEAR_R bore through the near ear, from its
    outer face to the slot (z -15.5 to -10.5), then a CLAW_TAP_R tapped bore in the far ear from the slot's +z face to
    0.5 past the M3x35's tip (z 10.5 to 20.0): ((x, y), radius, (z0, z1)) each, exact (sums of the params)."""
    assert twin_jaw.claw_bores() == (
        ((-6.0, -25.5), 1.7, (-15.5, -10.5)), ((-6.0, -25.5), 1.2645, (10.5, 20.0)),
        ((6.0, -25.5), 1.7, (-15.5, -10.5)), ((6.0, -25.5), 1.2645, (10.5, 20.0)))


def test_mount_cuts_are_the_claw_mount():
    """The claw's mount (P2): its bores along mesh z (claw_bores), each open where it meets a face and the tapped one
    blind, its far end 0.5 past the screw's tip with the far ear whole past it out to its face at 21 (the tip into
    nothing: Review Focus 3); and the one slot (CLAW_MOUNT["slot"]), open through the carrier's -y face and its sides,
    up to the roof (y -22, where the claw's root seats)."""
    cuts = twin_jaw.mount_cuts()
    tip = P.CLAW_MOUNT["ears"][0] + twin_jaw.claw_screw_length()
    for (x, y), r, (z0, z1) in twin_jaw.claw_bores():
        mid = (z0 + z1) / 2
        assert cuts.is_inside(Vector(x + r - 0.05, y, mid)), (x, y, z0)
        assert not cuts.is_inside(Vector(x + r + 0.05, y, mid)), (x, y, z0)     # an ear's bore: the ear all round it
    for x, y in P.CLAW_MOUNT["lines"]:
        assert cuts.is_inside(Vector(x, y, tip + 0.4)) and not cuts.is_inside(Vector(x, y, tip + 0.6)), (x, y)
        assert not cuts.is_inside(Vector(x, y, P.CLAW_MOUNT["ears"][1] - 0.1)), (x, y)
    lo, hi = P.CLAW_MOUNT["slot"]
    mid = (lo + hi) / 2
    assert cuts.is_inside(Vector(0.0, -22.1, mid)) and not cuts.is_inside(Vector(0.0, -21.9, mid))
    assert cuts.is_inside(Vector(0.0, -30.5, mid))               # open through the -y face (y -30.2)
    assert cuts.is_inside(Vector(-10.9, -26.0, mid)) and cuts.is_inside(Vector(10.9, -26.0, mid))  # and the sides
    assert not cuts.is_inside(Vector(0.0, -26.0, lo - 0.1)) and not cuts.is_inside(Vector(0.0, -26.0, hi + 0.1))
    cuts.move(Location((0.0, 40.0, 0.0)))                        # a copy: the cache stays put
    assert twin_jaw.mount_cuts().bounding_box().max.Y <= -22.0 + 1e-6


def test_band_envelope_holds_every_angle():
    """A solid's part in the band (mesh z 18 to 24), outside pivot_r, revolved a full turn: a ring per stretch of z
    the solid's flat faces bound, from its least distance to the hinge there out past its farthest. Here a block at
    x 15..20, y -3..3, z 16..21 (half of it below the band) and a block at r 20 and more, z 19.7..24."""
    from build123d import Box
    solid = (Box(5, 6, 5).moved(Location((17.5, 0.0, 18.5))) + Box(4, 6, 4.3).moved(Location((-22.0, 0.0, 21.85))))
    env = twin_jaw.band_envelope(solid)
    for deg in (0.0, 37.0, 180.0, 271.0):
        inside = solid.moved(Location((0, 0, 0), (0, 0, deg))) & twin_jaw.about_z(40.0, 18.0, 24.0)
        assert (inside - env).volume <= 1e-6, deg
    box = env.bounding_box()
    assert (box.min.Z, box.max.Z) == approx((18.0, 24.0), abs=1e-6)
    for r, z, inside in ((14.9, 18.5, False), (15.1, 18.5, True), (14.9, 20.5, False), (15.1, 20.5, True),
                         (19.9, 22.5, False), (20.1, 22.5, True), (15.1, 17.5, False)):
        for a in (0.0, 2.0):                                       # any bearing: it is revolved
            assert env.is_inside(Vector(r * math.cos(a), r * math.sin(a), z)) == inside, (r, z, a)
    pivot = twin_jaw.band_envelope(solid, 17.0)                    # the first block from r 17 out
    assert not pivot.is_inside(Vector(16.9, 0, 18.5)) and pivot.is_inside(Vector(17.1, 0, 18.5))


def test_band_envelope_names_an_empty_band():
    """Nothing of the solid in the band (a block at z 8..12, under it), or nothing outside pivot_r there: ValueError."""
    from build123d import Box
    below = Box(4, 4, 4).moved(Location((15.0, 0.0, 10.0)))
    with pytest.raises(ValueError, match="nothing of the solid is in the gear band"):
        twin_jaw.band_envelope(below)
    near = Box(4, 4, 4).moved(Location((5.0, 0.0, 21.0)))         # in the band, but within r 7.3 of the hinge
    assert twin_jaw.band_envelope(near).volume > 0
    with pytest.raises(ValueError, match="nothing of the solid is in the gear band outside r 8"):
        twin_jaw.band_envelope(near, 8.0)


def test_swept_reach_turns_with_the_jaw():
    """servo_keepout's sweep (swept_reach) on a known outline: the square of corners (+-1, +-1) about the hinge, the
    jaw turning over gripper angles 0..30 deg. A ray of the jaw at bearing b meets the square's bearings b .. b + 30
    when the jaw turns +1 per gripper degree (jaw A, JAW_SIGN), b - 30 .. b when -1 (jaw B); the most the square
    reaches over that span is at one of its ends or at a corner inside it (45, 135, 225, 315 deg: sqrt 2). Along
    bearing t the square reaches 1 / max(|cos t|, |sin t|)."""
    ring = np.array([(1.0, -1.0), (1.0, 1.0), (-1.0, 1.0), (-1.0, -1.0)])      # counter-clockwise
    bearings = np.radians([20.0, 50.0, 300.0, 170.0, 340.0])
    travel = (0.0, math.radians(30.0))
    # +1: 20..50 holds the corner at 45: sqrt 2 = 1.414214; 50..80, its end at 50: 1 / sin 50 = 1.305407;
    #     300..330 holds 315: 1.414214; 170..200, its end at 200: 1 / cos 20 = 1.064178; 340..370, its end at 340:
    #     1 / cos 20 = 1.064178
    assert twin_jaw.swept_reach(ring, bearings, travel, 1) == approx(
        [1.414214, 1.305407, 1.414214, 1.064178, 1.064178], abs=1e-6)
    # -1: -10..20, its end at 20: 1.064178; 20..50 holds 45: 1.414214; 270..300, its end at 300: 1 / sin 60 =
    #     1.154701; 140..170, its end at 140: 1 / cos 40 = 1.305407; 310..340 holds 315: 1.414214
    assert twin_jaw.swept_reach(ring, bearings, travel, -1) == approx(
        [1.064178, 1.414214, 1.154701, 1.305407, 1.414214], abs=1e-6)


@needs_steps
def test_servo_keepout_is_the_shaft_jaws():
    """servo_keepout is for a jaw whose hinge the servo's outline surrounds: jaw A's, on its shaft. Jaw B's pin is
    outside the servo, so it has none (its carrier clears the servo on its own: test_jaw_b_clears_the_servo)."""
    with pytest.raises(ValueError, match="does not surround gripper_jaw_b's hinge"):
        twin_jaw.servo_keepout("gripper_jaw_b")


# --- jaw B's swing room, its pin, and the parts' files and rows (spec G3, G4, G10, R9, R11) ---

def test_swept_least_turns_with_the_jaw():
    """swept_reach's nearest counterpart, on an outline off the hinge: the square of corners (2, -1), (4, -1), (4, 1),
    (2, 1), which spans the bearings -26.565..26.565 deg (atan 1/2), the jaw turning over gripper angles 0..30 deg. A
    ray of the jaw at bearing b meets the square's bearings b .. b + 30 (sign +1) or b - 30 .. b (sign -1). It enters
    through the edge x = 2, at 2 / cos t along bearing t, least where t is nearest 0; where the span misses the square,
    nothing: inf."""
    inf = math.inf
    ring = np.array([(2.0, -1.0), (4.0, -1.0), (4.0, 1.0), (2.0, 1.0)])         # counter-clockwise
    bearings = np.radians([-10.0, 10.0, -40.0, 30.0, -60.0])
    travel = (0.0, math.radians(30.0))
    # +1: -10..20 holds 0: 2; 10..40, nearest 0 at 10: 2 / cos 10 = 2.030853; -40..-10, at -10: 2.030853; 30..60 and
    #     -60..-30 miss the square
    assert twin_jaw.swept_least(ring, bearings, travel, 1) == approx([2.0, 2.030853, 2.030853, inf, inf], abs=1e-6)
    # -1: -40..-10: 2.030853; -20..10 holds 0: 2; -70..-40 misses; 0..30 holds 0: 2; -90..-60 misses
    assert twin_jaw.swept_least(ring, bearings, travel, -1) == approx([2.030853, 2.0, inf, 2.0, inf], abs=1e-6)
    # swept_reach on the same square: -10..20 holds its corner (4, 1), at 14.036 deg: sqrt 17 = 4.123106
    assert twin_jaw.swept_reach(ring, bearings[:1], travel, 1) == approx([4.123106], abs=1e-6)


def test_swing_room_holds_jaw_bs_carrier():
    """Jaw B's swing room (swing_room, in its mesh frame at gripper 0): its claw's carrier (carrier_extent) grown by
    SERVO_CLEAR, turned with the jaw (JAW_SIGN: -1 deg a gripper degree) to every whole degree of the travel and both
    ends, lies inside it. It comes no nearer the pin than the carrier's near face (TWIN_HUB_CUT_Y, 15 from it) less
    SERVO_CLEAR: 14.5 (to the chords' 1.4e-4); and it reaches no farther than the grown carrier's far corners,
    sqrt(30.7^2 + 11.2^2) = 32.679, over cos ROOM_STEP_DEG (its chords stand outside the arcs): 32.681."""
    b = twin_jaw.JAWS[1]
    room = twin_jaw.swing_room(b)
    assert room.is_valid
    half, least, z0, z1 = twin_jaw.carrier_extent()
    c = P.SERVO_CLEAR
    carrier = twin_jaw.box(-half - c, half + c, least - c, P.TWIN_HUB_CUT_Y + c, z0 - c, z1 + c)
    out = {}
    for d in _travel_degrees():
        miss = carrier.moved(Location((0, 0, 0), (0, 0, twin_jaw.JAW_SIGN[b] * d))) - room
        if miss is not None and miss.volume > 1e-6:
            out[d] = miss.volume
    assert not out, out
    box = room.bounding_box()
    assert (box.min.Z, box.max.Z) == approx((z0 - c, z1 + c), abs=1e-6)
    assert room.distance_to(Edge.make_line((0, 0, -50), (0, 0, 50))) == approx(14.5, abs=1e-3)
    assert max(math.hypot(v.X, v.Y) for v in room.vertices()) == approx(32.681, abs=1e-3)
    room.move(Location((50.0, 0.0, 0.0)))                          # a copy: the cache stays put
    assert twin_jaw.swing_room(b).bounding_box().max.X < 40.0


def test_pin_stack_fits_inside_the_housing():
    """R9: along jaw B's pin (pin_axis: x 20.2 - 2 x 20.7 = -21.2, z -23.4, +y from under the bolt's head), the outer
    boss (TWIN_BOSS_T 3), a washer, the axial play (0.2, on the outer side), jaw B's hub (the gear band, -24.1..-18.1),
    a washer, and the inner boss to pin_inner_y (two nut walls round the nyloc's slot, 4.0 + 0.3). The grip, from the
    outer boss's outer face to the slot's face the nut bears on, is 3 + 0.5 + 0.2 + 6 + 0.5 + 2 = 12.2; the bolt passes
    the nyloc's 4.0 and M3_PROTRUDE: 16.7, an M3x20."""
    stack = twin_jaw.pin_stack()
    assert list(stack) == ["outer_boss", "outer_washer", "hub", "inner_washer", "inner_boss"]
    want = {"outer_boss": (-27.8, -24.8), "outer_washer": (-24.8, -24.3), "hub": (-24.1, -18.1),
            "inner_washer": (-18.1, -17.6), "inner_boss": (-17.6, -9.3)}
    for name, span in want.items():
        assert stack[name] == approx(span, abs=1e-9), name
    assert stack["outer_boss"][0] >= P.TWIN_HOUSING_MIN_Y
    assert stack["outer_boss"][1] - stack["outer_boss"][0] == approx(P.TWIN_BOSS_T)
    assert stack["hub"] == twin_jaw.band_y()
    for washer in ("outer_washer", "inner_washer"):
        assert stack[washer][1] - stack[washer][0] == approx(P.M3_WASHER_T), washer
    assert stack["hub"][0] - stack["outer_washer"][1] == approx(P.TWIN_AXIAL_PLAY)
    assert stack["inner_boss"][1] == twin_jaw.pin_inner_y()
    point, direction = twin_jaw.pin_axis()
    assert point == approx((-21.2, -27.8, -23.4), abs=1e-9) and direction == approx((0.0, 1.0, 0.0), abs=1e-12)
    assert twin_jaw.pin_grip_mm() == approx(12.2, abs=1e-9)
    assert twin_jaw.pin_bolt_length() == 20 and twin_jaw.pin_bolt_length() in P.M3_LENGTHS


@needs_steps
def test_pin_bolt_clears_the_servo():
    """Ruling S25: the pin bolt's shank (pin_shank: M3_D across, pin_bolt_length() from the outer boss's outer face
    along pin_axis, so its tip stands 20 - 18.5 = 1.5 past pin_inner_y) stays SERVO_CLEAR off the gripper servo, and off
    jaw A at every whole degree of the travel and both ends (jaw B turns on it, so it is left out)."""
    from cad.parts import gripper_jaw_a
    shank = twin_jaw.pin_shank()
    point, _ = twin_jaw.pin_axis()
    box = shank.bounding_box()
    assert (box.min.Y, box.max.Y) == approx((point[1], point[1] + twin_jaw.pin_bolt_length()), abs=1e-6)
    assert box.max.Y - twin_jaw.pin_inner_y() == approx(1.5, abs=1e-6)
    assert (box.size.X, box.size.Z) == approx((P.M3_D, P.M3_D), abs=1e-6)
    servo = shank.distance_to(twin_jaw.stock_solid(twin_jaw.SERVO))
    assert servo >= P.SERVO_CLEAR - twin_jaw.CLEAR_TOL, servo
    jaw = gripper_jaw_a.build().solid
    gaps = {d: jaw.moved(twin_jaw.location(twin_jaw.mesh_frames(d)[twin_jaw.JAWS[0]])).distance_to(shank)
            for d in _travel_degrees()}
    assert min(gaps.values()) >= P.SERVO_CLEAR - twin_jaw.CLEAR_TOL, min(gaps.items(), key=lambda kv: kv[1])


def test_main_without_steps_names_the_fetch(monkeypatch, tmp_path, capsys):
    """`python -m cad.twin_jaw` without the official STEPs names what's missing and how to fetch it, returns 1 and
    writes nothing."""
    monkeypatch.setattr(so101, "STEP_DIR", tmp_path / "step")
    monkeypatch.setattr(so101, "ASSETS_DIR", tmp_path / "assets")
    assert twin_jaw.main([]) == 1
    missing = arm.official_steps_missing()
    assert missing and missing in capsys.readouterr().out
    assert not list(tmp_path.rglob("gripper_*.stl"))
    assert "python -m cad.twin_jaw" in so101.TWIN_FETCH


def _stl_box(path) -> tuple[np.ndarray, np.ndarray]:
    """A binary STL's vertex bounding box (min, max), in its own units."""
    data = path.read_bytes()
    n = struct.unpack_from("<I", data, 80)[0]
    assert len(data) == 84 + 50 * n, path
    rec = np.dtype([("normal", "<f4", 3), ("v", "<f4", (3, 3)), ("attr", "<u2")])
    v = np.frombuffer(data, dtype=rec, count=n, offset=84)["v"].reshape(-1, 3).astype(float)
    return v.min(axis=0), v.max(axis=0)


@needs_steps
def test_gripper_stls_are_current():
    """Each part's STL in so101.ASSETS_DIR (python -m cad.twin_jaw writes them, in m, each in its mesh frame) spans
    the built solid's bounding box over 1000 to within the mesh's deflection, urdf.VISUAL_TOL[0] / 1000 m (ruling S5,
    as test_urdf's _spans: the mesh's nodes lie on the surface, so its box lies inside the solid's, at most that far
    in)."""
    tol, slack = urdf.VISUAL_TOL[0] / 1000, 1e-6
    for name, part in twin_jaw.parts().items():
        path = so101.ASSETS_DIR / f"{name}.stl"
        assert path.is_file(), f"{path} is missing: {so101.TWIN_FETCH}"
        lo, hi = _stl_box(path)
        box = part.solid.bounding_box()
        want_lo, want_hi = np.array(tuple(box.min)) / 1000, np.array(tuple(box.max)) / 1000
        spans = (np.all(lo >= want_lo - slack) and np.all(lo <= want_lo + tol + slack)
                 and np.all(hi <= want_hi + slack) and np.all(hi >= want_hi - tol - slack))
        assert spans, f"{path.name} spans {lo}..{hi} m, the part {want_lo}..{want_hi}: stale, {so101.TWIN_FETCH}"


def test_gripper_part_row_names():
    assert checks.GRIPPER_PART_ROWS == (
        "bed fit: gripper_palm", "nut walls: gripper_palm", "bed fit: gripper_jaw_a", "nut walls: gripper_jaw_a",
        "bed fit: gripper_jaw_b", "nut walls: gripper_jaw_b", "bed fit: gripper_claw", "nut walls: gripper_claw")
    assert set(checks.GRIPPER_PART_ROWS) <= set(checks.ARM_OFFICIAL_STEP_ROWS) <= set(checks.ARM_STEP_ROWS)


@needs_steps
def test_gripper_part_rows():
    """R11, spec G10: each gripper part stands on the bed inside the build volume, and its nut pockets are walled (the
    palm's nyloc slot at its own depth, ruling S3): hard, in the STEP rows."""
    rows = checks.gripper_part_rows()
    assert [r.name for r in rows] == list(checks.GRIPPER_PART_ROWS)
    assert all(r.hard and r.ok for r in rows), [r for r in rows if not r.ok]
    assert set(checks.GRIPPER_PART_ROWS) <= set(checks.ARM_OFFICIAL_STEP_ROWS) <= set(checks.ARM_STEP_ROWS)


def test_gripper_part_rows_without_steps(monkeypatch):
    """R11: without the official STEPs every gripper part row fails hard, naming what's missing."""
    monkeypatch.setattr(so101, "official_steps_present", lambda: False)
    monkeypatch.setattr(arm, "official_steps_missing", lambda: "MISSING")
    rows = checks.gripper_part_rows()
    assert [r.name for r in rows] == list(checks.GRIPPER_PART_ROWS)
    assert all(r.hard and not r.ok and "MISSING" in r.value for r in rows), rows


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


def test_hold_lever_is_measured():
    """R7, K5: the lever is jaw A's claw's farthest point from its hinge (claw.lever_mm), rounded up to 0.1."""
    assert hold_lever_mm() == claw.lever_mm()
    assert hold_lever_mm() == approx(P.TWIN_HOLD_LEVER, abs=0.1)
    assert P.TWIN_HOLD_LEVER == math.ceil(round(hold_lever_mm() * 10, 6)) / 10


def test_hold_margin_at_least_two(monkeypatch):
    """Hard (spec G6): at the gripper's torque cap, friction on both jaws holds the 150 g item with a margin of 2."""
    assert hold_margin() >= P.TWIN_HOLD_MARGIN
    assert GRAVITY == 9.81 and P.ARM_ITEM_MASS_G == 150.0
    monkeypatch.setattr(twin_jaw, "item_friction", lambda: 0.5)
    monkeypatch.setattr(twin_jaw, "gripper_torque_cap", lambda: 2.0)
    monkeypatch.setattr(P, "TWIN_HOLD_LEVER", 100.0)
    # mu tau / (L m g) = 0.5 * 2.0 N m / (0.100 m * 0.150 kg * 9.81 m/s^2) = 1.0 / 0.14715 = 6.7958
    assert hold_margin() == approx(6.7958, abs=1e-4)


# --- the range, the finger gaps and the pick opening (spec G5) ---

needs_all = needs_steps         # the claws build from params and the jaws from the official STEPs: no Fin-Ray file


@needs_all
@pytest.mark.slow
def test_gripper_range_is_measured():
    got = twin_jaw.gripper_range_deg()
    assert got == approx(P.TWIN_GRIPPER_RANGE_DEG, abs=0.1), \
        f"P.TWIN_GRIPPER_RANGE_DEG is {P.TWIN_GRIPPER_RANGE_DEG}, gripper_range_deg() measures {got}"
    assert P.TWIN_TRAVEL_DEG[0] <= got[0] < got[1] <= P.TWIN_TRAVEL_DEG[1]
    assert got == (-4.5, 96.0)        # the claws meet at -4.54 (K4); the palm's top plate stops jaw B at 97 (G5)
    assert twin_jaw.jaw_clash(97.0) == "jaw B against the palm"


@needs_all
def test_closed_end_is_the_claws_touching():
    c = P.TWIN_GRIPPER_RANGE_DEG[0]
    assert twin_jaw.finger_gap_mm(c - 0.1) == approx(0, abs=1e-6)
    assert 0 < twin_jaw.finger_gap_mm(c) <= 0.2
    assert twin_jaw.finger_gap_mm(c) == approx(0.1229, abs=0.002)   # the tips meet at -4.54 (P.CLAW_MEET_AT_DEG)
    assert twin_jaw.finger_gap_mm(c) < twin_jaw.finger_gap_mm(c + 1) < twin_jaw.finger_gap_mm(c + 10)


@needs_all
def test_jaws_stay_clear_over_the_range():
    closed, open_ = P.TWIN_GRIPPER_RANGE_DEG
    for deg in sorted({closed, open_, *range(math.ceil(closed), math.floor(open_) + 1)}):
        assert twin_jaw.jaw_clash(float(deg)) == "", f"at {deg} deg: {twin_jaw.jaw_clash(float(deg))}"


@needs_all
def test_open_end_is_100_or_the_first_clash():
    open_ = P.TWIN_GRIPPER_RANGE_DEG[1]
    assert open_ == 100.0 or twin_jaw.jaw_clash(open_ + 1) != ""
    if open_ < 100.0:
        assert open_ == float(int(open_))        # the last clear whole degree


@needs_all
def test_fingers_mirror_at_every_angle():
    from scipy.spatial import cKDTree
    closed, open_ = P.TWIN_GRIPPER_RANGE_DEG
    x0 = twin_jaw.mirror_x()
    for deg in (closed, 0.0, 37.5, open_):
        a, b = (np.vstack(twin_jaw.gripper_tris(deg)[j][1:]).reshape(-1, 3) for j in twin_jaw.JAWS)
        a_mirrored = a * (-1, 1, 1) + (2 * x0, 0, 0)
        assert cKDTree(a_mirrored).query(b)[0].max() < 0.1, deg          # every vertex of B is near one of A's image
        assert cKDTree(b).query(a_mirrored)[0].max() < 0.1, deg          # and the other way round


@needs_all
def test_jaw_gaps_open_with_the_gripper():
    c = P.TWIN_GRIPPER_RANGE_DEG[0]
    assert twin_jaw.jaw_gaps_mm(c, 5.6)[1] < twin_jaw.jaw_gaps_mm(10, 5.6)[1] < twin_jaw.jaw_gaps_mm(30, 5.6)[1]


@needs_all
def test_tip_height_and_gaps_are_the_measured():
    """The claws' lowest z at gripper 0 (claw.tip_z_mm's, jaw A's), and the tip gap and the slab gap 5.6 mm back, pinned
    to the measured: at 0 deg the tips stand 14.061 mm apart, at 10 deg 45.511 (each tip claw.tip_point, the claw's
    farthest point from its hinge at its mid-width, so the gap is the tips' distance across x alone)."""
    assert twin_jaw.tip_z_mm() == approx(claw.tip_z_mm(), abs=1e-9)
    assert twin_jaw.tip_z_mm() == approx(-112.761, abs=0.01)
    assert twin_jaw.jaw_gaps_mm(0.0, 5.6)[0] == approx(14.061, abs=0.01)
    tip, slab = twin_jaw.jaw_gaps_mm(10.0, 5.6)
    assert (tip, slab) == approx((45.511, 44.632), abs=0.01)


@needs_all
def test_tip_points_mirror_through_the_plane():
    """Each finger's tip point is the other's reflected through x = mirror_x(), at every angle: nothing along the hinge
    axis (y) or the approach axis separates them."""
    x0 = twin_jaw.mirror_x()
    for deg in (-4.5, 0.0, 10.0, 37.5, 96.0):
        a, b = (twin_jaw._tip_point(deg, jaw) for jaw in twin_jaw.JAWS)
        assert b == approx(a * (-1, 1, 1) + (2 * x0, 0, 0), abs=0.01), deg


# --- the wrist roll's window (rulings S30, S31) ---

def test_touch_with_a_gap():
    """_touch(a, b, gap), which wrist_clash uses: whether the meshes come nearer than gap, as mesh_geom.mesh_distance
    says. A big facet (paired by its box) and a small one (by its centroid), each 1.5 mm across z from its shifted
    copy: not touching, nor within 1 or 1.5 mm, but within 1.6."""
    from cad.mesh_geom import mesh_distance
    for size in (10.0, 0.5):     # mm: over and under SMALL_R_MM
        a = np.array([[[0.0, 0.0, 0.0], [size, 0.0, 0.0], [0.0, size, 0.0]]])
        b = a + (size / 5, size / 5, 1.5)
        assert mesh_distance(a, b) == approx(1.5, abs=1e-12)
        assert [twin_jaw._touch(a, b, gap) for gap in (0.0, 1.0, 1.5, 1.6)] == [False, False, False, True], size


def test_wrist_roll_window_is_a_half_turn():
    """The twin gripper is the same turned a half turn (its jaws swap), so a wrist-roll window 180 deg wide or more
    reaches every grasp (ruling S31): P.TWIN_WRIST_ROLL_DEG is 189 deg wide, holds 0 (the stow) and both rolls that
    level the picks' closing axis (-87.2, the picks', and +92.8), and cad.so101.links() sets the wrist_roll joint's
    range to it."""
    lo, hi = P.TWIN_WRIST_ROLL_DEG
    assert (lo, hi) == (-92.0, 97.0)
    assert hi - lo >= 180.0 and lo < -87.2 < 0.0 < 92.8 < hi
    (link,) = [l for l in so101.links() if l.joint == "wrist_roll"]
    assert link.range_rad == approx((math.radians(lo), math.radians(hi)), abs=1e-12)


@needs_all
@pytest.mark.slow
def test_wrist_roll_range_is_measured():
    """Re-measures P.TWIN_WRIST_ROLL_DEG at its ends (twin_jaw.wrist_roll_range_deg walks out from 0 a whole degree at
    a time, some 15 min; this checks its last steps): at each end nothing comes too near the wrist at any gripper angle
    of grip_degs() (the closed end, every whole degree, the open end), and a degree past it a jaw comes within
    P.TWIN_WRIST_CLEAR of the wrist bracket: jaw A at 98 (first at gripper 2), jaw B at -93 (closed)."""
    lo, hi = P.TWIN_WRIST_ROLL_DEG
    degs = twin_jaw.grip_degs()
    assert len(degs) == 102 and degs[:2] == [-4.5, -4.0] and degs[-2:] == [95.0, 96.0]
    assert twin_jaw.wrist_clash(lo, degs) == "" and twin_jaw.wrist_clash(hi, degs) == ""
    assert twin_jaw.wrist_clash(hi + 1, degs) == "jaw A within 1 mm of wrist_roll_pitch_so101_v2 at gripper 2"
    assert twin_jaw.wrist_clash(lo - 1, degs) == "jaw B within 1 mm of wrist_roll_pitch_so101_v2 at gripper -4.5"


@needs_all
def test_wrist_clearance_is_the_measured():
    """The least clearance inside the window, pinned (rulings S30 step 2, S31): at its ends, where it binds, the least
    over grip_degs() is jaw B's to the wrist bracket, 1.044 mm at -92 deg (gripper -1), and jaw A's, 1.366 mm at 97
    (gripper 5), both over P.TWIN_WRIST_CLEAR, so the sim's and the MJCF's wrist-jaw excludes
    (hexapod.arm.WRIST_JAW_EXCLUDES) hide no contact; at the stow's roll, 0, the jaws clear the wrist by more than
    WRIST_REACH_MM (10.6 mm, to its servo)."""
    lo, hi = P.TWIN_WRIST_ROLL_DEG
    assert twin_jaw.wrist_clearance_mm(lo, -1.0) == approx(1.044, abs=0.001)
    assert twin_jaw.wrist_clearance_mm(hi, 5.0) == approx(1.366, abs=0.001)
    assert min(1.044, 1.366) >= P.TWIN_WRIST_CLEAR
    assert twin_jaw.wrist_clearance_mm(0.0, P.TWIN_GRIPPER_RANGE_DEG[0]) > twin_jaw.WRIST_REACH_MM


# --- the collision boxes and the tool point (spec G8, G9) ---

FACE_ROUND_MM = 0.25       # mm: a finger box's inner face from its crests by the box's rounding alone (mesh_geom._box):
                           # its centre to 0.1 in its own axes (0.05) and its half sizes up to the 0.1 that covers (under
                           # 0.1 more), then the centre to 0.1 in each of the link's axes (0.05 each, 0.087 along any one
                           # direction): 0.24 at most out, 0.087 at most in


def _box_corners(prim: tuple) -> np.ndarray:
    """A box's 8 corners (8, 3), mm in its link's frame."""
    _, half, centre, quat = prim
    signs = np.array([[sx, sy, sz] for sx in (-1, 1) for sy in (-1, 1) for sz in (-1, 1)])
    return np.array(centre) + (signs * np.array(half)) @ _rot(quat).T


def test_twin_collision_has_arm_collisions_form():
    """P.TWIN_COLLISION is in P.ARM_COLLISION's form for the twin gripper's three links, and P.ARM_COLLISION carries it
    (G10): one to three boxes each, the gripper's first the STS3215's own (the stock fit, as the other links' servo
    boxes)."""
    assert list(P.TWIN_COLLISION) == ["gripper", twin_jaw.MOVING, so101.JAW_B]
    for prims in P.TWIN_COLLISION.values():
        assert 1 <= len(prims) <= 3
        assert all(p[0] == "box" and len(p) == 4 and len(p[1]) == len(p[2]) == 3 and len(p[3]) == 4 for p in prims)
    assert P.TWIN_COLLISION["gripper"][0] == ("box", (22.8, 19.9, 12.5), (7.7, 0.5, -23.4), (1.0, 0.0, 0.0, 0.0))
    assert {link: P.ARM_COLLISION[link] for link in P.TWIN_COLLISION if link != "gripper"} == {
        link: prims for link, prims in P.TWIN_COLLISION.items() if link != "gripper"}
    assert P.ARM_COLLISION["gripper"][:len(P.TWIN_COLLISION["gripper"])] == P.TWIN_COLLISION["gripper"]   # the camera's box follows
    assert list(P.ARM_COLLISION) == ["shoulder", "upper_arm", "lower_arm", "wrist", *P.TWIN_COLLISION]


def test_finger_boxes_mirror():
    """Jaw B's finger box is jaw A's mirror image, corner for corner: jaw B's link frame is jaw A's mirrored about
    x = mirror_x() with its x axis turned back (test_jaw_frames_mirror), so a point of jaw A's link frame, mirrored, is
    its image's with the x negated in jaw B's. (Their root boxes differ: jaw A keeps the stock hub, jaw B has its
    own.) To 1e-5 mm: a quaternion's 1e-7 rounding moves a corner 40 mm out by 1e-5 at most."""
    a = _box_corners(P.TWIN_COLLISION[twin_jaw.MOVING][1]) * (-1.0, 1.0, 1.0)
    b = _box_corners(P.TWIN_COLLISION[so101.JAW_B][1])
    assert np.linalg.norm(a[:, None] - b[None], axis=2).min(axis=1).max() <= 1e-5
    assert np.linalg.norm(b[:, None] - a[None], axis=2).min(axis=1).max() <= 1e-5


@needs_all
def test_collision_fit_is_params():
    """P.TWIN_COLLISION is fit_collision()'s, every number to 1e-9 (the fit rounds its centres and half sizes to 0.1 mm
    and its quaternions to 1e-7)."""
    got = twin_jaw.fit_collision()
    msg = f"P.TWIN_COLLISION is {P.TWIN_COLLISION}; twin_jaw.fit_collision() measures {got}"
    assert list(got) == list(P.TWIN_COLLISION), msg
    for link, fit in got.items():
        have = P.TWIN_COLLISION[link]
        assert len(have) == len(fit), msg
        for h, f in zip(have, fit):
            assert h[0] == f[0] == "box", msg
            assert np.allclose([*h[1], *h[2], *h[3]], [*f[1], *f[2], *f[3]], rtol=0.0, atol=1e-9), msg


def test_finger_box_faces_lie_on_the_crests():
    """P4, K7: each jaw's finger box in P.TWIN_COLLISION (its link's second) has its inner face, the one toward the
    mirror plane at gripper 0, on its claw's ridge crests (claw.crest_points, placed where so101.twin_meshes() puts the
    claw): every crest within CLAW_CREST_FLAT behind the face, the innermost on it, to the box's rounding
    (FACE_ROUND_MM)."""
    crests = claw.crest_points()
    frames, x0 = twin_jaw.jaw_frames(0.0), twin_jaw.mirror_x()
    for link in (twin_jaw.MOVING, so101.JAW_B):
        _, half, centre, quat = P.TWIN_COLLISION[link][1]
        axes, centre, at = _rot(quat), np.array(centre), frames[link]
        toward = np.sign(x0 - (at[:3, :3] @ centre + at[:3, 3])[0])     # from the box toward the plane, gripper x
        gx = at[0, :3] @ axes                                            # each box axis's gripper x
        f = int(np.argmax(np.abs(gx)))
        normal = axes[:, f] * np.sign(gx[f]) * toward                    # the inner face's, in the link
        (m,) = [m for m in so101.twin_meshes()[link] if m.name == twin_jaw.CLAW and m.collision]
        placed = crests @ _rot(m.quat).T + np.array(m.pos) * 1000
        below = half[f] - (placed - centre) @ normal                      # each crest's depth under the face
        assert below.min() >= -FACE_ROUND_MM and below.max() <= P.CLAW_CREST_FLAT, (
            f"P.TWIN_COLLISION[{link!r}][1]'s inner face stands {below.min():.3f} to {below.max():.3f} mm off its "
            f"claw's crests: rerun twin_jaw.fit_collision()")
        assert below.min() <= FACE_ROUND_MM, (link, below.min())


@needs_all
def test_tool_point_is_measured():
    """Spec G8, K3: on the mirror plane (x -0.5: the hinge's 20.2 less TWIN_PITCH_R 20.7), midway across the claws (each
    CLAW_WIDTH 20 about mesh z 0, and the gripper's y is -0.1 less the jaws' mesh z, test_band: they span y -10.1 to
    9.9, so -0.1) and CLAW_GRIP_DEPTH up from the fingertips (tip_z_mm)."""
    got = twin_jaw.tool_pos_mm(P.CLAW_GRIP_DEPTH)
    assert got == approx(P.TWIN_TOOL_POS, abs=0.01), (
        f"P.TWIN_TOOL_POS is {P.TWIN_TOOL_POS}; twin_jaw.tool_pos_mm({P.CLAW_GRIP_DEPTH}) measures {got}")
    assert got[:2] == approx((-0.5, -0.1), abs=1e-3)
    assert got[2] == approx(twin_jaw.tip_z_mm() + P.CLAW_GRIP_DEPTH, abs=1e-9)


def test_tool_point_on_the_mirror_plane():
    """Spec G8: the tool point sits on the plane the jaws mirror about (mirror_x reads the committed XML)."""
    assert P.TWIN_TOOL_POS[0] == approx(twin_jaw.mirror_x(), abs=0.01)


@needs_all
def test_tips_clear_the_ground():
    """Spec F4's rule on the twin fingers (spec G8, K3): at every pick pose the lower fingertip clears the ground by
    P.ARM_TIP_CLEAR, at least and to 0.1 mm (CLAW_GRIP_DEPTH rounds down to keep it): the lowest of both jaws' claws
    and of each jaw link's finger box in P.ARM_COLLISION (its last: the sim's contact shape), the gripper at the poses'
    0 (R13)."""
    c = twin_jaw.tip_clearance_mm()          # clears cad.arm's and hexapod.arm's pose caches first (its docstring)
    assert P.ARM_TIP_CLEAR <= c < P.ARM_TIP_CLEAR + 0.1, (
        f"P.CLAW_GRIP_DEPTH ({P.CLAW_GRIP_DEPTH}) and P.TWIN_TOOL_POS ({P.TWIN_TOOL_POS}) are stale: clearance "
        f"{c:.3f} mm, want P.ARM_TIP_CLEAR ({P.ARM_TIP_CLEAR}) or up to 0.1 over. Take the Newton step in "
        f"CLAW_GRIP_DEPTH's comment, depth += (clearance - ARM_TIP_CLEAR) / cos(hexapod.arm.IK_LEAN_DEG), round the "
        f"depth down to 0.1, then set P.TWIN_TOOL_POS = twin_jaw.tool_pos_mm(depth)")


@needs_all
def test_jaw_frames_are_the_fk():
    """jaw_frames is the arm's own FK now that links() carries jaw B (G10): at the closed end, 0 and 50 deg, the other
    joints at 0, each jaw link's frame in the gripper's from hexapod.arm.link_transforms (m; its translation alone
    scaled to mm, S13) is jaw_frames' to 1e-9."""
    for deg in (P.TWIN_GRIPPER_RANGE_DEG[0], 0.0, 50.0):
        q = np.zeros(len(harm.ARM_JOINTS))
        q[harm.ARM_JOINTS.index(twin_jaw.GRIPPER_JOINT)] = math.radians(deg)
        frames, want = harm.link_transforms(q), twin_jaw.jaw_frames(deg)
        for link in (twin_jaw.MOVING, so101.JAW_B):
            t = np.linalg.inv(frames[twin_jaw.GRIPPER]) @ frames[link]
            t[:3, 3] *= 1000
            assert t == approx(want[link], abs=1e-9), (deg, link)


# --- masses and inertials (spec G7, G9) ---

@needs_all
def test_part_masses_are_params():
    got = twin_jaw.part_masses_g()
    assert set(got) == set(P.TWIN_PART_MASSES_G) == set(so101.TWIN_MESHES)
    for name, g in got.items():
        assert g == approx(P.TWIN_PART_MASSES_G[name], abs=0.05), (
            f"{name}: part_masses_g() is {g:.3f} g; P.TWIN_PART_MASSES_G has {P.TWIN_PART_MASSES_G[name]}: re-measure it")


@needs_all
def test_link_inertials_are_params():
    got = twin_jaw.link_inertials()
    assert set(got) == set(P.TWIN_INERTIALS) == {twin_jaw.GRIPPER, twin_jaw.MOVING, so101.JAW_B}
    for link, (mass, com, inertia) in P.TWIN_INERTIALS.items():
        i = got[link]
        msg = f"{link}: link_inertials() is {i}; P.TWIN_INERTIALS has {(mass, com, inertia)}: re-measure it"
        assert i.mass == approx(mass, abs=1e-6), msg
        assert i.com == approx(com, abs=1e-6), msg
        assert i.inertia == approx(inertia, abs=1e-9), msg


def test_mass_target_is_what_it_replaces():
    """Spec G7: the Fin-Ray gripper's printed jaws (55.5 + 14.7), four blades (4 x 7.9) and eight M3x20 (8 x 1.6)."""
    assert P.TWIN_MASS_TARGET_G == approx(114.6, abs=0.05)


def test_finray_slicer_baseline_is_recorded():          # replaces Task 1's measuring test: the blades are gone
    assert P.TWIN_FINRAY_SLICER_G == 120.9


@needs_all
def test_claw_gripper_is_lighter_like_for_like():        # K6, hard: both on the slicer rule (R68), the Fin-Ray's recorded
    assert twin_jaw.gripper_mass_g() < P.TWIN_FINRAY_SLICER_G


@needs_all
def test_part_masses_are_the_slicer_rule():
    from cad.part import effective_density
    for name, part in twin_jaw._built().items():
        assert P.TWIN_PART_MASSES_G[name] == approx(effective_density(part) * part.solid.volume * 1e-6, abs=0.05)


@needs_all
def test_link_inertials_read_each_parts_own_density():
    """The palm and jaws are summed at effective_density of the part as built (its own material and print class), the
    claws too: a link's mass is its parts' volumes at that density plus the screws and the pin stack."""
    from cad.part import effective_density
    built, got = twin_jaw._built(), twin_jaw.link_inertials()
    claw, screws = built[twin_jaw.CLAW], twin_jaw.claw_screw_g() * 2e-3
    for jaw, link in twin_jaw.JAW_LINK.items():
        part = built[jaw]
        want = (effective_density(part) * part.solid.volume + effective_density(claw) * claw.solid.volume) * 1e-9
        assert got[link].mass == approx(want + screws, abs=1e-6)


def test_link_masses_add_up():
    """The three links hold the palm, the two jaws and their two claws, the claws' screws and the pin stack, and the
    STS3215. The params round each part to 0.1 g, so the sums can differ by about 0.25 g; a missing screw set (5.6 g),
    claw (about 11 g) or the pin stack (about 2.3 g) still fails."""
    total = sum(P.TWIN_INERTIALS[link][0] for link in P.TWIN_INERTIALS)
    assert total == approx((twin_jaw.gripper_mass_g() + P.STS3215_MASS_G) / 1000, abs=5e-4)


def test_pin_stack_mass_is_the_hardware():
    """The pin bolt (M3x20, the stocked length that grips the stack: 1.6 g), a nyloc (0.5 g) and two washers (0.12 g
    each): 2.34 g."""
    assert twin_jaw.pin_bolt_length() == 20
    assert twin_jaw.pin_stack_g() == approx(2.34, abs=1e-9)


def test_claw_screw_points_mirror():
    """The G6 lesson: jaw B's carrier is jaw A's mirrored, so its screws must be too. At gripper 0, in the gripper
    frame, jaw B's two claw screw points are jaw A's mirrored through x = mirror_x(), to 1e-5 mm (as sets), and each
    is its screw's middle on its line: CLAW_MOUNT["lines"] (jaw B's with x negated) at z ears[0] + L / 2, L the
    stack's (claw_screw_length), in the jaw's mesh frame."""
    frames, pose = twin_jaw.jaw_frames(0.0), twin_jaw._jaw_mesh_pose()
    mx = twin_jaw.mirror_x()
    z = P.CLAW_MOUNT["ears"][0] + twin_jaw.claw_screw_length() / 2
    for jaw, sign in zip(twin_jaw.JAWS, (1.0, -1.0)):
        mesh = np.array([np.linalg.inv(pose)[:3] @ np.append(p, 1.0) for p in twin_jaw.claw_screw_points(jaw)])
        want = np.array([(sign * x, y, z) for x, y in P.CLAW_MOUNT["lines"]])
        assert mesh.shape == want.shape and np.abs(mesh - want).max() < 1e-9, (jaw, mesh, want)

    def placed(jaw):
        t = frames[twin_jaw.JAW_LINK[jaw]]
        return [t[:3, :3] @ p + t[:3, 3] for p in twin_jaw.claw_screw_points(jaw)]

    a = [np.array([2 * mx - p[0], p[1], p[2]]) for p in placed("gripper_jaw_a")]
    b = placed("gripper_jaw_b")
    assert len(a) == len(b) == P.CLAW_SCREWS // 2 == 2
    for p in a:
        assert min(np.linalg.norm(p - q) for q in b) < 1e-5, (p, b)
    for q in b:
        assert min(np.linalg.norm(q - p) for p in a) < 1e-5, (q, a)


@needs_all
def test_link_inertials_literals():
    """Pinned literals (ruling S15), not the formulas: each jaw link holds its jaw, its TPU claw and two M3x35 (2.8 g
    each, M3_SCREW_G_PER_MM); the gripper link the STS3215's 55 g, the palm and the pin stack (about 2.3 g)."""
    got = twin_jaw.link_inertials()
    assert got[twin_jaw.GRIPPER].mass * 1000 == approx(55 + 34.0 + 2.2, abs=1.0)
    assert got[twin_jaw.MOVING].mass * 1000 == approx(17.7 + 11.2 + 2 * 2.8, abs=1.0)
    assert got[so101.JAW_B].mass * 1000 == approx(14.7 + 11.2 + 2 * 2.8, abs=1.0)


# --- the checks rows and the mass report's line (spec G6, G7, G10) ---

def _rows() -> dict:
    return {r.name: r for r in checks.gripper_checks()}


def test_gripper_rows():
    assert checks.gripper_checks in checks.CHECKS
    assert checks.CHECKS.index(checks.gripper_checks) == checks.CHECKS.index(checks.arm_pick_checks) + 1
    names = (checks.GRIPPER_HOLD_ROW, checks.GRIPPER_TEETH_ROW, checks.GRIPPER_RANGE_ROW, checks.GRIPPER_LIGHTER_ROW,
             checks.GRIPPER_MASS_ROW)
    assert names == ("gripper hold: friction margin on the 150 g item (G6)",
                     "gripper teeth: Lewis stress at the servo's full stall (G6, D2)",
                     "gripper range (G5)",
                     "gripper lighter than the Fin-Ray's 120.9 g, like for like (K6)",
                     "gripper mass vs the 114.6 g it replaces (G7)")
    rows = _rows()
    assert list(rows) == list(names)
    assert [rows[n].hard for n in names] == [True, True, False, True, False]
    assert rows[names[0]].ok and rows[names[1]].ok and rows[names[2]].ok and rows[names[3]].ok
    light = rows[names[3]].value
    assert f"{twin_jaw.gripper_mass_g():.1f} g" in light and "120.9 g" in light and "two claws" in light
    assert "palm 34" in light and "jaw a 17.7" in light and "jaw b 14.7" in light and "claw 11.2 x 2" in light
    assert "pin stack" in light and f"M3 x {twin_jaw.claw_screw_length()}" in light
    assert "the palm and two jaws at effective_density" in light and "all at effective_density" not in light
    assert "-4.5" in rows[names[2]].value and "96.0" in rows[names[2]].value and "opens 22 deg" in rows[names[2]].value
    mass = rows[names[4]]                   # reported against the 114.6 g target (G7): the claws bring it under
    assert mass.ok and "102.4 g" in mass.value and "114.6" in mass.value
    assert "claw 11.2 x 2" in mass.value and "(two claws)" not in mass.value
    assert f"M3 x {twin_jaw.claw_screw_length()}" in mass.value


def test_teeth_row_reports_the_share():
    """Both jaws bearing, each carries half the stall: the full stall's 28.6 MPa halves to 14.3."""
    value = _rows()[checks.GRIPPER_TEETH_ROW].value
    full = tooth_stress_mpa(P.TWIN_MODULE, P.TWIN_TEETH, P.TWIN_FACE, twin_jaw.teeth_torque_nm())
    share = tooth_stress_mpa(P.TWIN_MODULE, P.TWIN_TEETH, P.TWIN_FACE, twin_jaw.jaw_b_torque_nm())
    assert f"{share:.1f}" in value
    assert full == approx(28.6, abs=0.05) and share == approx(14.3, abs=0.05)
    assert "both jaws bearing (half each): 14.3 MPa" in value
    assert "28.6" in value


@pytest.fixture
def no_meshes(monkeypatch):
    """The meshes hidden, the sim model (cached) built afresh on boxes alone, and rebuilt on the real files after."""
    twin_jaw._sim_model.cache_clear()
    monkeypatch.setattr(so101, "assets_present", lambda: False)
    yield
    twin_jaw._sim_model.cache_clear()


def test_gripper_rows_need_no_files(no_meshes):
    """The rows read params and the committed XML: with the meshes hidden the sim model builds on boxes alone (no
    arm mesh assets in it), and the hold and teeth rows are still there and ok."""
    model = twin_jaw._sim_model()                          # the CAD's own visuals (cad_*) may be there: not the arm's
    assert not [model.mesh(i).name for i in range(model.nmesh) if model.mesh(i).name.startswith("arm_")]
    rows = _rows()
    assert rows[checks.GRIPPER_HOLD_ROW].ok and rows[checks.GRIPPER_TEETH_ROW].ok
