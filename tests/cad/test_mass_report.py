"""Task 14: mass, centre of mass and inertia from the CAD, and the sim's mass-properties JSON."""
import pytest
from build123d import Box, Location, Vector

from cad import arm, assembly, body, checks, mass_report, vendor_parts
from cad import params as P
from cad.mass_report import (combine, com_report, effective_density, link_inertials, robot_inertial, solid_inertial,
                             vendor_inertial)
from cad.part import BuiltPart
from cad.parts import build_all
from hexapod.cad_props import load_mass_properties


# --- the brief's tests ---

def test_box_inertia():
    i = solid_inertial(Box(10, 20, 30), 1000.0)
    m = 6e-3            # 6 cm^3 at 1000 kg/m^3 (the brief's 6e-6 is off by 1000: 6000 mm^3 is 6e-6 m^3)
    assert i.mass == pytest.approx(m)
    assert i.inertia[0] == pytest.approx(m * (0.02**2 + 0.03**2) / 12, rel=1e-6)


def test_combine_parallel_axis():
    a = solid_inertial(Box(10, 20, 30).moved(Location((50, 0, 0))), 1000.0)
    b = solid_inertial(Box(10, 20, 30).moved(Location((-50, 0, 0))), 1000.0)
    both = combine([a, b])
    assert both.mass == pytest.approx(2 * a.mass)
    assert both.com == pytest.approx((0, 0, 0), abs=1e-12)
    assert both.inertia[1] == pytest.approx(2 * a.inertia[1] + 2 * a.mass * 0.05**2, rel=1e-9)
    assert both.inertia[0] == pytest.approx(2 * a.inertia[0], rel=1e-9)


def test_effective_density_cube():
    cube_part = BuiltPart("cube", Box(20, 20, 20), "PETG", "link", Location(), {}, [], 0, [])
    f = min(1, 6 * 400 * 5 * 0.42 / 8000)   # 20 mm cube, link settings
    assert effective_density(cube_part) == pytest.approx(1270 * (f + (1 - f) * 0.40), rel=1e-6)


def test_json_round_trip_and_fresh(tmp_path):
    props = mass_report.write(tmp_path / "m.json", tmp_path / "m.md")
    assert load_mass_properties(tmp_path / "m.json") == props and not props.is_stale()
    assert 2.5 < props.total_mass < 5.5
    assert mass_report.json_vendor_sources(tmp_path / "m.json") == mass_report.vendor_sources()
    assert mass_report.json_numbers(tmp_path / "m.json")[0]
    md = (tmp_path / "m.md").read_text(encoding="utf-8")
    assert f"{props.total_mass * 1000:.0f}" in md
    assert all(case in md for case in com_report())
    assert "the STS3250's extra 19.5 g on the shoulder" in md and "TWIN_INERTIALS" in md


def test_shoulder_figure_is_the_sts3250_only():
    """The report's shoulder figure is the STS3250's 19.5 g, not every link's difference from the official model (the
    Fin-Ray gripper links differ too)."""
    assert mass_report.shoulder_extra_g() == pytest.approx(
        P.VENDOR[P.ARM_LIFT_SERVO].mass_g - P.STS3215_MASS_G, abs=1e-9) == pytest.approx(19.5, abs=1e-9)


def test_com_centred_without_arm():
    c = com_report()["no_arm"]["com_mm"]
    assert abs(c[0]) <= P.COM_CENTRE_MAX and abs(c[1]) <= P.COM_CENTRE_MAX   # R39: 15 (the brief's 10)


# --- the inertia conventions ---

def test_products_of_inertia_are_the_tensors():
    """MuJoCo's fullinertia takes the tensor's off-diagonal terms, -sum(m x y): two cubes on the x = y diagonal."""
    pair = Box(10, 10, 10).moved(Location((20, 20, 0))) + Box(10, 10, 10).moved(Location((-20, -20, 0)))
    i = solid_inertial(pair, 1000.0)
    m = 1e-3                                                    # each cube
    assert i.inertia[3] == pytest.approx(-2 * m * 0.02 * 0.02, rel=1e-6)
    assert i.inertia[4] == pytest.approx(0.0, abs=1e-12) and i.inertia[5] == pytest.approx(0.0, abs=1e-12)


def test_vendor_part_at_its_mass():
    vp = vendor_parts.load("battery")
    i = vendor_inertial(vp, Location((10, 20, 30)))
    m = P.BATT_MASS_G / 1000
    assert i.mass == pytest.approx(m)
    assert i.com == pytest.approx((0.010, 0.020, 0.030 + P.BATT_H / 2000))
    assert i.inertia[0] == pytest.approx(m * ((P.BATT_W / 1000) ** 2 + (P.BATT_H / 1000) ** 2) / 12, rel=1e-6)


# --- the robot ---

def _wiring() -> list:
    """MASS_WIRING_ALLOWANCE_G spread evenly over the body's bounding box."""
    lo = Vector(*(min(getattr(s.bounding_box().min, a) for _, s, _ in body.body_solids()) for a in "XYZ"))
    hi = Vector(*(max(getattr(s.bounding_box().max, a) for _, s, _ in body.body_solids()) for a in "XYZ"))
    size = hi - lo
    box = Box(size.X, size.Y, size.Z).moved(Location(tuple((lo + hi) / 2)))
    return [solid_inertial(box, P.MASS_WIRING_ALLOWANCE_G / 1000 / (box.volume * 1e-9))]


def test_robot_inertial_matches_the_posed_solids():
    """Brute force: every solid of the robot at the walk stance (cad.assembly), measured where it stands, plus the
    wiring allowance, against the link inertials moved to the stance. The arm's base and its links are the arm's
    (cad.arm.arm_inertial, with the arm only), not the robot's."""
    parts = build_all()
    items = _wiring()
    for p in assembly.robot("walk"):
        if p.label in arm.BASE_LABELS or p.kind.startswith("so101:"):
            continue
        what, name = p.kind.split(":")
        if what == "printed":
            items.append(solid_inertial(p.solid, effective_density(parts[name])))
        else:
            vp = vendor_parts.load(name)
            items.append(solid_inertial(p.solid, vp.mass_g / 1000 / (vp.solid.volume * 1e-9)))
    want, got = combine(items), robot_inertial()
    assert got.mass == pytest.approx(want.mass, rel=1e-9)
    assert got.com == pytest.approx(want.com, abs=1e-9)
    assert got.inertia == pytest.approx(want.inertia, rel=1e-6, abs=1e-12)


def test_total_mass_counts_every_link():
    li = link_inertials()
    total = li["torso"].mass + 6 * (li["coxa"].mass + li["femur"].mass + li["tibia"].mass)
    assert robot_inertial().mass == pytest.approx(total, rel=1e-12)
    assert li["coxa"].mass > P.STS3250_MASS_G / 1000 and li["femur"].mass > P.STS3215_MASS_G / 1000


def test_tripods_stand_round_the_com():
    """Every case's CoM lies inside both tripods' support triangles at the walk stance."""
    for case, r in com_report().items():
        assert r["tripod_margin_mm"] > 0, case


def test_battery_position_that_centres_the_arm():
    r = com_report()
    assert r["arm_battery_rearmost"]["com_mm"] == pytest.approx(
        [v * 1000 for v in robot_inertial(P.BATT_X_MIN, arm=True).com])
    x = r["arm_battery_rearmost"]["battery_x_to_centre_mm"]
    assert robot_inertial(x, arm=True).com[0] == pytest.approx(0.0, abs=1e-6)
    assert r["arm"]["com_mm"][0] > r["arm_battery_rearmost"]["com_mm"][0] > r["no_arm"]["com_mm"][0]


def test_mass_rows_in_run_all():
    """run_all reports the masses, each case's CoM and whether the committed JSON's numbers match this CAD (naming the
    vendor sources: they depend on which gitignored STEPs are here); the centred CoM, the tripod margins and the JSON's
    hash freshness are hard, and pass."""
    assert checks.mass_checks in checks.CHECKS
    by = {r.name: r for r in checks.mass_checks()}
    reported = (["mass: total", "mass: per link", "mass_properties.json numbers vs this CAD"]
                + [f"CoM: {case}" for case in com_report()])
    hard = (["CoM centred without the arm", "mass_properties.json fresh (R5)"]
            + [f"tripod margin: {case}" for case in com_report()])
    assert sorted(by) == sorted(reported + hard)
    assert not any(by[n].hard for n in reported) and all(by[n].hard and by[n].ok for n in hard)
    assert "would centre it" in by["CoM: arm_battery_rearmost"].value
    assert "STEP:" in by["mass_properties.json numbers vs this CAD"].value


def test_committed_numbers_match_the_cad():
    """The committed JSON's numbers are this CAD's when it was written from the same vendor sources (the STEPs are
    gitignored, so a clone without them builds the bought parts from boxes and its numbers differ)."""
    built, here = mass_report.json_vendor_sources(), mass_report.vendor_sources()
    if built != here:
        pytest.skip(f"the JSON was written from other vendor sources ({built}) than these ({here})")
    ok, text = mass_report.json_numbers()
    assert ok, text


def test_gripper_mass_line():
    """The markdown reads the twin gripper's mass against the Fin-Ray parts it replaces (spec G7)."""
    from cad import twin_jaw
    md = mass_report.markdown(mass_report.properties(), com_report(), mass_report.vendor_sources())
    assert (f"The gripper: {twin_jaw.gripper_mass_g():.1f} g (palm, jaws, blades, screws, pin stack) against the "
            f"{P.TWIN_MASS_TARGET_G:g} g of the Fin-Ray parts it replaces (spec G7).") in md
    assert "The gripper: 129.4 g (palm, jaws, blades, screws, pin stack) against the 114.6 g" in md
