"""Task 15: foot deflection from beam theory on the printed links (R41: the foot force); the leg redesign's Task 3:
the load cases LC1-LC3 on both bending axes and torsion, and the direction-aware strength rows."""
import math

import numpy as np
import pytest
from build123d import Align, Box, Cylinder, Location, Plane, Vector

from cad import checks, loads, mass_report, stiffness, torsion
from cad import params as P
from cad.parts import femur as femur_mod
from cad.parts import tibia as tibia_mod
from cad.parts import tibia_shank
from cad.stances import STANCES
from cad.stiffness import (beam_deflection, beam_stations, foot_deflection_mm, section_properties,
                           section_second_moment, tripod_forces)

SKIN = P.PRINT_SETTINGS["link"][0] * P.PRINT_LINE_W     # 2.1 mm: the link print class's walls


def _bar(w: float = 10.0, h: float = 10.0) -> Box:
    return Box(100, w, h, align=(Align.MIN, Align.CENTER, Align.CENTER))


# --- the brief's tests ---

def test_square_section():
    bar = Box(100, 10, 10, align=(Align.MIN, Align.CENTER, Align.CENTER))
    i = section_second_moment(bar, Plane.YZ.offset(50), Vector(0, 1, 0), skin_only=False)
    assert i == pytest.approx(10 * 10**3 / 12, rel=0.01)


def test_cantilever_matches_formula():
    """The integration helper on that bar, fixed at x 0 and loaded at x 100, against F L^3 / (3 E I)."""
    f, length, i = 30.0, 100.0, 10 * 10**3 / 12
    beam = beam_stations(_bar(), Plane.YZ, length, Vector(0, 1, 0), skin_only=False)
    assert beam_deflection(beam, lambda s: length - s, f) == pytest.approx(
        f * length**3 / (3 * P.LEG_E * i), rel=0.02)


@pytest.mark.parametrize("stance", ["walk", "low"])
def test_leg_is_stiff_enough(stance):
    assert foot_deflection_mm(stance) < P.DEFLECTION_MAX


# --- sections: the skin only ---

def test_skin_of_a_solid_bar():
    """A 10 mm square bar's skin is the square less its 2.1 mm inward offset."""
    i = section_second_moment(_bar(), Plane.YZ.offset(50), Vector(0, 1, 0))
    assert i == pytest.approx((10**4 - (10 - 2 * SKIN) ** 4) / 12, rel=1e-6)


def test_skin_of_a_hollow_section():
    """A 30 mm square with an 8 mm radius bore: the inward offset shrinks the square and grows the bore."""
    tube = _bar(30, 30) - Cylinder(8, 300, rotation=(0, 90, 0))
    full = 30**4 / 12 - math.pi * 8**4 / 4
    inner = (30 - 2 * SKIN) ** 4 / 12 - math.pi * (8 + SKIN) ** 4 / 4
    plane, axis = Plane.YZ.offset(50), Vector(0, 1, 0)
    assert section_second_moment(tube, plane, axis, skin_only=False) == pytest.approx(full, rel=1e-6)
    assert section_second_moment(tube, plane, axis) == pytest.approx(full - inner, rel=1e-6)


def test_thin_walls_are_all_skin():
    """Where nothing is left inside the inward offset (walls under twice the skin), the whole section counts."""
    channel = _bar(30, 30) - Box(100, 24, 30, align=(Align.MIN, Align.CENTER, Align.MIN)).moved(Location((0, 0, -12)))
    plane, axis = Plane.YZ.offset(50), Vector(0, 1, 0)
    assert section_second_moment(channel, plane, axis) == pytest.approx(
        section_second_moment(channel, plane, axis, skin_only=False), rel=1e-9)


def test_bending_axis_and_centroid():
    """I is about the section's own centroid (a bar off the plane's origin), bending about the given axis."""
    bar = _bar(10, 20).moved(Location((0, 30, -40)))
    plane = Plane.YZ.offset(50)
    assert section_second_moment(bar, plane, Vector(0, 1, 0), skin_only=False) == pytest.approx(10 * 20**3 / 12)
    assert section_second_moment(bar, plane, Vector(0, 0, 1), skin_only=False) == pytest.approx(20 * 10**3 / 12)
    with pytest.raises(ValueError):
        section_second_moment(bar, plane, Vector(1, 0, 0))
    with pytest.raises(ValueError):
        section_second_moment(bar, Plane.YZ.offset(150), Vector(0, 1, 0))      # past the bar's end: no section


def test_extreme_fibre():
    """c is the farthest fibre from the centroidal axis, square to the bending axis: a T, its web 17.5 below."""
    bar = _bar(10, 20).moved(Location((0, 30, -40)))
    plane = Plane.YZ.offset(50)
    assert section_properties(bar, plane, Vector(0, 1, 0)).c == pytest.approx(10.0)
    assert section_properties(bar, plane, Vector(0, 0, 1), skin_only=False).c == pytest.approx(5.0)
    flange = Box(100, 30, 5, align=(Align.MIN, Align.CENTER, Align.MIN)).moved(Location((0, 0, 20)))
    web = Box(100, 5, 20, align=(Align.MIN, Align.CENTER, Align.MIN))
    tee = section_properties(flange + web, plane, Vector(0, 1, 0), skin_only=False)
    assert tee.c == pytest.approx(17.5)                       # centroid (150 x 22.5 + 100 x 10) / 250 = 17.5
    assert tee.i == pytest.approx(30 * 5**3 / 12 + 150 * 5**2 + 5 * 20**3 / 12 + 100 * 7.5**2)


def test_stations_take_their_weakest_sample():
    """R42: a station's I is the least of its samples, at most SAMPLE_STEP apart; a sample on a part face square to the
    beam is taken either side of it. A 0.25 mm neck at 50.25 .. 50.5, its start on a sample, sets its station's I."""
    thick, thin = 10 * 20**3 / 12, 10 * 10**3 / 12
    neck = Box(0.25, 10, 5, align=(Align.MIN, Align.CENTER, Align.MIN))
    bar = _bar(10, 20) - neck.moved(Location((50.25, 0, 5))) - neck.moved(Location((50.25, 0, -10)))
    beam = beam_stations(bar, Plane.YZ, 100.0, Vector(0, 1, 0), skin_only=False)
    assert [round(x.s, 6) for x in beam[10].samples][:2] == [50.25 + 0.01, 50.75]   # the neck side
    assert beam[10].i == pytest.approx(thin) and beam[10].weakest.s == pytest.approx(50.26)
    assert beam[9].i == pytest.approx(thick) and beam[11].i == pytest.approx(thick)


# --- the leg as two beams ---

def _cut_spans():
    """The spans each link is cut over: the femur from its axis to the knee; the tibia from the knee to the shank's top
    block's end and from its foot block's top to the foot centre (its lattice between is rows of formulas)."""
    lattice = (P.TIBIA_JOINT_S + P.SHANK_TOP_BLOCK, tibia_shank.foot_block_top_s())
    return {"femur": [(0.0, P.FEMUR_LEN)], "tibia": [(0.0, lattice[0]), (lattice[1], P.TIBIA_LEN - P.FOOT_R)]}


def test_link_stations_cover_the_links():
    """Each cut span in stations at most STATION_STEP apart, sampled at most SAMPLE_STEP apart; the tables cover each
    link whole, from its start to its end, the tibia's lattice rows filling the gap between its spans."""
    for link, spans in _cut_spans().items():
        beam = stiffness.link_beams()[link]
        assert all(st.ds <= stiffness.STATION_STEP + 1e-9 and st.i > 0 for st in beam)
        for a, b in spans:
            span = [st for st in beam if a <= st.s <= b]
            assert sum(st.ds for st in span) == pytest.approx(b - a)
            assert span[0].s == pytest.approx(a + span[0].ds / 2) and span[-1].s == pytest.approx(b - span[-1].ds / 2)
            s = [x.s for st in span for x in st.samples]             # R42: the sections, in order along the link
            assert s[0] <= a + stiffness.SAMPLE_STEP / 2 + 0.01 and s[-1] >= b - stiffness.SAMPLE_STEP / 2 - 0.01
            assert max(q - p for p, q in zip(s, s[1:])) <= stiffness.SAMPLE_STEP + 0.02   # nudged off faces by 0.01
        assert all(abs(x.s - st.s) <= st.ds / 2 + 0.01 for st in beam for x in st.samples)
        rows = stiffness.link_tables()[link]
        assert sum(r.ds for r in rows) == pytest.approx(spans[-1][1])
        assert all(q.s - q.ds / 2 == pytest.approx(p.s + p.ds / 2) for p, q in zip(rows, rows[1:]))


def test_femur_neck_is_found():
    """R42: the femur's weakest section is the neck where the knee plate's hub hole meets the arm's plug window
    (x 107.5 .. 110.45): its stations' stress rows take it, and their deflection counts it over its own length (Task
    3's ruling). It was under 5,000 mm^4 with the window open below; bar A (FEMUR_PLUG_BAR_T, R64) closes it, which
    gives the neck a bottom chord: about 18,700 with the window's rounded corners (FEMUR_PLUG_WINDOW_R), 21,800 where
    they widen it at x 110.25, still the femur's weakest, under the 31,000 just past it."""
    w = stiffness.weakest_sections()["femur"]
    assert 107.5 <= w.s <= 111.0 and 15000.0 < w.i < 20000.0
    assert sum(st.i < 25000.0 for st in stiffness.link_beams()["femur"]) == 2     # the two stations either side of 110


def test_femur_channel_is_all_skin():
    """Mid-beam the femur is a 3 mm walled channel, under twice the skin: its skin is its whole section."""
    from cad.parts import femur
    solid, axis = femur.build().solid, Vector(0, 1, 0)
    plane = Plane(origin=(67.5, 0, 0), x_dir=(0, 1, 0), z_dir=(1, 0, 0))     # between a rib and a tie slot pair
    assert section_second_moment(solid, plane, axis) == pytest.approx(
        section_second_moment(solid, plane, axis, skin_only=False), rel=1e-9)


@pytest.mark.parametrize("stance", ["walk", "low"])
def test_levers_follow_the_stance(stance):
    """The femur's lever at its axis is the stance's reach, the two links meet at the knee, the foot's own is 0."""
    st = STANCES[stance]
    assert stiffness.lever(stance, "femur", 0.0) == pytest.approx(st.reach, abs=1e-6)
    assert stiffness.lever(stance, "femur", P.FEMUR_LEN) == pytest.approx(stiffness.lever(stance, "tibia", 0.0))
    assert stiffness.lever(stance, "tibia", P.TIBIA_LEN - P.FOOT_R) == pytest.approx(0.0, abs=1e-6)


def test_deflection_is_the_sum_over_the_links():
    """Each link's share is F d^2 ds / (E I) over its rows, I the station's samples in series (Task 3's ruling), plus F
    e_u^2 ds / ga over the rows with a shear stiffness (the leg redesign's Task 4: the femur's truss web; e_u the row's
    tangent along the leg plane's u, square to the vertical force); its bending part is no more than R42's
    weakest-sample integration gives."""
    for stance in ("walk", "low"):
        c = stiffness.compliance(stance)
        f = stiffness.governing_force().newtons
        for link, rows in stiffness.link_tables().items():
            d = [stiffness.lever(stance, link, r.s) for r in rows]
            e = [stiffness.link_point(stance, link, r.s)[1] for r in rows]
            bending = sum(f * x * x * r.ds / (P.LEG_E * r.i_in) for x, r in zip(d, rows))
            shear = sum(f * t[0] ** 2 * r.ds / r.ga for t, r in zip(e, rows) if r.ga is not None)
            assert c[link] * f == pytest.approx(bending + shear)
            weakest = beam_deflection(stiffness.link_beams()[link], lambda s: stiffness.lever(stance, link, s), f)
            cut = sum(f * x * x * r.ds / (P.LEG_E * r.i_in) for x, r in zip(d, rows) if r.source != "lattice")
            assert cut <= weakest                                   # the cut rows: the tibia's lattice has no samples
        assert foot_deflection_mm(stance) == pytest.approx(f * sum(c.values()))
        assert stiffness.deflection_mm(stance, f) == pytest.approx(foot_deflection_mm(stance))


def test_bending_stress():
    """R42: M c / I under the governing force, M its lever's moment, at each link's weakest section and its peak (the
    worse pose); the peak is the largest over every sample."""
    f = stiffness.governing_force().newtons
    weak = stiffness.weakest_sections()
    for link, (at_weak, peak) in stiffness.stresses().items():
        w = weak[link]
        assert at_weak.at == w and at_weak.mpa == pytest.approx(
            max(f * stiffness.lever(s, link, w.s) * w.c / w.i for s in ("walk", "low")))
        every = [stiffness.bending_stress_mpa(s, link, x, f) for st in stiffness.link_beams()[link]
                 for x in st.samples for s in ("walk", "low")]
        assert peak.mpa == pytest.approx(max(every)) and peak.mpa >= at_weak.mpa


# --- the foot force (R41) ---

def test_tripod_forces_from_statics():
    feet = [(0.0, 0.0), (90.0, 0.0), (0.0, 60.0)]
    assert tripod_forces(feet, (30.0, 20.0), 30.0) == pytest.approx([10.0, 10.0, 10.0])
    assert tripod_forces(feet, (90.0, 0.0), 30.0) == pytest.approx([0.0, 30.0, 0.0], abs=1e-9)
    f = tripod_forces(feet, (20.0, 10.0), 50.0)
    assert sum(f) == pytest.approx(50.0)
    assert sum(fi * x for fi, (x, _) in zip(f, feet)) == pytest.approx(50.0 * 20.0)
    assert sum(fi * y for fi, (_, y) in zip(f, feet)) == pytest.approx(50.0 * 10.0)


def test_brief_force():
    assert stiffness.brief_force() == pytest.approx(38.82, abs=0.01)   # R67: LOW_REACH 85 (33.0 at 100)


def test_static_foot_loads_carry_the_robot():
    """Arm on, the battery at both ends of its rail, both tripods, the feet at the walk and low stances: each tripod's
    three forces carry the weight and balance its moments at the CoM, every one of them pushing up."""
    loads = stiffness.static_foot_loads()
    assert {(r.battery_x, r.stance) for r in loads} == {(x, s) for x in (P.BATT_X_MIN, P.BATT_X_MAX)
                                                        for s in ("walk", "low")}
    assert len(loads) == 2 * 2 * len(mass_report.tripods())
    for r in loads:
        robot = mass_report.robot_inertial(r.battery_x, arm=True)
        w = robot.mass * stiffness.GRAVITY
        com = np.array(robot.com[:2]) / mass_report.M_PER_MM
        feet = np.array([[p.X, p.Y] for p in stiffness.feet(r.stance, r.legs)])
        f = np.array(r.forces)
        assert f.sum() == pytest.approx(w) and f @ feet == pytest.approx(w * com)
        assert (f > 0).all()


def test_governing_force():
    """The larger of the brief's force (38.8 N since R67, 33 N before) and the worst static foot force x
    SHOCK_FACTOR."""
    worst = max(max(r.forces) for r in stiffness.static_foot_loads())
    g = stiffness.governing_force()
    assert g.newtons == pytest.approx(max(stiffness.brief_force(), worst * P.SHOCK_FACTOR))
    assert g.newtons >= stiffness.brief_force()


# --- run_all ---

def test_stiffness_rows_in_run_all():
    """run_all's hard row is the worse of the walk and low deflections under the governing force, naming the stance
    and the force; the brief's force (38.8 N, R67), the static foot forces and the weakest sections are reported."""
    assert checks.stiffness_checks in checks.CHECKS
    by = {r.name: r for r in checks.stiffness_checks()}
    hard = by["stiffness: foot deflection"]
    assert hard.hard and hard.ok
    worst = max(("walk", "low"), key=foot_deflection_mm)
    assert f"{foot_deflection_mm(worst):.2f} mm at {worst}" in hard.value
    assert f"{stiffness.governing_force().newtons:.1f} N" in hard.value and "not FEA" in hard.value
    reported = ["stiffness: under the brief's force", "stiffness: static foot forces", "stiffness: weakest sections",
                "stiffness: peak bending stress", "stiffness: LC2 sideways foot deflection"]
    nut = "strength: shank nut bearing (LC3)"
    strength = ["strength: LC2 fatigue", "strength: LC3 stall envelope", "strength: lattice buckling (LC3 x 1.5)",
                "strength: shank joint (LC3)"]
    assert sorted(by) == sorted(reported + strength + [hard.name, nut, checks.PLATE_ROW, checks.PLATE_SPAN_ROW])
    assert not any(by[n].hard for n in reported + [nut, checks.PLATE_ROW, checks.PLATE_SPAN_ROW])
    assert all(by[n].hard for n in strength)
    assert (checks.LC2_SIDEWAYS_ROW, checks.LC2_STRENGTH_ROW, checks.LC3_STRENGTH_ROW, checks.BUCKLING_ROW,
            checks.JOINT_ROW, checks.NUT_ROW) == (reported[-1], *strength, nut)
    brief = by["stiffness: under the brief's force"]
    assert "38.8 N" in brief.value and brief.ok
    for stance in ("walk", "low"):
        assert f"{stance} {stiffness.deflection_mm(stance, stiffness.brief_force()):.2f} mm" in brief.value
    f, n, _ = stiffness.worst_static_load()
    assert f"worst {n} {f:.1f} N" in by["stiffness: static foot forces"].value
    sigma = by["stiffness: peak bending stress"].value
    for link, (at_weak, peak) in stiffness.stresses().items():
        assert f"{link} {at_weak.mpa:.1f} MPa ({at_weak.mpa / P.LEG_LAYER_MPA:.2f} of it)" in sigma
        assert f"{peak.mpa:.1f} MPa" in sigma
    w = stiffness.weakest_sections()["femur"]
    assert f"femur {w.s:.1f} mm along, I {w.i:.0f} mm^4" in by["stiffness: weakest sections"].value


# --- the skin offset's fallbacks (Minor 8) ---

def test_offset_fallbacks_are_counted(monkeypatch):
    """A section face the offset leaves nothing of counts as vanished (whole skin, rightly), a thick one as neither;
    a face whose offset fails counts as failed, its whole area taken as skin, as before."""
    plane, axis = Plane.YZ.offset(50), Vector(0, 1, 0)
    thick = section_properties(_bar(10, 20), plane, axis)
    channel = _bar(30, 30) - Box(100, 24, 30, align=(Align.MIN, Align.CENTER, Align.MIN)).moved(Location((0, 0, -12)))
    thin = section_properties(channel, plane, axis)
    assert (thick.faces, thick.failed, thick.vanished) == (1, 0, 0)
    assert thin.failed == 0 and thin.vanished == thin.faces >= 1
    monkeypatch.setattr(stiffness, "_inside_offset", lambda *a: (None, stiffness.FAILED))
    failed = section_properties(_bar(10, 20), plane, axis)
    assert (failed.faces, failed.failed, failed.vanished) == (1, 1, 0)
    assert failed.i == pytest.approx(section_properties(_bar(10, 20), plane, axis, skin_only=False).i)


def test_offset_failing_whole_is_taken_wire_by_wire(monkeypatch):
    """Where OCCT can't offset a section face whole (Task 6: the tibia's hollow foot block at s 151.4), it is offset
    wire by wire, the outer wire's region shrunk less each hole's grown: the same skin, not counted failed; where
    those fail too, the face counts as failed."""
    plane, axis = Plane.YZ.offset(50), Vector(0, 1, 0)
    lat = plane.z_dir.cross(axis)
    tube = _bar(20, 30) - Box(100, 10, 12, align=(Align.MIN, Align.CENTER, Align.CENTER)).moved(Location((0, 2, 3)))
    want = [section_properties(tube, plane, ax) for ax in (axis, lat)]
    assert [(w.faces, w.failed, w.vanished) for w in want] == [(1, 0, 0)] * 2
    real = stiffness.BRepOffsetAPI_MakeOffset

    class Offset:                                     # OCCT's offset, failing on the faces `fails` picks
        fails = staticmethod(lambda face: len(stiffness._explore(face, stiffness.TopAbs_WIRE)) > 1)  # a holed one

        def __init__(self, face, join):
            self.mo, self.fail = real(face, join), self.fails(face)

        def Perform(self, d):
            self.mo.Perform(d)

        def IsDone(self):
            return not self.fail and self.mo.IsDone()

        def Shape(self):
            return self.mo.Shape()

    monkeypatch.setattr(stiffness, "BRepOffsetAPI_MakeOffset", Offset)
    for ax, w in zip((axis, lat), want):
        got = section_properties(tube, plane, ax)
        assert (got.faces, got.failed, got.vanished) == (1, 0, 0)
        assert got.i == pytest.approx(w.i, rel=1e-9) and got.c == pytest.approx(w.c)
    monkeypatch.setattr(Offset, "fails", staticmethod(lambda face: True))
    assert section_properties(tube, plane, axis).failed == 1


def test_link_offset_fallbacks_reported():
    """Every sample of both links is counted, and the run_all row reports the counts (none of the femur's or the
    tibia's offsets fail today)."""
    fb = stiffness.offset_fallbacks()
    for link, beam in stiffness.link_beams().items():
        k = fb[link]
        assert k.samples == sum(len(st.samples) for st in beam) and k.faces >= k.samples
        assert k.failed + k.vanished <= k.faces and k.failed == 0
    row = next(r for r in checks.stiffness_checks() if r.name == "stiffness: weakest sections")
    for link, k in fb.items():
        assert f"{link} {k.failed} failed, {k.vanished} thinner than the skin, of {k.faces} faces" in row.value


# --- the load cases LC1-LC3: both bending axes and torsion (leg redesign, Task 3) ---

def test_unit_load_on_a_cantilever():
    """One straight link along u, the contact h below its tip: bending both ways and torsion against closed forms."""
    L, F, h = 100.0, 10.0, 50.0
    st = stiffness.stations(L, 1.0)
    rows = [stiffness.Row(s, ds, 1e4, 2e3, 5.0, 5.0, 3e3, 0.0) for s, ds in st]
    pts = [(np.array([s, 0.0]), np.array([1.0, 0.0])) for s, _ in st]
    contact = np.array([L, -h])
    along, _ = stiffness.link_deflection(rows, pts, contact, np.array([0.0, F]), 0.0)
    assert along == pytest.approx(F * L**3 / (3 * P.LEG_E * 1e4), rel=1e-3)
    _, lat = stiffness.link_deflection(rows, pts, contact, np.zeros(2), F)
    assert lat == pytest.approx(F * L**3 / (3 * P.LEG_E * 2e3) + F * h * h * L / (P.LEG_G * 3e3), rel=1e-3)


def test_unit_load_counts_shear_where_ga_is_set():
    """Rows with ga add F L / ga under a force square to the link, and nothing under one along it."""
    L, F, ga = 100.0, 10.0, 5e4
    st = stiffness.stations(L, 1.0)
    rows = [stiffness.Row(s, ds, 1e4, 2e3, 5.0, 5.0, 3e3, 0.0) for s, ds in st]
    pts = [(np.array([s, 0.0]), np.array([1.0, 0.0])) for s, _ in st]
    contact = np.array([L, 0.0])
    with_ga = [r._replace(ga=ga) for r in rows]
    for force, shear in ((np.array([0.0, F]), F * L / ga), (np.array([F, 0.0]), 0.0)):
        bending, _ = stiffness.link_deflection(rows, pts, contact, force, 0.0)
        assert stiffness.link_deflection(with_ga, pts, contact, force, 0.0)[0] == pytest.approx(bending + shear)


@pytest.mark.parametrize("stance", ["walk", "low"])
def test_lc1_shear_is_the_ga_rows(stance):
    """From the leg redesign's Task 4 the LC1 deflection goes through the unit-load method, shear included (the hard
    row, deflection_mm, with it): LC1's along less the same with every row's ga None is sum F (e x u)^2 / ga ds over
    the rows that have ga, u the force's unit vector and e the row's tangent. The bending part's equality with the old
    F d^2 / (E I) integration was Task 3's test (in git history)."""
    case = next(c for c in stiffness.cases() if c.name == f"LC1 {stance}")
    contact, force = loads.leg_plane(stance).contact, np.array(case.force)
    size = float(np.hypot(*force))
    u = force / size
    bending = shear = 0.0
    for link, rows in stiffness.link_tables().items():
        pts = [stiffness.link_point(stance, link, r.s) for r in rows]
        bending += stiffness.link_deflection([r._replace(ga=None) for r in rows], pts, contact, force,
                                             case.lateral)[0]
        shear += sum(size * (e[0] * u[1] - e[1] * u[0]) ** 2 / r.ga * r.ds
                     for r, (_, e) in zip(rows, pts) if r.ga is not None)
    along = stiffness.evaluate(case).along_mm
    assert shear > 0                                                   # the femur's truss web
    assert along - bending == pytest.approx(shear, rel=1e-6)
    assert stiffness.deflection_mm(stance, size) == pytest.approx(along, rel=1e-6)


def test_femur_couples_override_their_spans():
    """Inside a couple's span (by the station's centre) a row takes the couple's j and its plates' peak shear (the
    final review, F5: it carried none)."""
    rows = stiffness.link_tables()["femur"]
    for c in femur_mod.torsion_couples():
        inside = [r for r in rows if c.s0 <= r.s < c.s1]
        assert inside and all(r.j == pytest.approx(c.j) and r.source == "couple" for r in inside)
        assert c.tau > 0 and all(r.tau == c.tau for r in inside)


def test_rows_carry_the_layer_direction():
    """The tibia's rows whose stress sample sits in its cheeks (s < TIBIA_KNEE_R) bend across the layers (review I2);
    the shank's lattice rows, which have no sample, along them."""
    t = stiffness.link_tables()
    assert all(r.along for r in t["femur"])
    assert all(r.along == (stiffness._stress_s(r) >= P.TIBIA_KNEE_R) for r in t["tibia"])
    lattice = [r for r in t["tibia"] if r.source == "lattice"]
    assert lattice and all(r.along and r.s_stress is None and r.z_in is None for r in lattice)


def test_a_station_straddling_the_cheeks_end_goes_by_its_stress_sample():
    """Today's tibia station 14.82-19.76 is centred past the cheeks' end, but its weakest sample (16.06) is in them."""
    straddling = [r for r in stiffness.link_tables()["tibia"] if r.s - r.ds / 2 < P.TIBIA_KNEE_R < r.s + r.ds / 2]
    assert len(straddling) == 1
    r = straddling[0]
    assert r.s > P.TIBIA_KNEE_R > r.s_stress and not r.along


def test_peaks_take_their_loads_at_the_stress_sample(monkeypatch):
    """A row's stress is taken at its stress sample's own section, s_stress (review I1; 0.0 is a place, not None); its
    deflection stays at the station's centre."""
    case = next(c for c in stiffness.cases() if c.name == "LC3 walk 0")

    def evaluate(row):
        monkeypatch.setattr(stiffness, "link_tables", lambda housing=False: {"femur": (row,)})
        return stiffness.evaluate(case)

    def peak(row):
        return evaluate(row).peaks["femur"]
    row = stiffness.Row(110.0, 5.0, 1e3, 5e4, 6.0, 25.0, 1e3, 3e-3, s_stress=108.0)
    at_sample, at_centre = evaluate(row), evaluate(row._replace(s_stress=None))
    assert at_sample.peaks["femur"].s == 108.0 and at_centre.peaks["femur"].s == 110.0
    assert at_sample.peaks["femur"].mpa == pytest.approx(peak(row._replace(s=108.0, s_stress=None)).mpa)
    assert at_sample.peaks["femur"].mpa != pytest.approx(at_centre.peaks["femur"].mpa)
    assert (at_sample.along_mm, at_sample.lateral_mm) == (at_centre.along_mm, at_centre.lateral_mm)
    at_zero = peak(row._replace(s=2.5, s_stress=0.0))
    assert at_zero.s == 0.0 and at_zero.mpa == pytest.approx(peak(row._replace(s=0.0, s_stress=None)).mpa)


def test_rows_bend_as_their_samples_in_series_and_stress_at_the_weakest():
    """Task 3's ruling: a cut row's i_in and i_lat are its station's samples in series, 1/i = sum(ds_k / i_k) / ds; its
    c's and section moduli z = i / c are its weakest sample's (the smallest in-plane I)."""
    for link, beam in stiffness.link_beams().items():
        cut = [r for r in stiffness.link_tables()[link] if r.source != "lattice"]
        for r, st in zip(cut, beam, strict=True):
            n, w = len(st.samples), st.weakest
            assert r.i_in == pytest.approx(n / sum(1 / x.i for x in st.samples)) and r.i_in >= w.i
            assert r.i_lat == pytest.approx(n / sum(1 / x.i_lat for x in st.samples))
            assert (r.c_in, r.c_lat) == (w.c, w.c_lat)
            assert (r.z_in, r.z_lat) == pytest.approx((w.i / w.c, w.i_lat / w.c_lat)) and r.s_stress == w.s


def test_rows_twist_as_their_torsion_samples_in_series_and_shear_at_the_weakest():
    """j is the series mean of Prandtl solves at samples at most TORSION_STEP apart, each standing for its share of
    the station; tau is the weakest sample's own solve. The femur's station at 112.5 has the neck's last 0.45 mm at its
    weakest sample (J 1,354 mm^4 before bar A), under half the station's J."""
    beam = stiffness.link_beams()["femur"]
    picked = [stiffness._torsion_samples(st) for st in beam]
    assert all(sum(ds for _, ds in p) == pytest.approx(st.ds) for p, st in zip(picked, beam))
    s = [x.s for p in picked for x, _ in p]
    assert max(b - a for a, b in zip(s, s[1:])) <= stiffness.TORSION_STEP + 0.02   # samples are nudged off faces

    def solve(x):
        ras = torsion.raster(femur_mod.without_ribs(), Plane(origin=(x.s, 0, 0), x_dir=(0, 1, 0), z_dir=(1, 0, 0)))
        return torsion.prandtl(torsion.skin(ras, SKIN), ras.res)
    k = next(k for k, st in enumerate(beam) if st.s == pytest.approx(112.5))
    r = stiffness.link_tables()["femur"][k]
    assert r.j == pytest.approx(beam[k].ds / sum(ds / solve(x)[0] for x, ds in picked[k]))
    assert r.tau == pytest.approx(solve(beam[k].weakest)[1])
    assert solve(beam[k].weakest)[0] < 0.5 * r.j


def test_every_station_has_finite_stiffness():                          # Review Focus 5
    for link, rows in stiffness.link_tables().items():
        for r in rows:
            assert all(math.isfinite(v) and v > 0 for v in (r.i_in, r.i_lat, r.j)), (link, r.s)


def test_strength_rows_use_the_conservative_tables(monkeypatch):        # Review Focus 2
    """The hard strength rows read the results without the knee servo's housing, the sideways row those with it. The
    housing adds to the femur's j alone, in its zone alone, and the stresses are statically determinate, so both give
    the same stresses and a swap can't be seen in them (the final review, F8: this test's old form couldn't fail).
    So the housed results are poisoned here, their peaks x 10 and their sideways deflections 10 mm more: the strength
    rows must still pass on the housing-free figures and the sideways row must read the poisoned ones."""
    real = stiffness.case_results

    def poisoned(housing=False):
        out = real(housing)
        return out if not housing else tuple(r._replace(lateral_mm=r.lateral_mm + 10.0, peaks={
            k: p._replace(mpa=10 * p.mpa) for k, p in r.peaks.items()}) for r in out)
    monkeypatch.setattr(stiffness, "case_results", poisoned)
    rows = {r.name: r for r in checks.stiffness_checks()}
    assert rows[checks.LC2_STRENGTH_ROW].hard and rows[checks.LC3_STRENGTH_ROW].hard
    assert rows[checks.LC2_STRENGTH_ROW].ok and rows[checks.LC3_STRENGTH_ROW].ok
    side = rows[checks.LC2_SIDEWAYS_ROW]
    assert not side.hard and not side.ok
    assert all(f"{r.case.stance} {r.lateral_mm:.2f} mm" in side.value for r in poisoned(True) if r.case.kind == "LC2")
    lo, hi = femur_mod.housing_zone()                                 # the housing: j alone, in its zone alone
    for link in ("femur", "tibia"):
        for a, b in zip(stiffness.link_tables(False)[link], stiffness.link_tables(True)[link], strict=True):
            assert a._replace(j=b.j) == b and (b.j > a.j) == (link == "femur" and lo <= a.s < hi)


def test_todays_leg_passes_the_strength_rows():
    rows = {r.name: r for r in checks.stiffness_checks()}
    assert rows[checks.LC2_STRENGTH_ROW].ok and rows[checks.LC3_STRENGTH_ROW].ok


def test_sections_bend_both_ways_and_planes_can_follow_the_axis():
    """Each sample also bends about the in-plane axis square to the joint axis (i_lat, c_lat); plane_at, when given,
    cuts sample s instead of the plane moved along its normal."""
    bar = _bar(10, 20)                                                   # 10 along y (the joint axis), 20 along z
    plain = beam_stations(bar, Plane.YZ, 100.0, Vector(0, 1, 0), skin_only=False)
    x = plain[3].samples[0]
    assert (x.i, x.c) == pytest.approx((10 * 20**3 / 12, 10.0))
    assert (x.i_lat, x.c_lat) == pytest.approx((20 * 10**3 / 12, 5.0))
    cut = []
    by_plane_at = beam_stations(bar, Plane.YZ, 100.0, Vector(0, 1, 0), skin_only=False,
                                plane_at=lambda s: cut.append(s) or Plane.YZ.offset(s))
    assert by_plane_at == plain and len(cut) == sum(len(st.samples) for st in plain)


def test_section_loads_are_the_moment_about_the_section():
    """m_in, the sideways bending moment and the torque are the 3-D moment r x F (u, lateral, w as x, y, z) about the
    section's point, taken about the joint axis, the in-plane normal to the section's axis and along that axis."""
    p, e = np.array([30.0, 20.0]), np.array([math.cos(0.4), math.sin(0.4)])
    contact, force, lateral = np.array([150.0, -90.0]), np.array([12.0, 35.0]), 16.0
    d = contact - p
    m = np.cross([d[0], 0.0, d[1]], [force[0], lateral, force[1]])
    m_in, m_lat, torque = stiffness.section_loads(p, e, contact, force, lateral)
    assert m_in == pytest.approx(-m[1])
    assert torque == pytest.approx(m @ [e[0], 0.0, e[1]])
    assert m_lat == pytest.approx(m @ [-e[1], 0.0, e[0]])


@pytest.mark.parametrize("stance", ["walk", "low"])
def test_link_points_follow_the_links(stance):
    """The femur's sections lie on the hip-knee line, at today's lever from the foot; the tibia's on its bowed axis
    (tibia.axis_point), from the knee to the foot centre; the tangents are unit and point along the link."""
    lp = loads.leg_plane(stance)
    start, end = lp.hip, lp.knee
    e = (end - start) / np.linalg.norm(end - start)
    for s in (0.0, 0.4 * P.FEMUR_LEN, P.FEMUR_LEN):
        p, t = stiffness.link_point(stance, "femur", s)
        assert p == pytest.approx(start + s * e, abs=1e-6) and t == pytest.approx(e, abs=1e-9)
        assert abs(lp.contact[0] - p[0]) == pytest.approx(stiffness.lever(stance, "femur", s), abs=1e-6)
    turn = math.atan2(*(lp.contact + [0.0, P.FOOT_R] - lp.knee)[::-1]) + math.pi / 2   # the tibia frame's -z
    rot = np.array([[math.cos(turn), -math.sin(turn)], [math.sin(turn), math.cos(turn)]])
    for s in (0.0, 40.0, 91.0, 120.0, P.TIBIA_LEN - P.FOOT_R):
        a, b = tibia_mod.axis_point(s), tibia_mod.axis_tangent(s)
        p, t = stiffness.link_point(stance, "tibia", s)
        assert p == pytest.approx(lp.knee + rot @ [a.X, a.Z], abs=1e-6) and t == pytest.approx(rot @ [b.X, b.Z])
        assert abs(lp.contact[0] - p[0]) == pytest.approx(stiffness.lever(stance, "tibia", s), abs=1e-6)
    assert stiffness.link_point(stance, "tibia", P.TIBIA_LEN - P.FOOT_R)[0] == pytest.approx(
        lp.contact + [0.0, P.FOOT_R], abs=1e-6)


def test_tibia_sections_are_square_to_its_bowed_axis():
    """The carried defect (Task 6): the tibia's section planes, which the cuts, the Prandtl solves and link_point
    take, sit on the bowed axis and square to it; at s 97, the bow's peak, 10.66 off the knee-foot chord (s 91 and 10.36
    at the 180 mm tibia, R67)."""
    for s in (40.0, 97.0, 120.0):
        plane = stiffness._section_plane("tibia", s)
        assert tuple(plane.origin) == pytest.approx(tuple(tibia_mod.axis_point(s)))
        assert tuple(plane.z_dir) == pytest.approx(tuple(tibia_mod.axis_tangent(s)))
    assert stiffness._section_plane("tibia", 97.0).origin.X == pytest.approx(10.66, abs=0.01)


def test_femur_couples_come_from_its_layout():
    """The hip clevis (s 0 to PITCH_CLEVIS_R, cantilever) and the beam (FEMUR_HIP_BOX_END to the knee box's far-end
    wall), near the spec's working model: cheeks 6 x 34 less their middle-third windows (the leg redesign's Task 4),
    57 apart, 20 long, /4; flanges 49 x 3, 31 apart, 41 long. The final review (F5): each plate carries the torque
    over the plates' distance as in-plane shear, 1.5 V / A at its peak (a rectangle's), the thinner cheek's (the horn
    cheek, 5 thick by 34 less its window) and a flange's (3 by 49), per N.mm."""
    clevis, beam = femur_mod.torsion_couples()
    assert (clevis.s0, clevis.s1) == (0.0, P.PITCH_CLEVIS_R)
    assert beam.s0 == P.FEMUR_HIP_BOX_END and beam.s1 == pytest.approx(80.5)
    cheek, flange = 6 * (34**3 - (34 / 3)**3) / 12, 3 * 49**3 / 12
    assert clevis.j == pytest.approx(torsion.couple_j(20.0, 57.0, cheek, cheek, cantilever=True), rel=0.05)
    assert beam.j == pytest.approx(torsion.couple_j(41.0, 31.0, flange, flange), rel=0.10)
    assert clevis.tau == pytest.approx(1.5 / (57.15 * 5.0 * (34 - 34 / 3)), rel=1e-3)
    assert beam.tau == pytest.approx(1.5 / (30.32 * 3.0 * 49.0), rel=1e-3)


def test_the_shank_nuts_miss_is_reported_and_held(monkeypatch):
    """The legs in ASA (the user, 2026-12-28): at LC3 the shank joint's nuts bear over ASA's allowable, a miss the user
    accepted. NUT_ROW reports it and fails. JOINT_ROW, hard, holds the washers to the allowable and the nuts to the
    accepted SHANK_NUT_ACCEPTED_MPA, so a change that loads them more stops the build."""
    joint, nut = checks.joint_rows()
    assert (joint.name, joint.hard, joint.ok) == (checks.JOINT_ROW, True, True)
    assert (nut.name, nut.hard, nut.ok) == (checks.NUT_ROW, False, False)
    assert "nut bearing 30.8 MPa" in nut.value and "allowable 28.7" in nut.value and "accepted" in nut.value
    monkeypatch.setattr(P, "SHANK_NUT_ACCEPTED_MPA", 30.0)
    assert not checks.joint_rows()[0].ok
    monkeypatch.setattr(P, "SHANK_NUT_ACCEPTED_MPA", 31.0)
    monkeypatch.setattr(P, "LEG_ALONG_MPA", 47.0)                       # PETG's: the nuts passed there
    assert all(r.ok for r in checks.joint_rows())
    monkeypatch.setattr(P, "LEG_ALONG_MPA", 26.0)                       # the washers' 18.0 over 17.3
    assert not checks.joint_rows()[0].ok


def test_strength_and_sideways_rows_name_their_numbers():
    """The strength rows give, per stance, each link's worst peak (MPa, s, allowable); the sideways row both stances
    with the housing and without."""
    rows = {r.name: r for r in checks.stiffness_checks()}
    results = stiffness.case_results()
    for name, kind in ((checks.LC2_STRENGTH_ROW, "LC2"), (checks.LC3_STRENGTH_ROW, "LC3")):
        for stance in ("walk", "low"):
            for link in ("femur", "tibia"):
                p = max((r.peaks[link] for r in results if r.case.kind == kind and r.case.stance == stance),
                        key=lambda q: q.mpa / q.allowable)
                assert f"{link} {p.mpa:.1f} MPa at s {p.s:.1f} mm (allowable {p.allowable:.1f}" in rows[name].value
    side = rows[checks.LC2_SIDEWAYS_ROW].value
    for housing in (True, False):
        for r in stiffness.case_results(housing):
            if r.case.kind == "LC2":
                assert f"{r.case.stance} {r.lateral_mm:.2f} mm" in side


def test_lattice_member_forces_and_the_buckling_row(monkeypatch):
    """Ruling 2 at row level (Task 6 fix round 1): lattice_member_forces is tibia_shank.member_forces at each lattice
    row with the loads in place (the leg plane's shear to the side faces, the sideways force to the front and back
    faces), its worst per member; BUCKLING_ROW reads all three, each one's worst over LC3 against its euler_capacity,
    and fails when only the front/back diagonal would buckle."""
    lc3 = [c for c in stiffness.cases() if c.kind == "LC3"]
    rows = [r for r in stiffness.link_tables()["tibia"] if r.source == "lattice"]
    assert rows and all(abs(c.lateral) > 1.0 for c in lc3)          # a sideways force, so a swap would show
    worst = []
    for c in lc3:
        contact, force = loads.leg_plane(c.stance).contact, np.array(c.force)
        want = []
        for r in rows:
            p, e = stiffness.link_point(c.stance, "tibia", r.s)
            m_in, m_lat, torque = stiffness.section_loads(p, e, contact, force, c.lateral)
            want.append((tibia_shank.member_forces(m_in=m_in, m_lat=m_lat, torque=torque,
                                                   shear=float(force @ np.array([-e[1], e[0]])), lateral=c.lateral,
                                                   axial=float(force @ e), s=r.s), r.s))
        got = stiffness.lattice_member_forces(c)
        for k, g in enumerate(got):
            assert tuple(g) == pytest.approx(max((f[k], s) for f, s in want)), (c.name, k)
        worst.append((got, c.name))
    row, cap = checks.buckling_row(), tibia_shank.euler_capacity()
    assert row.hard and row.ok
    for k, what in enumerate(("chord", "side diagonal", "front/back diagonal")):
        m, name = max(((f[k], name) for f, name in worst), key=lambda x: x[0].newtons)
        assert (f"{what} {m.newtons:.1f} N at s {m.s:.1f} mm ({name}) x {P.BUCKLING_FACTOR:g} vs {cap[k]:.0f} N"
                in row.value)
    fb = max(f[2].newtons for f, _ in worst)
    monkeypatch.setattr(tibia_shank, "euler_capacity",
                        lambda: tibia_shank.Members(cap.chord, cap.side, 0.99 * fb * P.BUCKLING_FACTOR))
    assert not checks.buckling_row().ok


# --- the leg redesign's Task 7: the knee servo's housing in the femur's torsion; the femur cut without its ribs ---

def test_housing_adds_torsion_only_in_its_zone():
    lo, hi = femur_mod.housing_zone()
    with_h, without = stiffness.link_tables(True)["femur"], stiffness.link_tables(False)["femur"]
    for a, b in zip(with_h, without):
        assert (a.j > b.j) if lo <= a.s < hi else (a.j == b.j)


def test_lc2_with_the_housing_beats_today():                           # Review Focus 2
    # No belly plate yet: without the housing the knee box is as open as today's (spec 11: about 4 mm with it)
    lat = {r.case.stance: r.lateral_mm for r in stiffness.case_results(True) if r.case.kind == "LC2"}
    assert lat["walk"] < 6.07 and lat["low"] < 5.38


def test_housing_j_is_bredt_on_its_walls():
    """The housing's J: Bredt on (body[2] - wall) x (body[1] - wall), 33 x 22.7 mm, the line integral its perimeter over
    the wall (2 mm), scaled by STS3215_HOUSING_G / LEG_G to the legs' plastic; added to the femur's rows in housing_zone, the
    tibia's untouched."""
    a, b = 35.0 - 2.0, 24.7 - 2.0
    want = 4 * (a * b) ** 2 / (2 * (a + b) / 2.0) * 1000.0 / (1965.0 / 2.7)
    assert want == pytest.approx(55371.4, abs=0.1)     # 60447.1 in PETG
    assert stiffness.housing_j() == pytest.approx(want)
    lo, hi = femur_mod.housing_zone()
    with_h, without = stiffness.link_tables(True), stiffness.link_tables(False)
    assert any(lo <= r.s < hi for r in with_h["femur"])
    for a_row, b_row in zip(with_h["femur"], without["femur"]):
        assert a_row.j - b_row.j == (pytest.approx(want) if lo <= a_row.s < hi else 0.0)
        assert a_row._replace(j=b_row.j) == b_row                     # only j changes
    assert with_h["tibia"] == without["tibia"]


def test_femur_is_cut_without_its_ribs():
    """The stiffness sections cut the femur before its crush ribs are fused on: they're crushed by design and carry
    nothing, and their slanted lead-ins stay away from the section samples. The belly plate is fused on where it is
    anchored, without its ribs either (femur.link_solid, the leg redesign's Task 10). The ear's ribs on the arm's
    rebate (femur.belly_ribs) stand inside the ear, which is fused on with its fits closed: they add nothing either."""
    from cad.parts import belly_plate, crush_rib
    from cad.paths import hits
    solid = stiffness._link_solid("femur")
    assert solid is femur_mod.link_solid()
    assert solid.volume == pytest.approx(femur_mod.without_ribs().volume + belly_plate.anchored_solid().volume)
    for r in femur_mod.knee_ribs() + belly_plate.ribs():
        rib = crush_rib.solid(r)
        assert hits(solid, rib) < 0.5 * rib.volume                      # at most its root
    for r in femur_mod.belly_ribs():
        rib = crush_rib.solid(r)
        assert hits(femur_mod.without_ribs(), rib) < 0.5 * rib.volume   # at most its root in the arm
        assert hits(belly_plate.anchored_solid(), rib) > 0.5 * rib.volume   # the rest in the seated ear
