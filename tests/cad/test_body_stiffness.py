"""Task 2 of the closed-box body: the body's shell model (cad.body_stiffness), read from today's CAD, and its load
cases."""
import dataclasses
import re
import time

import numpy as np
import pytest
from build123d import Plane, Vector

from cad import arm, body, body_stiffness, body_walls, checks, mass_report, stiffness
from cad import params as P
from cad.parts import body_bottom, fuse_panel
from hexapod.config import LEG_NAMES

GOAL_ROWS = {"body stiffness: twist", "body stiffness: hips", "body stiffness: arm pad", "body stiffness: battery floor"}
"""The hard rows: the goals the build holds, with the arm's STEPs. The structure mass is reported (the user chose twist
over mass). Without the arm's STEPs the arm pad isn't measured, so its row is reported too (`_goal_rows`)."""
PAD_ROW = "body stiffness: arm pad"


def _goal_rows() -> set[str]:
    """The hard rows in this checkout: GOAL_ROWS, less the arm pad's without the arm's STEPs."""
    return GOAL_ROWS - ({PAD_ROW} if arm.steps_missing() else set())


def _cell(grid, x: float, y: float) -> tuple[int, int]:
    """The plate grid's cell holding the plan point (x, y)."""
    return int((x - grid.origin[0]) // grid.h), int((y - grid.origin[1]) // grid.h)


def test_wall_lines_are_the_walls():
    """One line per body_walls.walls() entry, on its centre line end to end, held by the top plate's solid; each sampled
    WALL_SAMPLE_PAST past its faces (BR13), each named once."""
    walls, lines = body_walls.walls(), body.wall_lines()
    assert len(lines) == len(walls) and len({line.name for line in lines}) == len(lines)
    for w, line in zip(walls, lines):
        assert line.label == "body_top"
        ends = ((w.x0, w.line), (w.x1, w.line)) if w.along_x else ((w.line, w.y0), (w.line, w.y1))
        assert tuple(line.a) + tuple(line.b) == pytest.approx(ends[0] + ends[1])
        assert line.half == pytest.approx(P.BODY_WALL_T / 2 + body.WALL_SAMPLE_PAST)


def test_plate_grids_read_the_cad():
    """The bottom plate's grid: its material area is the plate's top face's within 6 % (the grid reads a band of
    cells along every edge, the legs' sweeps' and the windows' included; measured 2026-12-03: 5.7 % with the old
    windows on the trimmed outline (Task 4), 3.6 % with none (Task 9 (a)); 6 % leaves room for the isogrid's edges), a
    thinned spot reads BODY_BOTTOM_THIN, and within 12 mm of each hip axis it reads the yaw stack's 7 mm holder arm in
    the hip's core (at least 4 cells; the core is its features MIN_WALL round, too narrow for the 4 mm cells to read
    whole, and half of it is the features' own cuts) and no more than BODY_BOTTOM_THIN where the floor is thinned."""
    hip_r = 12.0                                                               # mm, round each hip axis
    grid = body_stiffness.grids(body_stiffness.MESH)["body_bottom"]
    z_top = body.bottom_z()[1]
    top_face = sum(f.area for f in body_bottom.build().solid.faces()
                   if abs(f.center().Z - z_top) < 1e-6 and f.normal_at().Z > 0.99)
    assert (grid.t > 0).sum() * body_stiffness.MESH ** 2 == pytest.approx(top_face, rel=0.06)
    probe = Vector(-75.0, 20.0, 0)                          # the thinned bay floor, between the isogrid's windows
    assert min(w.distance_to(probe) for w in body_bottom._windows()) >= 2 * grid.h
    assert grid.t[_cell(grid, probe.X, probe.Y)] == pytest.approx(P.BODY_BOTTOM_THIN)
    nx, ny = grid.t.shape
    xs, ys = grid.origin[0] + grid.h * (np.arange(nx) + 0.5), grid.origin[1] + grid.h * (np.arange(ny) + 0.5)
    thin = body_bottom._thin()
    for n in LEG_NAMES:
        p = body.hip_location(n).position
        near = [(i, j) for i in range(nx) for j in range(ny) if np.hypot(xs[i] - p.X, ys[j] - p.Y) <= hip_r]
        assert sum(abs(grid.t[c] - 7) < 0.5 for c in near) >= 4, n
        assert all(grid.t[i, j] <= P.BODY_BOTTOM_THIN + 1e-9 for i, j in near
                   if any(f.is_inside(Vector(xs[i], ys[j], 0)) for f in thin)), n


def test_mirror_edges_read_alike():
    """The top plate's grid along the arm pad's thickened square's edges, y = +-ARM_PAD_HALF (cell centres on them
    at MESH): the two rows read alike (the rays are nudged toward the centre line), and they read the thickening,
    ARM_PAD_T, though the rib walls stand beside them (only the wall's own width is capped)."""
    grid = body_stiffness.grids(body_stiffness.MESH)["body_top"]
    nx, ny = grid.t.shape
    xs, ys = grid.origin[0] + grid.h * (np.arange(nx) + 0.5), grid.origin[1] + grid.h * (np.arange(ny) + 0.5)
    cols = np.flatnonzero(np.abs(xs - P.ARM_PAD_X) <= P.ARM_PAD_HALF)
    left, right = (grid.t[cols, int(np.argmin(np.abs(ys - y)))] for y in (P.ARM_PAD_HALF, -P.ARM_PAD_HALF))
    assert list(left) == list(right)
    assert np.median(left) == pytest.approx(P.ARM_PAD_T)


def test_cases_are_finite_and_positive():
    tw = body_stiffness.twist()
    assert tw.nm_per_deg > 0 and sum(tw.shares.values()) == pytest.approx(1.0, abs=0.02)
    assert len(body_stiffness.hip_cases()) == 12 and all(c.mm_per_n > 0 for c in body_stiffness.hip_cases())
    assert len(body_stiffness.floor_cases()) == 2
    pads = body_stiffness.pad_cases()
    assert [c.pose for c in pads] == ([] if arm.steps_missing() else ["stowed", "pick"])
    assert all(c.deg_per_nm > 0 for c in pads)


def _thin_filled(grid):
    """The bottom plate's grid with the material cells whose centres lie in its thinned floor (body_bottom._thin) back
    at the plate's full thickness: a stiffer body the model must rank the same at every mesh (BR35: a change both
    Task 9's parts have, with or without windows)."""
    nx, ny = grid.t.shape
    xs, ys = grid.origin[0] + grid.h * (np.arange(nx) + 0.5), grid.origin[1] + grid.h * (np.arange(ny) + 0.5)
    segments = np.concatenate([body_stiffness._segments(f.wrapped, Plane.XY.offset(f.center().Z))
                               for f in body_bottom._thin()])
    z0, z1 = body.bottom_z()
    thin = body_stiffness._inside(segments, xs, ys) & (grid.t > 0)
    return dataclasses.replace(grid, t=np.where(thin, z1 - z0, grid.t))


def _measure(mesh: float) -> dict[str, float]:
    """At the mesh, today's body: the twist's N*m/deg and the arm pad's deg/(N*m) ("pad stowed", "pad pick"; none
    without the arm's STEPs), and the thin-filled body's over today's for the twist and the LF walk hip."""
    today = body_stiffness.grids(mesh)
    out = []
    for filled, gs in enumerate((today, {**today, "body_bottom": _thin_filled(today["body_bottom"])})):
        bm = body_stiffness._build(gs)
        hip = next(c.mm_per_n for c, _ in body_stiffness._hip_runs(bm) if (c.leg, c.stance) == ("LF", "walk"))
        out.append((body_stiffness._twist(bm)[0].nm_per_deg, hip))
        if not filled:
            pads = {f"pad {c.pose}": c.deg_per_nm for c, _ in body_stiffness._pad_runs(bm)}
        del bm
    (twist, hip), (twist_filled, hip_filled) = out
    return {"twist": twist, "twist ratio": twist_filled / twist, "hip ratio": hip_filled / hip, **pads}


def test_twist_converges_with_the_mesh():                # Review Focus 4
    """The model ranks bodies the same at MESH and 0.75 MESH: a change's ratio (here the bottom plate's thinned floor
    filled back to full thickness) agrees within 5 % for the twist and the LF walk hip. The absolute twist and the pick
    pad's deg/(N*m) agree within 15 %: the grids' alignment with the CAD moves them more than the mesh does (the
    module's docstring). The stowed pad's isn't asserted: it hangs on the alignment (the docstring), and pick governs
    the pad."""
    coarse, fine = _measure(body_stiffness.MESH), _measure(0.75 * body_stiffness.MESH)
    assert coarse["twist ratio"] == pytest.approx(fine["twist ratio"], rel=0.05)
    assert coarse["hip ratio"] == pytest.approx(fine["hip ratio"], rel=0.05)
    assert coarse["twist"] == pytest.approx(fine["twist"], rel=0.15)
    assert ("pad pick" in coarse) == (not arm.steps_missing())
    if "pad pick" in coarse:
        assert coarse["pad pick"] == pytest.approx(fine["pad pick"], rel=0.15)


def test_check_runs_in_time():
    """A fresh model (the module's caches cleared; the parts and the foot force stay built, as in the build) and every
    case in under 120 s."""
    body_stiffness.model.cache_clear()
    body_stiffness.grids.cache_clear()
    start = time.perf_counter()
    body_stiffness.twist()
    body_stiffness.hip_cases()
    body_stiffness.pad_cases()
    body_stiffness.floor_cases()
    body_stiffness.peak_stresses()
    assert time.perf_counter() - start < 120


# --- Task 3: the baseline and the rows that compare against it ---

def _rows() -> dict:
    return {r.name: r for r in checks.body_stiffness_checks()}


def test_rows_compare_against_the_baseline(monkeypatch):
    monkeypatch.setattr(body_stiffness, "twist", lambda mesh=None: body_stiffness.Twist(
        3.0 * P.BODY_BASELINE_TWIST_NM_PER_DEG, {"behind": .5, "at": .3, "ahead": .2}))
    rows = _rows()
    assert rows["body stiffness: twist"].ok and "3.00" in rows["body stiffness: twist"].value
    assert {n for n, r in rows.items() if r.hard} == _goal_rows()


def _at_baseline(first_factor: float = 1.0) -> list:
    """The hip cases exactly at their baselines (the first one scaled), whatever the body is now."""
    return [c._replace(mm_per_n=P.BODY_BASELINE_HIP_MM_PER_N[f"{c.leg} {c.stance}"] * (first_factor if i == 0 else 1.0))
            for i, c in enumerate(body_stiffness.hip_cases())]


def test_the_rows_read_the_body_against_its_baseline():
    """Every row prints; the geometry is final, so the goal rows pass: the twist ratio printed in its row is at least
    BODY_TWIST_GAIN_MIN, and the hips, the arm pad and the battery floor are no softer than their baselines."""
    rows = _rows()
    for name in ("twist", "hips", "arm pad", "arm pad stowed", "battery floor", "peak stress"):
        assert rows[f"body stiffness: {name}"].value
    assert "x the baseline" in rows["body stiffness: twist"].value and "of its baseline" in rows[
        "body stiffness: hips"].value
    assert rows["body: structure mass"].value
    assert {n for n, r in rows.items() if r.hard} == _goal_rows()
    twist = rows["body stiffness: twist"]
    printed = float(re.search(r"N\*m/deg, ([\d.]+) x the baseline", twist.value).group(1))
    assert twist.ok and printed >= P.BODY_TWIST_GAIN_MIN
    for name in ("hips", "arm pad", "battery floor"):
        assert rows[f"body stiffness: {name}"].ok


def test_goal_rows_are_hard():
    """The twist, hips, arm pad and battery floor are hard (the arm pad with the arm's STEPs). The structure mass stays
    reported, with the user's 2026-12-04 choice of twist over mass in its text; the stowed pad and the peak stress are
    reported too."""
    rows = _rows()
    assert {n for n, r in rows.items() if r.hard} == _goal_rows()
    mass = rows["body: structure mass"]
    assert not mass.hard and "2026-12-04" in mass.value


def test_a_hip_case_at_its_baseline_passes_the_hips_row(monkeypatch):
    at = _at_baseline()
    monkeypatch.setattr(body_stiffness, "hip_cases", lambda: at)
    row = _rows()["body stiffness: hips"]
    assert row.ok and "1.00" in row.value


def test_a_softer_hip_case_fails_the_hips_row(monkeypatch):
    soft = _at_baseline(1.01)
    monkeypatch.setattr(body_stiffness, "hip_cases", lambda: soft)
    row = _rows()["body stiffness: hips"]
    assert not row.ok and f"{soft[0].leg} {soft[0].stance}" in row.value


def test_a_nan_hip_case_fails_the_hips_row(monkeypatch):
    """A case the model couldn't measure (NaN) is no proof of stiffness: it fails the row, as a softer one does."""
    bad = _at_baseline(float("nan"))
    monkeypatch.setattr(body_stiffness, "hip_cases", lambda: bad)
    assert not _rows()["body stiffness: hips"].ok
    assert body_stiffness.softer({"case": float("nan")}, {"case": 1.0})     # the searches' rule too


def test_recomputation_noise_is_not_softer(monkeypatch):
    noisy = [c._replace(mm_per_n=c.mm_per_n * (1 + body_stiffness.BASELINE_RTOL / 10)) for c in _at_baseline()]
    monkeypatch.setattr(body_stiffness, "hip_cases", lambda: noisy)
    assert _rows()["body stiffness: hips"].ok


def test_the_pad_rows(monkeypatch):
    """Each pad row states its margin as the hips' and the battery floor's do: its multiple of its baseline and the
    goal, 1.00 or less (R54 of the Fin-Ray plan, settled in the claw plan's Task 8)."""
    rows = _rows()
    assert rows["body stiffness: arm pad stowed"].hard is False and "BR14" in rows[
        "body stiffness: arm pad stowed"].value
    for name in ("arm pad", "arm pad stowed"):
        assert re.search(r"[\d.]+ of its baseline [\d.]+ \(1\.00 or less is the goal\)",
                         rows[f"body stiffness: {name}"].value), rows[f"body stiffness: {name}"].value
    soft = [c._replace(deg_per_nm=P.BODY_BASELINE_PAD_DEG_PER_NM[c.pose] * (1.5 if c.pose == "stowed" else 1.0))
            for c in body_stiffness.pad_cases()]
    monkeypatch.setattr(body_stiffness, "pad_cases", lambda: soft)
    rows = _rows()
    assert rows["body stiffness: arm pad"].ok and not rows["body stiffness: arm pad stowed"].ok
    monkeypatch.setattr(body_stiffness, "pad_cases", lambda: [])
    rows = _rows()
    for name in ("arm pad", "arm pad stowed"):
        assert rows[f"body stiffness: {name}"].ok and rows[f"body stiffness: {name}"].value.startswith("skipped")


def test_the_arm_pad_row_is_hard_only_when_measured(monkeypatch):
    """Without the arm's STEPs the arm pad isn't measured: its row is reported (ok, "skipped"), so a hard PASS never
    means "not measured", and the twist, hips and battery floor stay hard. With them (its cases at their baselines
    here) the four goal rows are hard."""
    monkeypatch.setattr(arm, "steps_missing", lambda: f"the SO-101 STEPs aren't in cad/vendor/so101/step: {arm.FETCH}")
    rows = _rows()
    pad = rows[PAD_ROW]
    assert pad.ok and not pad.hard and pad.value.startswith("skipped")
    assert {n for n, r in rows.items() if r.hard} == GOAL_ROWS - {PAD_ROW}
    at = [body_stiffness.PadCase(pose, 0.0, 0.0, P.BODY_BASELINE_PAD_DEG_PER_NM[pose]) for pose in ("stowed", "pick")]
    monkeypatch.setattr(arm, "steps_missing", lambda: "")
    monkeypatch.setattr(body_stiffness, "pad_cases", lambda: at)
    rows = _rows()
    assert rows[PAD_ROW].ok and rows[PAD_ROW].hard
    assert {n for n, r in rows.items() if r.hard} == GOAL_ROWS


def test_baseline_keys_cover_every_case():
    assert set(P.BODY_BASELINE_HIP_MM_PER_N) == {f"{n} {s}" for n in LEG_NAMES for s in ("walk", "low")}
    assert set(P.BODY_BASELINE_FLOOR_MM_PER_N) == {" ".join(t) for t in mass_report.tripods()}
    assert set(P.BODY_BASELINE_PAD_DEG_PER_NM) == {"stowed", "pick"}
    assert type(P.BODY_BASELINE_TWIST_NM_PER_DEG) is float


def test_fuse_panel_is_its_own_grid_joined_at_its_bolts():
    """Task 8: the fuse panel is a grid of its own on its lap's mid-plane, holding the lap and the plug under the fuse,
    and each of its bolts' rigid spot pairs catches at least _RIGID_MIN_NODES nodes on the panel and on the floor."""
    grid = body_stiffness.grids(body_stiffness.MESH)["fuse_panel"]
    assert grid.origin[2] == pytest.approx(body.bottom_z()[0] - P.FUSE_PANEL_T / 2)
    fx, fy, *_ = P.COMPONENT_POS["fuse"]
    i, j = _cell(grid, fx + 10.0, fy + 1.0)                                    # under the fuse, off the strap's channel
    assert grid.t[i, j] == pytest.approx(P.BODY_FLOOR_TOP_Z - (body.bottom_z()[0] - P.FUSE_PANEL_T))   # lap + plug
    counts = body_stiffness.panel_spot_nodes()
    assert len(counts) == len(fuse_panel.bolt_points())
    assert all(min(c) >= body_stiffness._RIGID_MIN_NODES for c in counts), counts


def test_a_panel_spot_that_catches_no_nodes_is_an_error():
    """The panel's spot pairs are checked spot by spot (a spot that caught nothing would drop silently from its rigid
    body's count): the panel's grid emptied round a bolt raises."""
    gs = body_stiffness.grids(body_stiffness.MESH)
    grid = gs["fuse_panel"]
    nx, ny = grid.t.shape
    xs, ys = grid.origin[0] + grid.h * (np.arange(nx) + 0.5), grid.origin[1] + grid.h * (np.arange(ny) + 0.5)
    x, y = fuse_panel.bolt_points()[0]
    near = np.hypot(xs[:, None] - x, ys[None, :] - y) <= P.M3_HEAD_D / 2 + P.MIN_WALL + 2 * grid.h
    with pytest.raises(ValueError, match="spot on fuse_panel"):
        body_stiffness._build({**gs, "fuse_panel": dataclasses.replace(grid, t=np.where(near, 0.0, grid.t))})


def test_hip_spots_catch_their_nodes():
    """Task 9 (Task 2's deferred note): the hips' spots are checked spot by spot. Each catches at least _RIGID_MIN_NODES
    nodes on today's plates, and a spot whose plate is emptied round it raises instead of dropping out of its hip."""
    counts = body_stiffness.hip_spot_nodes()
    assert set(counts) == set(LEG_NAMES)
    assert all(min(c) >= body_stiffness._RIGID_MIN_NODES for c in counts.values()), counts
    gs = body_stiffness.grids(body_stiffness.MESH)
    grid = gs["body_bottom"]
    nx, ny = grid.t.shape
    xs, ys = grid.origin[0] + grid.h * (np.arange(nx) + 0.5), grid.origin[1] + grid.h * (np.arange(ny) + 0.5)
    g, (x, y, _), r = body_stiffness._hip_spots("LF")[-1]                       # the axle's boss
    near = np.hypot(xs[:, None] - x, ys[None, :] - y) <= r + 2 * grid.h
    with pytest.raises(ValueError, match=rf"hip_LF's spot on body_bottom at \({x:.1f}, {y:.1f}\) joins"):
        body_stiffness._build({**gs, g: dataclasses.replace(grid, t=np.where(near, 0.0, grid.t))})


# --- the window search (Task 9 part (b)): its bookkeeping, on fake plates and a fake judge ---

_FAKE_AREA = {("body_bottom", "bay floor"): 100.0, ("body_bottom", "tab"): 50.0, ("body_bottom", "side boxes"): 30.0,
              ("body_top", "noses"): 80.0, ("body_top", "side boxes"): 20.0, ("body_top", "main box"): 200.0}


class _Window:
    def __init__(self, area):
        self.area = area


class _FakePlate:
    """A plate whose windows are _FAKE_AREA's for the zones its param names (bottom noses and top tab: none)."""
    def __init__(self, plate):
        self.plate = plate

    def _windows(self):
        zones = getattr(P, body_stiffness._ZONE_PARAMS[self.plate])
        return [_Window(_FAKE_AREA[(self.plate, z)]) for z in zones if (self.plate, z) in _FAKE_AREA]


def _fake_search(monkeypatch, gain: float = 4.18):
    """window_search on fake plates (1000 g less 0.01 g per mm^2 of window) and a judge that fails any body with the
    top plate's main box windowed; returns the log, the judge's calls and the search to run."""
    plates = {k: _FakePlate(k) for k in body_stiffness._ZONE_PARAMS}
    calls = []

    def judge():
        calls.append((P.BODY_BOTTOM_WINDOW_ZONES, P.BODY_TOP_WINDOW_ZONES))
        soft = "main box" in P.BODY_TOP_WINDOW_ZONES and _FAKE_AREA[("body_top", "main box")] > 0
        return body_stiffness.WindowTry(30.0, gain, "hip LF walk", 1.2 if soft else 0.5, not soft)

    monkeypatch.setattr(body_stiffness, "_PLATES", plates)
    monkeypatch.setattr(body_stiffness, "_judge", judge)
    monkeypatch.setattr(body_stiffness, "_plates_g",
                        lambda: 1000.0 - 0.01 * sum(w.area for m in plates.values() for w in m._windows()))
    monkeypatch.setattr(P, "BODY_BOTTOM_WINDOW_ZONES", ("sentinel",))
    monkeypatch.setattr(P, "BODY_TOP_WINDOW_ZONES", ("sentinel", "too"))
    log = []
    return log, calls, (lambda: body_stiffness.window_search(log.append))


def test_window_search_tries_each_zone_on_the_kept_ones(monkeypatch):
    """Spec section 4's order, bottom then top in each zone; a zone with no window to add is "nothing to cut" with no
    model run; a zone is kept only if the judge passes it, on top of the zones kept so far; then the all-zones line
    (grams against no windows); the zone params are put back."""
    log, calls, search = _fake_search(monkeypatch)
    out = search()
    assert [(p, z, round(g, 6), k) for p, z, g, k in out] == [
        ("body_bottom", "bay floor", 1.0, True), ("body_bottom", "noses", 0.0, False), ("body_top", "noses", 0.8, True),
        ("body_bottom", "tab", 0.5, True), ("body_top", "tab", 0.0, False), ("body_bottom", "side boxes", 0.3, True),
        ("body_top", "side boxes", 0.2, True), ("body_top", "main box", 2.0, False), ("both", "all zones", 4.8, False)]
    assert len(calls) == 1 + 6 + 1                                            # the start, six tries, every zone
    assert calls[-2] == (("bay floor", "tab", "side boxes"), ("noses", "side boxes", "main box"))
    assert [line for line in log if "nothing to cut" in line] == ["body_bottom noses: nothing to cut",
                                                                  "body_top tab: nothing to cut"]
    assert "twist 30.00 N*m/deg (4.18 x); worst hip LF walk 1.20; dropped" in log[-3]
    assert log[-2].startswith("both plates, every zone: 4.8 g saved")
    assert log[-1] == ("kept: BODY_TOP_WINDOW_ZONES = ('noses', 'side boxes'); "
                       "BODY_BOTTOM_WINDOW_ZONES = ('bay floor', 'tab', 'side boxes')")
    assert P.BODY_BOTTOM_WINDOW_ZONES == ("sentinel",) and P.BODY_TOP_WINDOW_ZONES == ("sentinel", "too")


def test_window_search_keeps_every_zone_when_all_pass(monkeypatch):
    log, _, search = _fake_search(monkeypatch)
    monkeypatch.setitem(_FAKE_AREA, ("body_top", "main box"), 0.0)          # nothing there, so nothing fails
    out = search()
    assert out[-1] == ("both", "all zones", pytest.approx(2.8), True)
    assert log[-1] == ("kept: BODY_TOP_WINDOW_ZONES = ('noses', 'tab', 'side boxes', 'main box'); "
                       "BODY_BOTTOM_WINDOW_ZONES = ('bay floor', 'noses', 'tab', 'side boxes')")


def test_window_search_stops_under_the_twist_goal(monkeypatch):
    """BR27: a start under BODY_TWIST_GAIN_MIN turns lattice families off first, which the search doesn't do."""
    log, calls, search = _fake_search(monkeypatch, gain=2.9)
    with pytest.raises(ValueError, match="BR27"):
        search()
    assert len(calls) == 1 and len(log) == 1
    assert P.BODY_BOTTOM_WINDOW_ZONES == ("sentinel",) and P.BODY_TOP_WINDOW_ZONES == ("sentinel", "too")


def test_cli_runs_the_window_search(monkeypatch, capsys):
    monkeypatch.setattr(body_stiffness, "window_search", lambda log: log("a line") or [])
    assert body_stiffness.main(["--search-windows"]) == 0
    assert capsys.readouterr().out == "a line\n"


# --- one definition of the pass rules (Task 9c; Task 9 (b)'s deferred minor) ---

def _fake_cases(monkeypatch, gain: float, hip_factor: float) -> None:
    """Every case at its baseline but the twist (gain x its baseline) and the first hip case (hip_factor x), with the
    rows' other inputs (peak stress, mass, foot force) faked, so the rows and _judge read no model."""
    tw = gain * P.BODY_BASELINE_TWIST_NM_PER_DEG
    monkeypatch.setattr(body_stiffness, "twist", lambda mesh=None: body_stiffness.Twist(tw, {"behind": .3, "at": .3,
                                                                                             "ahead": .4}))
    hips = [body_stiffness.HipCase(*k.split(), 0.0, 0.0, 1.0, v * (hip_factor if i == 0 else 1.0))
            for i, (k, v) in enumerate(P.BODY_BASELINE_HIP_MM_PER_N.items())]
    monkeypatch.setattr(body_stiffness, "hip_cases", lambda: hips)
    monkeypatch.setattr(body_stiffness, "pad_cases", lambda: [body_stiffness.PadCase(k, 0.1, 0.1, v)
                                                              for k, v in P.BODY_BASELINE_PAD_DEG_PER_NM.items()])
    monkeypatch.setattr(body_stiffness, "floor_cases", lambda: [body_stiffness.FloorCase(tuple(k.split()), 0.1, v)
                                                                for k, v in P.BODY_BASELINE_FLOOR_MM_PER_N.items()])
    monkeypatch.setattr(body_stiffness, "peak_stresses", lambda: {"twist": (1.0, "body_top")})
    monkeypatch.setattr(mass_report, "structure_mass_g", lambda: 400.0)
    monkeypatch.setattr(stiffness, "governing_force", lambda: stiffness.FootForce(100.0, "fake"))


def test_the_searches_judge_by_the_rows_rules(monkeypatch):
    """_judge (what the window and wall searches keep a try by) and the build's rows share one definition of the pass
    rules (body_stiffness.gain_ok and softer): a hair either side of each goal they agree, and a change to a rule
    moves both."""
    g, tol = P.BODY_TWIST_GAIN_MIN, body_stiffness.BASELINE_RTOL
    for gain, hip, ok in ((g * (1 - tol / 2), 1 + tol / 2, True), (g * (1 - 2 * tol), 1.0, False),
                          (g, 1 + 2 * tol, False)):
        _fake_cases(monkeypatch, gain, hip)
        rows = _rows()
        assert body_stiffness._judge().ok is ok
        assert (rows["body stiffness: twist"].ok and rows["body stiffness: hips"].ok) is ok
    _fake_cases(monkeypatch, g, 1.0)
    monkeypatch.setattr(body_stiffness, "gain_ok", lambda gain: False)
    assert not body_stiffness._judge().ok and not _rows()["body stiffness: twist"].ok
    monkeypatch.setattr(body_stiffness, "softer", lambda now, baseline: True)
    rows = _rows()
    assert not any(rows[f"body stiffness: {n}"].ok for n in ("hips", "arm pad", "battery floor"))


# --- the wall search (Task 9c): its bookkeeping, on a fake body ---

_SEGMENTS = (("W1", -12, 25.0, 48, 51, True, True), ("W1", 25.0, 50.2, 48, 51, True, True),
             ("W1", 50.2, 68, 48, 51, True, True), ("W2", 115, 118, -39.5, 39.5, False, True),
             ("W3", -12, -9, -51, 51, False, False), ("W4", -90, -50.2, 56, 59, True, True),
             ("W4", -50.2, -25.0, 56, 59, True, True), ("W5", -50.2, -25.0, 79, 82, True, True),
             ("W6", 25.0, 50.2, 79, 82, True, True), ("W7", 25.0, 28.0, 51, 79, True, True))
_NEVER = [r for r in _SEGMENTS if r[0] in ("W5", "W6", "W7") or (r[1], r[2]) in ((25.0, 50.2), (-50.2, -25.0))]
_CUT = {("W1", -12): (5.0, 1.25), ("W1", 50.2): (2.0, 0.1), ("W2", 115): (3.0, 0.0), ("W3", -12): (6.0, 0.2),
        ("W4", -90): (4.0, 0.1)}       # each segment's cut on the fake body: grams saved, twist lost (x the baseline)


def _fake_body() -> tuple[float, float]:
    """The fake body's grams and twist (x the baseline) as the params are: 1000 g and 3.25 x, each cut segment less its
    _CUT, W3's lattice on 0.5 g and 0.1 x less, BODY_LATTICE_CELL 25 2 g more and 0.05 x more; a cell over 26 can't
    be laid."""
    if P.BODY_LATTICE_CELL > 26:
        raise ValueError(f"BODY_LATTICE_CELL {P.BODY_LATTICE_CELL:g} leaves under BODY_LATTICE_RIM")
    here = {(r[0], r[1]) for r in P.BODY_WALLS}
    grams = 1000.0 - sum(s for k, (s, _) in _CUT.items() if k not in here)
    gain = 3.25 - sum(x for k, (_, x) in _CUT.items() if k not in here)
    if any(r[0] == "W3" and r[6] for r in P.BODY_WALLS):
        grams, gain = grams - 0.5, gain - 0.1
    if P.BODY_LATTICE_CELL == 25:
        grams, gain = grams + 2.0, gain + 0.05
    return grams, gain


def _fake_wall_search(monkeypatch, fail_at: int = 0):
    """wall_search on the fake body, a judge passing a twist of at least BODY_TWIST_GAIN_MIN x (raising at its
    fail_at-th call, if given), and a fake window search; returns the log, the judge's calls (BODY_WALLS as each saw
    it), the cache clears (BODY_WALLS then), the window searches (BODY_WALLS, BODY_SPARE_BOLTS) and the search."""
    log, calls, clears, windows = [], [], [], []

    def judge():
        calls.append(P.BODY_WALLS)
        if len(calls) == fail_at:
            raise RuntimeError("the model broke")
        gain = _fake_body()[1]
        ok = gain >= P.BODY_TWIST_GAIN_MIN
        return body_stiffness.WindowTry(gain * P.BODY_BASELINE_TWIST_NM_PER_DEG, gain, "floor LF LR RM",
                                        0.5 if ok else 0.9, ok)

    def window_search(log_):
        windows.append((P.BODY_WALLS, P.BODY_SPARE_BOLTS))
        log_("the window search")
        return [], {"body_top": ("main box",), "body_bottom": ("bay floor",)}

    monkeypatch.setattr(body_stiffness, "_judge", judge)
    monkeypatch.setattr(body_stiffness, "_structure_g", lambda: _fake_body()[0])
    monkeypatch.setattr(body_stiffness, "_clear_wall_caches", lambda: clears.append(P.BODY_WALLS))
    monkeypatch.setattr(body_stiffness, "_window_search", window_search)
    monkeypatch.setattr(body_walls, "spare_room", lambda: 3 if any(r[:2] == ("W4", -90) for r in P.BODY_WALLS) else 2)
    monkeypatch.setattr(P, "BODY_WALLS", _SEGMENTS)
    monkeypatch.setattr(P, "BODY_LATTICE_CELL", 20.0)
    monkeypatch.setattr(P, "BODY_SPARE_BOLTS", 3)
    monkeypatch.setattr(P, "BODY_TOP_WINDOW_ZONES", ("sentinel",))
    monkeypatch.setattr(P, "BODY_BOTTOM_WINDOW_ZONES", ("sentinel", "too"))
    return log, calls, clears, windows, (lambda: body_stiffness.wall_search(log.append))


def _restored() -> bool:
    return (P.BODY_WALLS == _SEGMENTS and P.BODY_LATTICE_CELL == 20.0 and P.BODY_SPARE_BOLTS == 3
            and P.BODY_TOP_WINDOW_ZONES == ("sentinel",) and P.BODY_BOTTOM_WINDOW_ZONES == ("sentinel", "too"))


def test_wall_search_ranks_then_applies(monkeypatch):
    """Each candidate alone from the start (cell 30 can't be laid: logged, not tried), ranked by grams saved per
    N*m/deg of twist lost (none lost first), then applied in that order, each kept only if the judge passes it on top
    of those kept so far; one that failed alone isn't re-tried and one that adds mass isn't applied. A segment kept cut
    reruns the window search once, on the kept walls, BODY_SPARE_BOLTS following W4's feet. The "kept:" lines give the
    params; the params and caches are put back."""
    log, calls, clears, windows, search = _fake_wall_search(monkeypatch)
    out = search()
    cut = {k: f"cut {r[0]} x {r[1]:g}..{r[2]:g} y {r[3]:g}..{r[4]:g}" for r in _SEGMENTS for k in [(r[0], r[1])]}
    lattice = "lattice on W3 x -12..-9 y -51..51"
    assert [(t.stage, t.candidate, round(t.grams, 6), t.ok) for t in out] == [
        ("alone", "BODY_LATTICE_CELL 25", -2.0, True), ("alone", lattice, 0.5, True),
        ("alone", cut["W1", -12], 5.0, False), ("alone", cut["W1", 50.2], 2.0, True),
        ("alone", cut["W2", 115], 3.0, True), ("alone", cut["W3", -12], 6.0, True), ("alone", cut["W4", -90], 4.0, True),
        ("apply", cut["W2", 115], 3.0, True), ("apply", cut["W4", -90], 4.0, True),
        ("apply", cut["W3", -12], 6.0, False), ("apply", cut["W1", 50.2], 2.0, True), ("apply", lattice, 0.5, False)]
    assert len(calls) == 1 + 7 + 5                                         # the start, seven alone, five applied
    assert "alone: BODY_LATTICE_CELL 30: can't: BODY_LATTICE_CELL 30 leaves under BODY_LATTICE_RIM" in log
    assert (f"rank: {cut['W2', 115]}, BODY_LATTICE_CELL 25, {cut['W4', -90]}, {cut['W3', -12]}, {cut['W1', 50.2]}, "
            f"{lattice}, {cut['W1', -12]}") in log
    assert "apply: BODY_LATTICE_CELL 25: skipped: adds mass" in log
    assert f"apply: {cut['W1', -12]}: skipped: failed alone" in log
    kept = tuple(r for r in _SEGMENTS if (r[0], r[1]) not in (("W2", 115), ("W4", -90), ("W1", 50.2)))
    assert windows == [(kept, 2)]
    assert log[-2] == ("kept: BODY_LATTICE_CELL = 20.0; BODY_SPARE_BOLTS = 2; BODY_TOP_WINDOW_ZONES = ('main box',); "
                       "BODY_BOTTOM_WINDOW_ZONES = ('bay floor',)")
    assert log[-1] == f"kept: BODY_WALLS = {kept!r}"
    assert _restored() and clears[-1] == _SEGMENTS


def test_wall_search_never_cuts_the_side_boxes(monkeypatch):
    """The side boxes stay whole: W5, W6, W7, and W1 and W4 over the side boxes, are never tried, alone or applied;
    with every wall's lattice already on, the lattice candidate has nothing to cut."""
    log, calls, _, _, search = _fake_wall_search(monkeypatch)
    monkeypatch.setattr(P, "BODY_WALLS", tuple(r[:6] + (True,) for r in _SEGMENTS))
    search()
    assert all(r[:6] + (True,) in table for table in calls for r in _NEVER)
    labels = [f"{r[0]} x {r[1]:g}..{r[2]:g}" for r in _NEVER]
    assert not any(label in line for line in log for label in labels)
    assert "alone: lattice on the solid walls: nothing to cut: every wall's lattice is on" in log


def test_wall_search_restores_on_error(monkeypatch):
    log, calls, clears, _, search = _fake_wall_search(monkeypatch, fail_at=5)
    with pytest.raises(RuntimeError, match="the model broke"):
        search()
    assert len(calls) == 5 and _restored() and clears[-1] == _SEGMENTS


def test_cli_runs_the_wall_search(monkeypatch, capsys):
    monkeypatch.setattr(body_stiffness, "wall_search", lambda log: log("a line") or [])
    assert body_stiffness.main(["--search-walls"]) == 0
    assert capsys.readouterr().out == "a line\n"


def _twist_now() -> float:
    gs = body_stiffness.grids()
    return body_stiffness._twist(body_stiffness._build(gs))[0].nm_per_deg


def test_the_body_model_takes_the_body_materials_e_and_nu():
    bm = body_stiffness.model()
    assert (bm.fe.e, bm.fe.nu) == (P.MATERIAL_E[P.BODY_MATERIAL], P.MATERIAL_NU[P.BODY_MATERIAL])
    assert (bm.fe.e, bm.fe.nu) == (P.ASA_E, P.ASA_NU)


def test_switching_the_body_material_moves_the_twist_by_es_ratio(monkeypatch):
    """Linear elastic: the same mesh, E scaled, the twist scales with E at the same nu."""
    monkeypatch.setitem(P.MATERIAL_NU, "ASA", P.PETG_NU)
    monkeypatch.setattr(P, "BODY_MATERIAL", "PETG")
    petg = _twist_now()
    monkeypatch.setattr(P, "BODY_MATERIAL", "ASA")
    asa = _twist_now()
    assert asa / petg == pytest.approx(P.ASA_E / P.PETG_E, rel=1e-6)


def test_the_baselines_are_todays_petg_body_unchanged():
    """b2d4da5's PETG body, measured again 2026-12-05 at the frame's 4 walls and the slicer skin (R68): only the print
    settings and the mass rule moved, never the body's material or geometry."""
    assert P.BODY_BASELINE_TWIST_NM_PER_DEG == pytest.approx(10.10, abs=0.005)
    assert P.BODY_STRUCTURE_BASELINE_G == 361.6
    assert P.BODY_BASELINE_FLOOR_MM_PER_N["LF LR RM"] == 0.001776931337729475


def test_the_peak_stress_row_reads_the_body_materials_strength(monkeypatch):
    monkeypatch.setattr(body_stiffness, "peak_stresses", lambda: {"twist": (29.0, "body_top")})
    monkeypatch.setattr(body_stiffness, "twist", lambda mesh=body_stiffness.MESH: body_stiffness.Twist(
        3.0 * P.BODY_BASELINE_TWIST_NM_PER_DEG, {"behind": .5, "at": .3, "ahead": .2}))
    row = lambda: next(r for r in checks.body_stiffness_checks() if r.name == "body stiffness: peak stress")
    assert row().ok and "ASA_STRENGTH_MPA 30" in row().value
    monkeypatch.setattr(body_stiffness, "peak_stresses", lambda: {"twist": (31.0, "body_top")})
    assert not row().ok
