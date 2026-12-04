"""Task 2 of the closed-box body: the body's shell model (cad.body_stiffness), read from today's CAD, and its load
cases."""
import dataclasses
import time

import numpy as np
import pytest
from build123d import Plane, Vector

from cad import arm, body, body_stiffness, body_walls, checks, mass_report
from cad import params as P
from cad.parts import body_bottom, fuse_panel
from hexapod.config import LEG_NAMES


def _cell(grid, x: float, y: float) -> tuple[int, int]:
    """The plate grid's cell holding the plan point (x, y)."""
    return int((x - grid.origin[0]) // grid.h), int((y - grid.origin[1]) // grid.h)


def test_wall_lines_are_the_walls():
    """One line per body_walls.walls() entry, on its centre line end to end, held by the top plate's solid; each sampled
    WALL_SAMPLE_PAST past its faces (Ruling 13), each named once."""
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
    assert grid.t[_cell(grid, -60.0, 20.0)] == pytest.approx(P.BODY_BOTTOM_THIN)    # the thinned bay floor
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
    at the plate's full thickness: a stiffer body the model must rank the same at every mesh (Ruling 35: a change both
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
    assert not any(r.hard for r in rows.values())


def _at_baseline(first_factor: float = 1.0) -> list:
    """The hip cases exactly at their baselines (the first one scaled), whatever the body is now."""
    return [c._replace(mm_per_n=P.BODY_BASELINE_HIP_MM_PER_N[f"{c.leg} {c.stance}"] * (first_factor if i == 0 else 1.0))
            for i, c in enumerate(body_stiffness.hip_cases())]


def test_the_rows_read_the_body_against_its_baseline():
    """Every row prints; the body's own numbers move as its geometry does, so they aren't asserted here."""
    rows = _rows()
    for name in ("twist", "hips", "arm pad", "arm pad stowed", "battery floor", "peak stress"):
        assert rows[f"body stiffness: {name}"].value
    assert "x the baseline" in rows["body stiffness: twist"].value and "of its baseline" in rows[
        "body stiffness: hips"].value
    assert rows["body: structure mass"].value
    assert not any(r.hard for r in rows.values())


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


def test_recomputation_noise_is_not_softer(monkeypatch):
    noisy = [c._replace(mm_per_n=c.mm_per_n * (1 + body_stiffness.BASELINE_RTOL / 10)) for c in _at_baseline()]
    monkeypatch.setattr(body_stiffness, "hip_cases", lambda: noisy)
    assert _rows()["body stiffness: hips"].ok


def test_the_pad_rows(monkeypatch):
    rows = _rows()
    assert rows["body stiffness: arm pad stowed"].hard is False and "Ruling 14" in rows[
        "body stiffness: arm pad stowed"].value
    soft = [c._replace(deg_per_nm=P.BODY_BASELINE_PAD_DEG_PER_NM[c.pose] * (1.5 if c.pose == "stowed" else 1.0))
            for c in body_stiffness.pad_cases()]
    monkeypatch.setattr(body_stiffness, "pad_cases", lambda: soft)
    rows = _rows()
    assert rows["body stiffness: arm pad"].ok and not rows["body stiffness: arm pad stowed"].ok
    monkeypatch.setattr(body_stiffness, "pad_cases", lambda: [])
    rows = _rows()
    for name in ("arm pad", "arm pad stowed"):
        assert rows[f"body stiffness: {name}"].ok and rows[f"body stiffness: {name}"].value.startswith("skipped")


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
    with pytest.raises(ValueError, match="hip_LF's spot on body_bottom"):
        body_stiffness._build({**gs, g: dataclasses.replace(grid, t=np.where(near, 0.0, grid.t))})
