"""Task 2 of the closed-box body: the body's shell model (cad.body_stiffness), read from today's CAD, and its load
cases."""
import dataclasses
import time

import numpy as np
import pytest
from build123d import Plane

from cad import body, body_stiffness
from cad import params as P
from cad.parts import body_bottom
from hexapod.config import LEG_NAMES


def _cell(grid, x: float, y: float) -> tuple[int, int]:
    """The plate grid's cell holding the plan point (x, y)."""
    return int((x - grid.origin[0]) // grid.h), int((y - grid.origin[1]) // grid.h)


def test_wall_lines_today_are_the_spacer_walls():
    lines = body.wall_lines()
    assert [line.label for line in lines] == [f"body_spacer_{i}" for i in range(len(P.BODY_SPACERS))]


def test_plate_grids_read_the_cad():
    """The bottom plate's grid: its material area is the plate's top face's within 5 %, a lightening window's centre
    is empty, and round each hip axis it reads the yaw stack's 7 mm holder arm (the axis's own cell lies in the
    axle's hole, so the 3 x 3 cells on it are judged by their median)."""
    grid = body_stiffness.grids(body_stiffness.MESH)["body_bottom"]
    z_top = body.bottom_z()[1]
    top_face = sum(f.area for f in body_bottom.build().solid.faces()
                   if abs(f.center().Z - z_top) < 1e-6 and f.normal_at().Z > 0.99)
    assert (grid.t > 0).sum() * body_stiffness.MESH ** 2 == pytest.approx(top_face, rel=0.05)
    windows = body_bottom._windows()
    if windows:
        c = windows[0].center()
        assert grid.t[_cell(grid, c.X, c.Y)] == 0
    for n in LEG_NAMES:
        p = body.hip_location(n).position
        i, j = _cell(grid, p.X, p.Y)
        assert np.median(grid.t[i - 1:i + 2, j - 1:j + 2]) == pytest.approx(7, abs=0.5), n


def test_cases_are_finite_and_positive():
    tw = body_stiffness.twist()
    assert tw.nm_per_deg > 0 and sum(tw.shares.values()) == pytest.approx(1.0, abs=0.02)
    assert len(body_stiffness.hip_cases()) == 12 and all(c.mm_per_n > 0 for c in body_stiffness.hip_cases())
    assert len(body_stiffness.floor_cases()) == 2


def _windows_filled(grid):
    """The bottom plate's grid with the cells whose centres lie in its lightening windows at the plate's nominal
    thickness: a stiffer body the model must rank the same at every mesh."""
    nx, ny = grid.t.shape
    xs, ys = grid.origin[0] + grid.h * (np.arange(nx) + 0.5), grid.origin[1] + grid.h * (np.arange(ny) + 0.5)
    segments = np.concatenate([body_stiffness._segments(w.wrapped, Plane.XY.offset(w.center().Z))
                               for w in body_bottom._windows()])
    z0, z1 = body.bottom_z()
    return dataclasses.replace(grid, t=np.where(body_stiffness._inside(segments, xs, ys), z1 - z0, grid.t))


def _ratios(mesh: float) -> tuple[float, float, float]:
    """At the mesh: the twist's N*m/deg, and the windows-filled body's over today's for the twist and LF walk hip."""
    today = body_stiffness.grids(mesh)
    out = []
    for gs in (today, {**today, "body_bottom": _windows_filled(today["body_bottom"])}):
        bm = body_stiffness._build(gs)
        hip = next(c.mm_per_n for c, _ in body_stiffness._hip_runs(bm) if (c.leg, c.stance) == ("LF", "walk"))
        out.append((body_stiffness._twist(bm)[0].nm_per_deg, hip))
        del bm
    (twist, hip), (twist_filled, hip_filled) = out
    return twist, twist_filled / twist, hip_filled / hip


def test_twist_converges_with_the_mesh():                # Review Focus 4
    """The model ranks bodies the same at MESH and 0.75 MESH: a change's ratio (here the bottom plate's windows
    filled) agrees within 5 % for the twist and the LF walk hip. The absolute twist agrees within 15 %: the grids'
    alignment with the CAD moves it more than the mesh does (the module's docstring)."""
    coarse, fine = _ratios(body_stiffness.MESH), _ratios(0.75 * body_stiffness.MESH)
    assert coarse[1] == pytest.approx(fine[1], rel=0.05)
    assert coarse[2] == pytest.approx(fine[2], rel=0.05)
    assert coarse[0] == pytest.approx(fine[0], rel=0.15)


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
