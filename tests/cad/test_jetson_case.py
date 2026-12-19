"""The Jetson case's cover (the 2026-12-06 jetson-case design): the user's mesh read into the case frame, measured
against cad.params' CASE_* constants, and edited to take magnets; the written 3MF; the refusals when the file is wrong
or absent. The tests that need the mesh skip without it (it is never committed)."""
import math
import shutil
import subprocess
from pathlib import Path

import numpy as np
import pytest
from build123d import Vector
from pytest import approx

from cad import build, jetson_case, magnet_coupon
from cad.part import first_layer_area, overhangs
from cad.parts import PART_COUNTS
from cad import params as P

REPO = Path(__file__).resolve().parents[2]
needs_case = pytest.mark.skipif(not jetson_case.verified(), reason=f"no case 3MF: {jetson_case.FETCH}")
CORNERS = ((1, 1), (1, -1), (-1, 1), (-1, -1))


def _flat(points):
    return [v for p in sorted(points) for v in p]


@needs_case
def test_case_frame_is_centred_and_upright():
    verts, _ = jetson_case.mesh()
    lo, hi = verts.min(axis=0), verts.max(axis=0)
    assert ((lo[0] + hi[0]) / 2, (lo[1] + hi[1]) / 2) == approx((0.0, 0.0), abs=0.01)
    assert (lo[2], hi[2]) == approx((0.0, P.CASE_OUTER[2]), abs=0.02)
    s = jetson_case.mesh_solid()
    x, y = P.CASE_INNER[0] / 2 - 1.0, P.CASE_INNER[1] / 2 - 1.0
    for sx, sy in CORNERS:
        assert not s.is_inside(Vector(sx * x, sy * y, 0.5))             # the rim is open, 1 mm in from each corner
        top = Vector(sx * 40.0, sy * 35.0, P.CASE_OUTER[2] - 0.5)       # over the inside, off the fan window
        assert s.is_inside(top) and not s.is_inside(Vector(top.X, top.Y, 0.5))   # closed at the top, open at the rim


@needs_case
def test_measures_match_params():
    m = jetson_case.measure()
    assert m.outer == approx(P.CASE_OUTER, abs=0.02)
    assert m.inner == approx(P.CASE_INNER, abs=0.1)
    assert m.inner_r == approx(P.CASE_INNER_R, abs=0.1)
    assert m.ceiling == approx(P.CASE_CEILING, abs=0.05)
    assert m.insert_xy == approx(P.CASE_INSERT_XY, abs=0.05)
    assert m.insert_hole == approx(P.CASE_INSERT_HOLE, abs=0.05)
    assert m.port_span == approx(P.CASE_PORT_SPAN, abs=0.2)
    assert m.plan == approx(P.CASE_PLAN, abs=0.05)
    px, py = P.CASE_POCKET_XY
    assert _flat(jetson_case.pocket_centres()) == approx(_flat((sx * px, sy * py) for sx, sy in CORNERS), abs=0.05)


@needs_case
def test_cover_is_one_valid_solid():
    c = jetson_case.cover()
    assert c.is_valid and len(c.solids()) == 1


@needs_case
def test_cover_unchanged_outside_the_edits():
    zones = jetson_case.edit_zones()
    edited, original = jetson_case.cover() - zones, jetson_case.mesh_solid() - zones
    assert (edited - original).volume < P.CLEAR_VOL
    assert (original - edited).volume < P.CLEAR_VOL


@needs_case
def test_pockets_ears_and_filled_holes():
    c = jetson_case.cover()
    d, depth = P.CASE_COVER_POCKET
    r = d / 2 + P.CASE_POCKET_WALL - 0.1
    for x, y in jetson_case.pocket_centres():
        assert not c.is_inside(Vector(x, y, 0.1)) and not c.is_inside(Vector(x, y, depth - 0.1))   # the pocket
        assert c.is_inside(Vector(x, y, depth + 0.3))                                             # its floor
        ring = [Vector(x + r * math.cos(a), y + r * math.sin(a), 1.5)
                for a in (2 * math.pi * k / 16 for k in range(16))]
        assert all(c.is_inside(p) for p in ring), (x, y)                                          # its wall
    ix, iy = P.CASE_INSERT_XY
    for sx, sy in CORNERS:
        assert c.is_inside(Vector(sx * ix, sy * iy, depth + 1.0))                                 # the old hole, filled


@needs_case
def test_write_3mf_round_trip(tmp_path):
    out = jetson_case.write_3mf(tmp_path / "cover.3mf")
    verts, tris = jetson_case.read_3mf(out)
    edges = np.sort(np.concatenate([tris[:, [0, 1]], tris[:, [1, 2]], tris[:, [2, 0]]]), axis=1)
    _, counts = np.unique(edges, axis=0, return_counts=True)
    assert (counts == 2).all()                                                # closed: every edge in two triangles
    t = verts[tris]
    volume = np.einsum("ij,ij->i", t[:, 0], np.cross(t[:, 1], t[:, 2])).sum() / 6
    assert volume == approx(jetson_case.cover().volume, rel=1e-3)             # all of it, wound outward
    lo, hi = verts.min(axis=0), verts.max(axis=0)
    assert tuple(hi - lo) == approx((*P.CASE_PLAN, P.CASE_OUTER[2]), abs=0.05) and lo[2] == approx(0.0, abs=1e-6)
    cx, cy = (lo[:2] + hi[:2]) / 2
    px, py = P.CASE_POCKET_XY
    for sx, sy in CORNERS:                      # the rim at the top: the pockets open upward, their floors below it
        top = max(jetson_case.vertical_hits(verts, tris, cx + sx * px, cy + sy * py))
        assert top == approx(P.CASE_OUTER[2] - P.CASE_COVER_POCKET[1], abs=0.01)


@needs_case
def test_cover_mass_matches_params():
    assert jetson_case.cover_mass_g() == approx(P.CASE_COVER_MASS_G, abs=0.1)


def test_wrong_file_is_refused(tmp_path, monkeypatch):
    other = tmp_path / "Orin_nano_case_main.3MF"
    other.write_bytes(bytes(jetson_case.SIZE))              # the right size, other bytes
    monkeypatch.setattr(jetson_case, "THREE_MF", other)
    monkeypatch.setattr(jetson_case, "OUT_3MF", tmp_path / "out.3mf")
    assert jetson_case.present() and not jetson_case.verified()
    assert jetson_case.main([]) == 2
    assert not (tmp_path / "out.3mf").exists()
    with pytest.raises(ValueError, match="sha256"):
        jetson_case.mesh()


def test_main_without_the_file(tmp_path, monkeypatch, capsys):
    monkeypatch.setattr(jetson_case, "THREE_MF", tmp_path / "absent.3MF")
    assert not jetson_case.present()
    assert jetson_case.main([]) == 1
    assert jetson_case.FETCH in capsys.readouterr().out


def test_case_mesh_never_in_git():
    r = subprocess.run(["git", "check-ignore", "-q", "cad/vendor/orin_case/x.3mf"], cwd=REPO)
    assert r.returncode == 0


def test_cover_goes_with_the_print_steps():
    """The magnet cover is written beside the print STEPs (cad/out/step), named like them (<part>_x<count>), and git
    ignores it there too: it is made from the user's case, which is never committed."""
    assert jetson_case.OUT_3MF == build.OUT_DIR / "step" / jetson_case.OUT_NAME
    assert jetson_case.OUT_NAME == "jetson_case_cover_x1.3mf"
    rel = jetson_case.OUT_3MF.resolve().relative_to(REPO).as_posix()
    assert subprocess.run(["git", "check-ignore", "-q", rel], cwd=REPO).returncode == 0


@pytest.mark.skipif(shutil.which("git") is None, reason="git isn't available")
def test_case_files_untracked():
    """Nothing under cad/vendor/orin_case/ is tracked, nor the magnet cover in cad/out/step: not the user's case, not
    the cover made from it."""
    rel = jetson_case.OUT_3MF.resolve().relative_to(REPO).as_posix()
    r = subprocess.run(["git", "ls-files", "cad/vendor/orin_case", rel], cwd=REPO, capture_output=True, text=True)
    assert r.returncode == 0 and r.stdout == ""


# --- the magnet coupons ---

@pytest.mark.parametrize("make, pocket, thick", [
    (magnet_coupon.deck_coupon, P.CASE_DECK_POCKET, P.DECK_T),
    (magnet_coupon.cover_coupon, P.CASE_COVER_POCKET, P.CASE_COVER_POCKET[1] + 1.0)])
def test_coupons_match_the_joint(make, pocket, thick):
    part = make()
    d, depth = pocket
    s = part.solid
    assert len(s.solids()) == 1 and s.is_valid
    bb = s.bounding_box()
    assert (bb.size.X, bb.size.Y, bb.size.Z) == approx((16.0, 16.0, thick), abs=0.01)
    assert (part.material, part.print_class) == ("ASA", "frame") and part.name not in PART_COUNTS
    assert first_layer_area(part) >= P.PRINT_FIRST_LAYER_MIN and overhangs(part) == []
    c, top = bb.center(), bb.max.Z
    assert not s.is_inside(Vector(c.X, c.Y, top - 0.5))                      # open under the top
    assert s.is_inside(Vector(c.X, c.Y, top - depth - 0.5))                  # closed below its depth
    assert s.is_inside(Vector(c.X + d / 2 + 0.5, c.Y, top - 0.5))            # solid outside its rim


def test_coupon_steps_are_written(tmp_path):
    paths = magnet_coupon.write_steps(tmp_path)
    assert sorted(p.name for p in paths) == ["magnet_cover_coupon.step", "magnet_deck_coupon.step"]
    assert all(p.stat().st_size > 0 for p in paths)
