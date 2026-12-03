"""The Fin-Ray gripper's 3MF reader (stdlib only) and the STLs it writes."""
import shutil
import struct
import subprocess
import sys
from pathlib import Path

import pytest
from pytest import approx

from cad import finray, so101

REPO = Path(__file__).resolve().parents[2]
needs_finray = pytest.mark.skipif(not finray.verified(), reason=f"no Fin-Ray 3MF: {finray.FETCH}")
STOCK_FIXED = so101.ASSETS_DIR / "wrist_roll_follower_so101_v1.stl"
STOCK_MOVING = so101.ASSETS_DIR / "moving_jaw_so101_v1.stl"


def _read_stl(path):
    data = path.read_bytes()
    n = struct.unpack_from("<I", data, 80)[0]
    tris = []
    for i in range(n):
        f = struct.unpack_from("<12f", data, 84 + 50 * i)
        tris.append(tuple(tuple(f[3 + 3 * k:6 + 3 * k]) for k in range(3)))
    return tris


def _extent(tris_mm):
    pts = [p for t in tris_mm for p in t]
    return tuple((min(p[a] for p in pts), max(p[a] for p in pts)) for a in range(3))


def _stock_mm(path):
    return _extent([tuple(tuple(c * 1000 for c in p) for p in t) for t in _read_stl(path)])


def test_finray_is_stdlib_only():
    code = ("import cad.finray, sys; "
            "bad = [m for m in ('numpy', 'build123d', 'OCP') if m in sys.modules]; assert not bad, bad")
    r = subprocess.run([sys.executable, "-c", code], cwd=REPO, capture_output=True, text=True)
    assert r.returncode == 0, r.stderr


def test_skip_reason_names_the_command():
    assert "python -m cad.finray" in finray.FETCH
    assert "cad/vendor/finray" in finray.FETCH


@needs_finray
def test_source_offsets():
    assert finray.source_offset("finray_fixed_jaw") == approx((-2.6, 1.78179, 24.64985), abs=1e-4)
    assert finray.source_offset("finray_moving_jaw") == approx((0.0, -10.0, 0.0), abs=1e-4)


@needs_finray
@pytest.mark.skipif(not (STOCK_FIXED.is_file() and STOCK_MOVING.is_file()), reason="stock SO-101 meshes missing")
def test_jaws_sit_on_the_stock_meshes():
    fx = _extent(finray.triangles("finray_fixed_jaw"))
    sx = _stock_mm(STOCK_FIXED)
    for a in (0, 1):
        assert fx[a] == approx(sx[a], abs=0.1)
    assert fx[2][0] == approx(sx[2][0], abs=0.1)
    assert fx[2][1] == approx(49.35, abs=0.1)
    mx = _extent(finray.triangles("finray_moving_jaw"))
    sm = _stock_mm(STOCK_MOVING)
    assert mx[0][1] == approx(sm[0][1], abs=0.1)
    # the stock jaw has a feature on -x, past -10, that the Fin-Ray jaw leaves out
    assert mx[0][0] == approx(-10.0, abs=0.1)
    assert mx[2] == approx(sm[2], abs=0.1)
    assert mx[1][1] == approx(sm[1][1], abs=0.1)
    assert mx[1][0] == approx(-30.0, abs=0.1)


def _volume(tris):
    v = 0.0
    for a, b, c in tris:
        v += (a[0] * (b[1] * c[2] - b[2] * c[1]) - a[1] * (b[0] * c[2] - b[2] * c[0])
              + a[2] * (b[0] * c[1] - b[1] * c[0])) / 6
    return v


@needs_finray
def test_plate():
    tris = finray.triangles("finray_blade")
    ext = _extent(tris)
    assert tuple(hi - lo for lo, hi in ext) == approx((28.3, 10.0, 68.0), abs=0.1)
    assert _volume(tris) == approx(6540, abs=10)
    ref = finray._object_mesh("3D/Objects/object_3.model", "5")
    for path, oid in (("3D/Objects/object_3.model", "6"), ("3D/Objects/object_4.model", "8"),
                      ("3D/Objects/object_4.model", "9")):
        assert finray._object_mesh(path, oid) == ref


@needs_finray
@pytest.mark.parametrize("mesh", sorted(finray.MESHES))
def test_write_stl_round_trip(mesh, tmp_path):
    out = finray.write_stl(mesh, tmp_path / f"{mesh}.stl")
    got = _read_stl(out)
    want = finray.triangles(mesh)
    assert len(got) == len(want)
    for g, w in zip(got, want):
        for gp, wp in zip(g, w):
            assert tuple(c * 1000 for c in gp) == approx(wp, abs=1e-4)


def test_write_assets_refuses_another_file(tmp_path, monkeypatch):
    fake = tmp_path / "other.3mf"
    if finray.present():
        data = bytearray(finray.THREE_MF.read_bytes())
        data[-1] ^= 1
        fake.write_bytes(bytes(data))
    else:
        fake.write_bytes(b"not the gripper")
    monkeypatch.setattr(finray, "THREE_MF", fake)
    monkeypatch.setattr(so101, "ASSETS_DIR", tmp_path / "assets")
    with pytest.raises(ValueError, match="sha256"):
        finray.write_assets()
    assert not (tmp_path / "assets").exists()
