"""The wrist camera as a part (spec C1 of the 2026-12-03 wrist-camera design): the Orbbec Gemini 336 from its STEP."""
import struct

import pytest
from build123d import Box, Location
from pytest import approx

from cad import params as P
from cad import wrist_camera

needs_camera_step = pytest.mark.skipif(not wrist_camera.verified(), reason=wrist_camera.FETCH)
needs_camera = pytest.mark.skipif(bool(wrist_camera.missing()), reason=wrist_camera.missing())


def test_vendor_entry():
    v = P.VENDOR["gemini_336"]
    assert v.mass_g == 99.0 and v.file == "" and v.size == (90.0, 25.0, 30.7)


def test_write_assets_refuses_another_file(tmp_path, monkeypatch):
    other = tmp_path / "other.step"
    other.write_bytes(b"0123456789")
    monkeypatch.setattr(wrist_camera, "STEP_PATH", other)
    with pytest.raises(ValueError, match="sha256"):
        wrist_camera.write_assets(tmp_path)


def test_skip_reason_names_the_command(monkeypatch, tmp_path):
    monkeypatch.setattr(wrist_camera, "STEP_PATH", tmp_path / "gemini_336.step")
    out = wrist_camera.missing()
    assert wrist_camera.FETCH in out and "cad/vendor/gemini_336.step" in out


def _flat(points):
    return [v for p in points for v in p]


def _size(solids):
    lo = [min(getattr(s.bounding_box().min, a) for s in solids) for a in "XYZ"]
    hi = [max(getattr(s.bounding_box().max, a) for s in solids) for a in "XYZ"]
    return tuple(h - l for h, l in zip(hi, lo)), hi


@needs_camera_step
def test_kept_solids_are_the_housing():
    size, _ = _size(wrist_camera.camera_solids())
    assert size == approx(P.CAMERA_HOUSING, abs=0.05), "P.CAMERA_HOUSING is not the kept solids' bounding box"
    assert size == approx((89.5, 25.0, 30.7), abs=0.2), "P.CAMERA_HOUSING is not Orbbec's 89.5 x 25 x 30.7"


@needs_camera_step
def test_features_are_params():
    lens = wrist_camera.lens_centres()
    assert _flat(lens) == approx(_flat((P.CAMERA_RGB_LENS, *P.CAMERA_DEPTH_LENSES)), abs=0.05), "P.CAMERA_RGB_LENS / _DEPTH_LENSES"
    assert lens[0][0] == approx(11.0, abs=1.5), "P.CAMERA_RGB_LENS x"
    assert lens[1][0] == approx(-25.0, abs=1.5) and lens[2][0] == approx(25.0, abs=1.5), "P.CAMERA_DEPTH_LENSES x"
    assert all(c[1] == approx(0.0, abs=0.5) for c in lens), "a lens centre's y"
    holes = wrist_camera.back_holes()
    assert _flat(holes) == approx(_flat(P.CAMERA_BACK_HOLES), abs=0.05), "P.CAMERA_BACK_HOLES"
    assert abs(holes[1][0] - holes[0][0]) == approx(45.0, abs=0.2), "P.CAMERA_BACK_HOLES spacing"
    port = wrist_camera.usb_port()
    assert port == approx(P.CAMERA_USB_PORT, abs=0.05), "P.CAMERA_USB_PORT"
    assert port[1] == approx(0.0, abs=0.5), "P.CAMERA_USB_PORT y"
    solids = wrist_camera.camera_solids()
    xmax = max(s.bounding_box().max.X for s in solids)
    assert port[0] > xmax - P.CAMERA_HOUSING[0] / 4, "P.CAMERA_USB_PORT is not in the housing's +x quarter"
    b = wrist_camera.receptacle().bounding_box()          # exactly one solid is 5 x 10 x 3 (+-0.3)
    assert (b.max.X - b.min.X, b.max.Y - b.min.Y, b.max.Z - b.min.Z) == approx((5.0, 10.0, 3.0), abs=0.3)
    # the way in is open: the shell (the largest solid; the STEP's dust cap, solid 9, is left out) doesn't meet the
    # 9.0 x 2.6 opening swept from the port to 1 mm past the +x end
    shell = max(solids, key=lambda s: s.volume)
    box = Box(xmax + 1.0 - port[0], 9.0, 2.6, align=None).moved(Location((port[0], port[1] - 4.5, port[2] - 1.3)))
    hit = shell & box
    assert (0.0 if hit is None else hit.volume) < 0.01, "P.CAMERA_USB_PORT: the way in is blocked by the shell"


@needs_camera_step
def test_write_assets_writes_the_camera(tmp_path):
    (path,) = wrist_camera.write_assets(tmp_path)
    assert path.name == "gemini_336.stl"
    data = path.read_bytes()
    n = struct.unpack("<I", data[80:84])[0]
    assert len(data) == 84 + 50 * n
    pts = [struct.unpack_from("<9f", data, 84 + 50 * i + 12) for i in range(n)]
    for axis, want in enumerate(P.CAMERA_HOUSING):
        vals = [p[3 * k + axis] for p in pts for k in range(3)]
        assert max(vals) - min(vals) == approx(want / 1000, abs=1e-4)
