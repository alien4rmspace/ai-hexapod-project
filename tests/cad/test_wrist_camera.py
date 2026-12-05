"""The wrist camera (the 2026-12-03 wrist-camera design): the Orbbec Gemini 336 from its STEP (spec C1), and its rays,
views and clearances (spec C3, C5)."""
import dataclasses
import math
import struct

import numpy as np
import pytest
from build123d import Box, Location
from pytest import approx

from cad import params as P
from cad import so101, wrist_camera
from hexapod import arm as shared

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


# --- rays, views and clearances (spec C3, C5) ---

EMPTY = np.zeros((0, 3, 3))


def _crossings(start, end, tris):
    """Whether any triangle crosses the segment strictly inside it: Moller-Trumbore, one segment, no culling."""
    d = end - start
    e1, e2 = tris[:, 1] - tris[:, 0], tris[:, 2] - tris[:, 0]
    h = np.cross(d, e2)
    a = (e1 * h).sum(1)
    with np.errstate(all="ignore"):
        f = 1.0 / a
        s = start - tris[:, 0]
        u = f * (s * h).sum(1)
        qv = np.cross(s, e1)
        v = f * (qv @ d)
        t = f * (e2 * qv).sum(1)
        return bool(((np.abs(a) > 1e-12) & (u >= 0) & (v >= 0) & (u + v <= 1) & (t > 1e-9) & (t < 1 - 1e-9)).any())


def test_segments_hit_a_triangle():
    tri = np.array([[(0.0, 0.0, 0.0), (10.0, 0.0, 0.0), (0.0, 10.0, 0.0)]])
    starts = np.array([(1.0, 1.0, -1.0), (1.0, 1.0, 1.0), (6.0, 6.0, -1.0), (1.0, 1.0, -1.0)])
    ends = np.array([(1.0, 1.0, 1.0), (1.0, 1.0, 2.0), (6.0, 6.0, 1.0), (1.0, 1.0, 0.0)])
    assert wrist_camera.segments_hit(starts, ends, tri).tolist() == [True, False, False, False]


def test_segments_hit_matches_brute_force():
    rng = np.random.default_rng(0)
    tris = rng.uniform(0.0, 100.0, (300, 3, 3))
    seg = rng.uniform(0.0, 100.0, (500, 2, 3))
    got = wrist_camera.segments_hit(seg[:, 0], seg[:, 1], tris)
    want = [_crossings(a, b, tris) for a, b in seg]
    assert got.tolist() == want
    assert 0 < sum(want) < len(want)


def test_camera_rotation():
    r = wrist_camera.camera_rotation(1, 1, 0.0)
    assert r[:, 0] == approx((1, 0, 0)) and r[:, 1] == approx((0, -1, 0)) and r[:, 2] == approx((0, 0, -1))
    turned = wrist_camera.camera_rotation(-1, -1, 20.0)
    t = math.radians(20.0)
    assert turned[:, 2] == approx((0.0, math.sin(t), -math.cos(t)))
    assert np.linalg.det(r) == approx(1.0) and np.linalg.det(turned) == approx(1.0)


def test_in_view():
    fov = (86.0, 55.0)
    t = lambda deg: math.tan(math.radians(deg))
    inside = np.array([(t(42), 0.0, 1.0), (0.0, t(27), 1.0)])
    outside = np.array([(t(44), 0.0, 1.0), (0.0, t(28), 1.0), (0.0, 0.0, -1.0)])
    assert wrist_camera.in_view(inside, fov).tolist() == [True, True]
    assert wrist_camera.in_view(outside, fov).tolist() == [False, False, False]


def _tri_at(r: float, azimuth_deg: float, leg: str, z: float = 0.0) -> np.ndarray:
    """A 1 mm triangle about the roll axis (the gripper frame's z), in the plane through the axis at that azimuth: a
    corner at radius r and height z, its legs 1 mm up and 1 mm along the radius, "out" or "in". The tests' wrist points
    out and the other one in, away from each other, so r is each one's radius nearest the other at the same azimuth.
    (A leg in the x-y plane always brings the other one nearer to the wrist at some roll: in toward the axis is the
    least, 0.44 mm at the (-90, 90) range's ends, where along the circle would be 0.89 mm.)"""
    a = math.radians(azimuth_deg)
    radial = np.array((math.cos(a), math.sin(a), 0.0))
    p = r * radial + (0.0, 0.0, z)
    return np.array([[p, p + {"out": radial, "in": -radial}[leg], p + (0.0, 0.0, 1.0)]])


def _roll_range(monkeypatch, lo_deg: float, hi_deg: float) -> None:
    """hexapod.arm.joint_limits with the wrist_roll row set to (lo_deg, hi_deg)."""
    real = shared.joint_limits

    def limits():
        lim = real().copy()
        lim[shared.ARM_JOINTS.index("wrist_roll")] = np.radians((lo_deg, hi_deg))
        return lim
    monkeypatch.setattr(shared, "joint_limits", limits)


def test_roll_clearance_is_radial(monkeypatch):
    wrist = _tri_at(40.0, 0.0, "out")
    monkeypatch.setattr(wrist_camera, "wrist_tris", lambda: wrist)
    _roll_range(monkeypatch, -180.0, 180.0)
    got = wrist_camera.wrist_roll_clearance_mm(_tri_at(20.0, 180.0, "in"))
    assert got == approx(20.0, abs=2 * wrist_camera.SAMPLE)


def test_roll_clearance_uses_the_joint_range(monkeypatch):
    wrist = _tri_at(40.0, 0.0, "out")
    monkeypatch.setattr(wrist_camera, "wrist_tris", lambda: wrist)
    _roll_range(monkeypatch, -90.0, 90.0)
    got = wrist_camera.wrist_roll_clearance_mm(_tri_at(20.0, 180.0, "in"))
    assert got == approx(math.hypot(40.0, 20.0), abs=2 * wrist_camera.SAMPLE)


def _sampled(tris: np.ndarray, step: float) -> np.ndarray:
    """Points on each triangle no more than step apart along its edges (its barycentric grid)."""
    out = []
    for a, b, c in tris:
        n = math.ceil(max(np.linalg.norm(b - a), np.linalg.norm(c - b), np.linalg.norm(a - c)) / step)
        out += [a + (b - a) * i / n + (c - a) * j / n for i in range(n + 1) for j in range(n + 1 - i)]
    return np.array(out)


def test_roll_clearance_matches_brute_force(monkeypatch):
    wrist, mine = _tri_at(40.0, 0.0, "out"), _tri_at(40.0, -60.0, "in")
    monkeypatch.setattr(wrist_camera, "wrist_tris", lambda: wrist)
    _roll_range(monkeypatch, 0.0, 90.0)
    got = wrist_camera.wrist_roll_clearance_mm(mine)
    pw, pm = _sampled(wrist, wrist_camera.SAMPLE), _sampled(mine, wrist_camera.SAMPLE)
    q = np.zeros(len(shared.ARM_JOINTS))
    at_zero = shared.link_transforms(q)["gripper"]
    best = math.inf
    for deg in range(0, 91):                      # the wrist at roll deg, in the gripper frame (mm)
        q[shared.ARM_JOINTS.index("wrist_roll")] = math.radians(deg)
        rel = np.linalg.inv(shared.link_transforms(q)["gripper"]) @ at_zero
        moved = pw @ rel[:3, :3].T + rel[:3, 3] * 1000.0
        best = min(best, float(np.linalg.norm(moved[:, None] - pm[None], axis=2).min()))
    assert got == approx(best, abs=2 * wrist_camera.SAMPLE + 0.5)


def test_gripper_degrees_include_the_ends(monkeypatch):
    lo, hi = math.radians(-16.5), math.radians(100.4)
    links = tuple(dataclasses.replace(l, range_rad=(lo, hi)) if l.joint == "gripper" else l for l in so101.links())
    monkeypatch.setattr(so101, "links", lambda: links)
    assert list(wrist_camera.gripper_degrees()) == approx([-16.5, *range(-16, 101), 100.4])


def _down_pose(height: float = 200.0) -> "wrist_camera.CameraPose":
    """Side 1, port 1, tilt 0, looking straight down (-z), the RGB lens `height` mm above the tool point."""
    rot = wrist_camera.camera_rotation(1, 1, 0.0)
    tool = np.array(so101.site("gripperframe")[1]) * 1000.0
    pos = tool + (0.0, 0.0, height) - rot @ np.array(P.CAMERA_RGB_LENS)
    return wrist_camera.CameraPose(1, 1, 0.0, tuple(float(v) for v in pos), (0.0, 1.0, 0.0, 0.0))


def _wall(pose, below: float = 50.0, size: float = 400.0) -> np.ndarray:
    """A square (two triangles) `size` mm a side, level, `below` mm under the lenses, centred under the RGB lens."""
    c = wrist_camera.lens_points(pose)[0] - (0.0, 0.0, below)
    h = size / 2
    a, b, d, e = (c + (sx * h, sy * h, 0.0) for sx, sy in ((-1, -1), (1, -1), (1, 1), (-1, 1)))
    return np.array([[a, b, d], [a, d, e]])


def _parts(monkeypatch, jaw_a=EMPTY, palm=EMPTY) -> None:
    monkeypatch.setattr(wrist_camera, "finger_tris", lambda deg: {"jaw_a": jaw_a, "jaw_b": EMPTY})
    monkeypatch.setattr(wrist_camera, "gripper_tris", lambda: palm)


def test_grasp_view_with_no_fingers(monkeypatch):
    _parts(monkeypatch)
    view = wrist_camera.grasp_view(_down_pose())
    assert view.ok, view
    assert view.grip_block == 0 and view.palm_block == 0


def test_grasp_view_counts_a_wall(monkeypatch):
    pose = _down_pose()
    _parts(monkeypatch, jaw_a=_wall(pose))
    view = wrist_camera.grasp_view(pose)
    assert view.gap_blocked > 0 and view.item_blocked > 0, view
    assert view.grip_block == 1.0 and not view.ok


def test_grasp_view_counts_the_palm(monkeypatch):
    pose = _down_pose()
    _parts(monkeypatch, palm=_wall(pose))
    view = wrist_camera.grasp_view(pose)
    assert view.gap_blocked == 0 and view.item_blocked == 0, view
    assert view.palm_block == 1.0 and view.grip_block == 1.0 and not view.ok
