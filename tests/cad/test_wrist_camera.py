"""The wrist camera (the 2026-12-03 wrist-camera design): the Orbbec Gemini 336 from its STEP (spec C1), and its rays,
views and clearances (spec C3, C5)."""
import dataclasses
import math
import re
import struct

import numpy as np
import pytest
from build123d import Box, Location
from pytest import approx

from cad import params as P
from cad import so101, wrist_camera
from cad.mesh_geom import _point_tri, mesh_distance
from hexapod import arm as shared

needs_camera_step = pytest.mark.skipif(not wrist_camera.verified(), reason=wrist_camera.FETCH)
needs_camera = pytest.mark.skipif(bool(wrist_camera.missing()), reason=wrist_camera.missing())
needs_camera_stl = pytest.mark.skipif(not (so101.ASSETS_DIR / "gemini_336.stl").is_file(), reason=wrist_camera.FETCH)
needs_meshes = pytest.mark.skipif(not so101.assets_present(), reason=so101.assets_missing())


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


def test_missing_names_each_fetch_once(monkeypatch, tmp_path):
    """Final review M8: with the STEP and every camera STL gone, the text names the camera's fetch once, not once for
    the STEP, once for the gripper links' meshes and once for the camera's STLs."""
    monkeypatch.setattr(wrist_camera, "STEP_PATH", tmp_path / "gemini_336.step")
    monkeypatch.setattr(so101, "ASSETS_DIR", tmp_path)
    out = wrist_camera.missing()
    assert out.count(wrist_camera.FETCH) == 1, out
    assert so101.FETCH in out and "the wrist camera's STLs" not in out, out
    assert so101.assets_missing(camera=False).count(wrist_camera.FETCH) == 0
    assert wrist_camera.FETCH in so101.assets_missing()


@needs_meshes
def test_stale_gripper_stl_is_found(monkeypatch, tmp_path):
    """Final review M4: the camera's clearances read the generated palm and jaw STLs, so a stale one is a hard row. The
    real ones are current; with the palm's replaced by jaw A's, the row fails naming the palm and the fetch."""
    from cad import checks
    assert wrist_camera.stale_gripper_stls() == []
    for name in so101.TWIN_MESHES:
        (tmp_path / f"{name}.stl").write_bytes((so101.ASSETS_DIR / f"{name}.stl").read_bytes())
    (tmp_path / "gripper_palm.stl").write_bytes((so101.ASSETS_DIR / "gripper_jaw_a.stl").read_bytes())
    monkeypatch.setattr(so101, "ASSETS_DIR", tmp_path)
    stale = wrist_camera.stale_gripper_stls()
    assert len(stale) == 1 and "gripper_palm.stl" in stale[0] and so101.TWIN_FETCH in stale[0], stale
    row = checks._camera_stl_row()
    assert row.hard and not row.ok and "gripper_palm.stl" in row.value
    (tmp_path / "gripper_jaw_b.stl").unlink()
    assert any("gripper_jaw_b.stl is missing" in m for m in wrist_camera.stale_gripper_stls())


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
    assert abs(holes[1][0] - holes[0][0]) == approx(45.0, abs=0.2), "Orbbec's STEP: its back holes 45 mm apart"
    mid = (holes[0][0] + holes[1][0]) / 2
    want = [(mid + side * P.CAMERA_HOLE_SPACING / 2, y, z) for side, (_, y, z) in zip((-1, 1), holes)]
    assert _flat(P.CAMERA_BACK_HOLES) == approx(_flat(want), abs=0.05), \
        "P.CAMERA_BACK_HOLES: the STEP's holes' y and z, CAMERA_HOLE_SPACING apart about their middle"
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
    """gemini_336.stl, the housing's size in metres; then the bracket's STL (tests/cad/test_wrist_cam_bracket.py)."""
    path, bracket = wrist_camera.write_assets(tmp_path)
    assert (path.name, bracket.name) == ("gemini_336.stl", "wrist_cam_bracket.stl") and bracket.is_file()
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
    exact = 20.0                                  # turned half a turn, the corners at radius 40 and 20 meet head on
    assert exact - 2 * wrist_camera.SAMPLE <= got <= exact      # a lower bound (ruling P11)


def test_roll_clearance_uses_the_joint_range(monkeypatch):
    wrist = _tri_at(40.0, 0.0, "out")
    monkeypatch.setattr(wrist_camera, "wrist_tris", lambda: wrist)
    _roll_range(monkeypatch, -90.0, 90.0)
    got = wrist_camera.wrist_roll_clearance_mm(_tri_at(20.0, 180.0, "in"))
    # nearest at either end of the range, a quarter turn: the wrist's corner at radius 40 and the other one's "in" leg's
    # end at radius 19, square to each other
    exact = math.hypot(40.0, 19.0)
    assert exact - 2 * wrist_camera.SAMPLE <= got <= exact      # a lower bound (ruling P11)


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


def _rz_near(tris: np.ndarray, other: np.ndarray, reach: float) -> np.ndarray:
    """tris whose (r, z) box about the roll axis (the gripper frame's z) comes within reach of other's whole one: no
    other triangle can come nearer than that at any roll. A triangle's r runs from its corners' least less its longest
    edge (no point of it is nearer the axis) to its corners' most."""
    def box(t):
        r = np.hypot(t[..., 0], t[..., 1])
        edge = np.linalg.norm(t - np.roll(t, 1, axis=1), axis=2).max(axis=1)
        return np.maximum(r.min(axis=1) - edge, 0.0), r.max(axis=1), t[..., 2].min(axis=1), t[..., 2].max(axis=1)
    r0, r1, z0, z1 = box(tris)
    o_r0, o_r1, o_z0, o_z1 = box(other)
    gap = lambda lo, hi, olo, ohi: np.maximum(0.0, np.maximum(olo - hi, lo - ohi))
    return tris[np.hypot(gap(r0, r1, o_r0.min(), o_r1.max()), gap(z0, z1, o_z0.min(), o_z1.max())) < reach]


def _hull_beside(side: int, port: int, tilt: float, below: float) -> np.ndarray:
    """The camera's hull alone beside the gripper, gripper frame, mm: centred on the tool point's x, 28 mm out along
    side y at its nearest, its top `below` mm under the wrist's lowest point (over it where below < 0)."""
    turned = wrist_camera.hull_tris().reshape(-1, 3) @ wrist_camera.camera_rotation(side, port, tilt).T
    tool, low = wrist_camera._tool_mm(), float(wrist_camera.wrist_tris()[..., 2].min())
    pos = (tool[0] - (turned[:, 0].min() + turned[:, 0].max()) / 2, side * (28.0 - (side * turned[:, 1]).min()),
           low - below - turned[:, 2].max())
    pose = wrist_camera.make_pose(side, port, tilt, pos)
    return wrist_camera._moved(wrist_camera.hull_tris(), wrist_camera.pose_matrix(pose))


@needs_camera_stl
@needs_meshes
@pytest.mark.parametrize("side, port, tilt, below", [(1, -1, 0.0, 2.0), (1, 1, 30.0, 0.0), (-1, 1, 15.0, -30.0)])
def test_roll_clearance_is_a_lower_bound(side, port, tilt, below):
    """Ruling P11: on real poses the clearance is no more than the exact one, and within 1 mm of it. Exact: the wrist
    posed through link_transforms, mesh_distance at every whole degree of the window, then at every 0.25 deg of the
    20 deg round the least. Only the triangles that can come nearer than the least so far (and the value plus 1 mm) are
    measured, by their (r, z) boxes and then their boxes at each roll: a roll whose distance is under that is measured
    exactly, and no other can be the least, unless every roll is 1 mm or more over the value (then the test fails)."""
    hull = _hull_beside(side, port, tilt, below)
    got = wrist_camera.wrist_roll_clearance_mm(hull)
    best = got + 1.0
    wrist = _rz_near(wrist_camera._tris(wrist_camera.wrist_tris()), hull, best)
    mine = _rz_near(hull, wrist_camera._tris(wrist_camera.wrist_tris()), best)
    k = shared.ARM_JOINTS.index("wrist_roll")
    q = np.zeros(len(shared.ARM_JOINTS))
    at_zero = shared.link_transforms(q)["gripper"]
    box_gap = lambda t, o: np.linalg.norm(np.maximum(0.0, np.maximum(o.min(axis=(0, 1)) - t.max(axis=1),
                                                                       t.min(axis=1) - o.max(axis=(0, 1)))), axis=1)

    def at(deg: float) -> float:                  # the wrist at roll deg, in the gripper frame (mm)
        q[k] = math.radians(deg)
        rel = np.linalg.inv(shared.link_transforms(q)["gripper"]) @ at_zero
        w = wrist @ rel[:3, :3].T + rel[:3, 3] * 1000.0
        w = w[box_gap(w, mine) < best]
        m = mine[box_gap(mine, w) < best] if len(w) else w
        return mesh_distance(w, m) if len(m) else math.inf
    lo, hi = wrist_camera.roll_window_deg()
    start = None
    for d in np.append(np.arange(lo, hi, 1.0), hi):
        if (v := at(d)) < best:
            best, start = v, d
    assert start is not None, f"no roll comes within 1 mm of {got}"
    for d in np.clip(np.arange(start - 10.0, start + 10.0 + 1e-9, 0.25), lo, hi):
        best = min(best, at(d))
    assert best - 1.0 <= got <= best, (got, best)


@needs_meshes
def test_jaw_clearance_matches_brute_force():
    """A 2 mm box 5 mm under jaw A's tip at 30 deg: jaw_clearance_mm is mesh_distance's least over every degree and
    finger, in mm, degree and finger (the facets whose boxes come within CUT of the box's are measured: the least is
    under CUT, so it is exact)."""
    cut = 10.0
    tips = wrist_camera.finger_tris(30.0)["jaw_a"].reshape(-1, 3)
    centre = tips[tips[:, 2].argmin()] + (0.0, 0.0, -5.0)
    box = wrist_camera._box_tris(centre - 1.0, centre + 1.0)
    got = wrist_camera.jaw_clearance_mm(box)
    rows = []
    for deg in wrist_camera.gripper_degrees():
        for finger, tris in wrist_camera.finger_tris(float(deg)).items():
            gap = np.maximum(0.0, np.maximum(box.min(axis=(0, 1)) - tris.max(axis=1),
                                             tris.min(axis=1) - box.max(axis=(0, 1))))
            near = tris[np.linalg.norm(gap, axis=1) < cut]
            rows.append((mesh_distance(box, near) if len(near) else math.inf, float(deg), finger))
    rows.sort(key=lambda r: r[0])
    assert rows[0][0] < cut and rows[1][0] > rows[0][0] + 1e-6, rows[:2]     # one least
    assert got[0] == approx(rows[0][0], abs=1e-9) and got[1:] == rows[0][1:], (got, rows[0])


def test_gripper_degrees_include_the_ends(monkeypatch):
    lo, hi = math.radians(-16.5), math.radians(100.4)
    links = tuple(dataclasses.replace(l, range_rad=(lo, hi)) if l.joint == "gripper" else l for l in so101.links())
    monkeypatch.setattr(so101, "links", lambda: links)
    assert list(wrist_camera.gripper_degrees()) == approx([-16.5, *range(-16, 101), 100.4])


def _down_pose(height: float = 200.0) -> "wrist_camera.CameraPose":
    """Side 1, port 1, tilt 0, looking straight down (-z), the RGB lens `height` mm above the tool point."""
    rot = wrist_camera.camera_rotation(1, 1, 0.0)
    tool = np.array(so101.site("gripperframe")[1]) * 1000.0
    return wrist_camera.make_pose(1, 1, 0.0, tool + (0.0, 0.0, height) - rot @ np.array(P.CAMERA_RGB_LENS))


def test_make_pose_and_a_quaternion_that_disagrees():
    pose = wrist_camera.make_pose(-1, 1, 20.0, (1.0, 2.0, 3.0))
    assert wrist_camera.pose_matrix(pose)[:3, :3] == approx(wrist_camera.camera_rotation(-1, 1, 20.0), abs=1e-12)
    assert pose.pos == (1.0, 2.0, 3.0)
    with pytest.raises(ValueError, match="make_pose"):
        wrist_camera.CameraPose(-1, 1, 20.0, (1.0, 2.0, 3.0), (0.0, 1.0, 0.0, 0.0))     # tilt 0's
    with pytest.raises(ValueError):
        wrist_camera.CameraPose(0, 1, 0.0, (0.0, 0.0, 0.0), (0.0, 1.0, 0.0, 0.0))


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
    assert view.grip_deg == wrist_camera.gripper_degrees()[0]       # it fits at the closed end: the grip is there


def _slope(pose, below: float = 60.0, size: float = 400.0, rise: float = 0.1) -> np.ndarray:
    """_wall's square, but leaning: its +x edge lowest, `below` mm under the lenses, rising `rise` mm per mm toward -x
    (so still under every lens). As jaw A (the +x finger) it covers every ray, and the gap's rows, all under it, take
    their +x bound from its lowest edge (ruling P9), far out on +x: the gap keeps its targets."""
    c = wrist_camera.lens_points(pose)[0]
    h = size / 2
    z = lambda sx: c[2] - below + rise * h * (1 - sx)
    a, b, d, e = (c + (sx * h, sy * h, z(sx) - c[2]) for sx, sy in ((-1, -1), (1, -1), (1, 1), (-1, 1)))
    return np.array([[a, b, d], [a, d, e]])


def test_grasp_view_counts_a_wall(monkeypatch):
    pose = _down_pose()
    _parts(monkeypatch, jaw_a=_slope(pose))
    view = wrist_camera.grasp_view(pose)
    assert view.gap_blocked > 0 and view.item_blocked > 0, view
    assert view.gap_hidden == view.item_hidden == (1.0, 1.0, 1.0), view
    assert view.grip_block == 1.0 and not view.ok


def test_grasp_view_counts_the_palm(monkeypatch):
    pose = _down_pose()
    _parts(monkeypatch, palm=_wall(pose))
    view = wrist_camera.grasp_view(pose)
    assert view.gap_blocked == 0 and view.item_blocked == 0, view
    assert view.palm_block == 1.0 and view.grip_block == 1.0 and not view.ok


@needs_meshes
def test_fingers_apart_from_minus_3_deg():
    """Ruling P12: the fingers are apart where their faces (past the gear band, whose teeth stay in mesh) are RAY_GRID
    or more apart. With the claws: not at the closed end (-4.5 deg, 0.12 mm) nor at -4 deg (1.66), but at -3 (4.75)
    and 20 deg (the blades: 0.02 mm closed, 3.8 at -1, 4.8 at 0). Where they aren't, there are no gap targets."""
    assert wrist_camera.APART_MM == wrist_camera.RAY_GRID
    for deg, apart in ((wrist_camera.gripper_degrees()[0], False), (-4.0, False), (-3.0, True), (20.0, True)):
        fingers = wrist_camera.finger_tris(float(deg))
        assert wrist_camera._apart(fingers) == apart, deg
        faces = [wrist_camera._faces(t) for t in fingers.values()]
        assert (mesh_distance(*faces) >= wrist_camera.RAY_GRID) == apart, deg       # the rule itself, by mesh_distance
        assert (len(wrist_camera.gap_points(float(deg))) > 0) == apart, deg
    gear = [t for t in wrist_camera.finger_tris(20.0).values()]
    assert mesh_distance(*gear) < 1.0           # whole, the meshes stay within the gear teeth's mesh at every degree


def test_no_gap_rays_where_the_fingers_touch(monkeypatch):
    """Rulings P8, P12: where the two fingers' faces touch, no gap ray is cast, so none is blocked or out of view; the
    item rule still holds. The fingers: two touching blocks well off to the side (y within the faces, past
    P.TWIN_GEAR_Y), jaw A's with the wall that blocks every ray (its triangles reach y under the gear band's, so they
    aren't faces)."""
    pose = _down_pose()
    tool = wrist_camera._tool_mm()
    a = wrist_camera._box_tris(tool + (100.0, -5.0, -10.0), tool + (105.0, 5.0, 10.0))
    b = wrist_camera._box_tris(tool + (95.0, -5.0, -10.0), tool + (100.0, 5.0, 10.0))
    jaw_a = np.concatenate([a, _wall(pose)])
    monkeypatch.setattr(wrist_camera, "finger_tris", lambda deg: {"jaw_a": jaw_a, "jaw_b": b})
    monkeypatch.setattr(wrist_camera, "gripper_tris", lambda: EMPTY)
    assert not wrist_camera._apart({"jaw_a": jaw_a, "jaw_b": b})
    assert len(wrist_camera.gap_points(10.0)) == 0
    view = wrist_camera.grasp_view(pose)
    assert view.gap_blocked == 0 and view.out_of_view == 0 and view.palm_block == 0, view
    assert view.item_blocked > 0 and not view.ok, view


def test_grip_is_the_degree_before_the_fit(monkeypatch):
    """A finger that meets every pick's item box up to 10 deg (a 1 mm cube at each box's centre) and is gone after: the
    items fit at 11 deg, so the grip, reported in grip_deg and worst, is at 10."""
    cubes = np.concatenate([wrist_camera._box_tris(box[1] - 0.5, box[1] + 0.5) for box in wrist_camera._item_boxes()])
    monkeypatch.setattr(wrist_camera, "finger_tris", lambda deg: {"jaw_a": cubes if deg <= 10.0 else EMPTY,
                                                                  "jaw_b": EMPTY})
    monkeypatch.setattr(wrist_camera, "gripper_tris", lambda: EMPTY)
    view = wrist_camera.grasp_view(_down_pose())
    assert view.grip_deg == 10.0, view
    assert "gripper 10 deg" in view.worst.split("grip: ")[1], view.worst


def test_item_out_of_view_is_reported_not_failed(monkeypatch):
    """Ruling P10: an item the lenses can't see (here a 20 mm cube 100 mm behind them) is counted per lens, RGB first,
    and named in worst, but ok stands."""
    pose = _down_pose()
    rgb = wrist_camera.lens_points(pose)[0]
    box = ("(behind)", rgb + (0.0, 0.0, 100.0), np.eye(3), np.full(3, 10.0))
    monkeypatch.setattr(wrist_camera, "_item_boxes", lambda: (box,))
    _parts(monkeypatch)
    view = wrist_camera.grasp_view(pose)
    n = len(wrist_camera._item_points(box, rgb))
    assert n > 0 and view.item_out_of_view == (n, n, n), view
    assert view.ok and view.out_of_view == 0, view
    assert "item view" in view.worst, view.worst


def _square(pose, lens: int, below: float = 5.0, size: float = 16.0) -> np.ndarray:
    """A square (two triangles) `size` mm a side, square to the optical axis and centred on it, `below` mm in front of
    lens `lens` (lens_points' order: the RGB lens, then the depth imagers at camera -x and +x)."""
    m = wrist_camera.pose_matrix(pose)
    c = wrist_camera.lens_points(pose)[lens] + below * m[:3, 2]
    h = size / 2
    a, b, d, e = (c + sx * h * m[:3, 0] + sy * h * m[:3, 1] for sx, sy in ((-1, -1), (1, -1), (1, 1), (-1, 1)))
    return np.array([[a, b, d], [a, d, e]])


def _hide_lens(monkeypatch, pose, lens: int) -> None:
    """No palm, and jaw B (the -x finger, so the gap's rows stay open) a _square in front of lens `lens` at every degree
    but the closed end, where both fingers are empty: the items fit there and the grip is clean. Looking down from 200
    mm, the square hides every ray from that lens and none from the other two (14 mm or more off it)."""
    square, closed = _square(pose, lens), wrist_camera.gripper_degrees()[0]
    monkeypatch.setattr(wrist_camera, "finger_tris",
                        lambda deg: {"jaw_a": EMPTY, "jaw_b": EMPTY if deg == closed else square})
    monkeypatch.setattr(wrist_camera, "gripper_tris", lambda: EMPTY)


def test_grasp_view_rgb_hide_rule(monkeypatch):
    """[M4]: the fingers hiding more than P.CAMERA_RGB_HIDE_MAX of the RGB lens's rays, to the gap or to an item, at
    one degree, fails; each share is per lens."""
    pose = _down_pose()
    _hide_lens(monkeypatch, pose, 0)
    view = wrist_camera.grasp_view(pose)
    assert view.gap_hidden[0] == view.item_hidden[0] == 1.0, view
    assert view.gap_hidden[1:] == view.item_hidden[1:] == (0.0, 0.0), view
    assert view.grip_block == 0 and view.out_of_view == 0, view
    assert not view.ok, view


def test_grasp_view_depth_shares_never_fail(monkeypatch):
    """[M4]: a depth imager that loses every ray, to the gap and to the items, is reported and passes."""
    pose = _down_pose()
    _hide_lens(monkeypatch, pose, 1)
    view = wrist_camera.grasp_view(pose)
    assert view.gap_hidden[1] == view.item_hidden[1] == 1.0, view
    assert view.gap_hidden[0] == view.item_hidden[0] == 0.0, view
    assert view.ok, view


@pytest.mark.parametrize("step", [0.5, 0.25, 0.3])
def test_frame_grid_spans_the_field(step):
    """Ruling P18: a lens's frame grid spans its whole field of view, edges included: per axis, evenly spaced from
    -fov/2 to +fov/2 (the angles in_view reads), the fewest rays that keep the step at most `step`."""
    for fov in (P.CAMERA_RGB_FOV_DEG, P.CAMERA_DEPTH_FOV_DEG):
        d = wrist_camera._frame_grid(fov, step)
        assert np.allclose(np.linalg.norm(d, axis=1), 1.0) and (d[:, 2] > 0).all()
        angles = (np.degrees(np.arctan2(d[:, 0], d[:, 2])), np.degrees(np.arctan2(d[:, 1], d[:, 2])))
        for a, full in zip(angles, fov):
            ticks = np.unique(np.round(a, 9))
            assert ticks[0] == approx(-full / 2, abs=1e-9) and ticks[-1] == approx(full / 2, abs=1e-9), (fov, step)
            gaps = np.diff(ticks)
            assert gaps.max() <= step + 1e-9 and full / (len(ticks) - 2) > step, (fov, step, len(ticks))
            assert gaps == approx(gaps[0], abs=1e-6), (fov, step)
        assert len(d) == len(np.unique(np.round(angles[0], 9))) * len(np.unique(np.round(angles[1], 9)))


def test_open_view_counts_a_finger(monkeypatch):
    """[M8], ruling P17: open_view_hidden is each lens's share of its frame grid that the open gripper or the wrist
    covers. No palm and no wrist; jaw A the square that hides every ray from the RGB lens, at the open end only: the
    RGB lens's whole frame, and none of the depth imagers' (14 mm or more off it, their widest rays 4.5 mm out at
    the square). Both fingers empty: nothing."""
    pose = _down_pose()
    square, open_end = _square(pose, 0), wrist_camera.gripper_degrees()[-1]
    monkeypatch.setattr(wrist_camera, "gripper_tris", lambda: EMPTY)
    monkeypatch.setattr(wrist_camera, "wrist_tris", lambda: EMPTY)
    monkeypatch.setattr(wrist_camera, "finger_tris",
                        lambda deg: {"jaw_a": square if deg == open_end else EMPTY, "jaw_b": EMPTY})
    assert wrist_camera.open_view_hidden(pose) == (1.0, 0.0, 0.0)
    monkeypatch.setattr(wrist_camera, "finger_tris", lambda deg: {"jaw_a": EMPTY, "jaw_b": EMPTY})
    assert wrist_camera.open_view_hidden(pose) == (0.0, 0.0, 0.0)


def test_grasp_view_item_shares_per_pick(monkeypatch):
    """[M4]: the item rule takes each pick on its own. Two 20 mm items, 25 RGB targets each: one 200 mm under the RGB
    lens, behind the square that hides its rays at every degree but the closed end, and one level with the lens, 100
    mm off along -x, whose rays pass wide of the square (only its +x face faces the lens). The worst pick's share is
    1.0, though the pooled share is under a half: (D - 1) / 2D over the D degrees."""
    pose = _down_pose()
    _hide_lens(monkeypatch, pose, 0)
    rgb = wrist_camera.lens_points(pose)[0]
    boxes = (("(hidden)", wrist_camera._tool_mm(), np.eye(3), np.full(3, 10.0)),
             ("(clear)", rgb + (-100.0, 0.0, 0.0), np.eye(3), np.full(3, 10.0)))
    monkeypatch.setattr(wrist_camera, "_item_boxes", lambda: boxes)
    assert [len(wrist_camera._item_points(box, rgb)) for box in boxes] == [25, 25]
    view = wrist_camera.grasp_view(pose)
    n = len(wrist_camera.gripper_degrees())
    assert view.item_hidden[0] == 1.0, view
    assert view.item_hidden_all[0] == approx((n - 1) / (2 * n), abs=1e-12), view
    assert not view.ok, view


def test_grasp_view_pick_that_never_fits(monkeypatch):
    """[M4]: an item a finger meets at every degree (a 1 mm cube at its centre) never fits: it counts as wholly hidden
    for every lens, worst and pooled, and fails."""
    tool = wrist_camera._tool_mm()
    box = ("(never)", tool, np.eye(3), np.full(3, 10.0))
    monkeypatch.setattr(wrist_camera, "_item_boxes", lambda: (box,))
    _parts(monkeypatch, jaw_a=wrist_camera._box_tris(tool - 0.5, tool + 0.5))
    view = wrist_camera.grasp_view(_down_pose())
    assert view.item_hidden == view.item_hidden_all == (1.0, 1.0, 1.0), view
    assert not view.ok and "never fits" in view.worst, view


def test_plug_turns_along_the_back(monkeypatch):
    """Ruling P14: camera_package's right-angle head (its second 12 triangles, after a 12-triangle stand-in hull) runs
    from P.CAMERA_USB_PORT P.CAMERA_PLUG_RA[0] out along the gripper's port x, 12 mm wide along the camera's y, and
    along the camera's z from 3.5 mm in front of the port's axis (half the head's 7 mm) to 25 behind it, toward the
    camera's back; the cable's run (the next 12), P.CAMERA_CABLE_D square on the head's middle, goes on from there 30
    mm further back. For either port. With cable=False the run's 12 triangles are gone and nothing else changes."""
    stand_in = wrist_camera._box_tris((-45.0, -12.5, -15.0), (45.0, 12.5, 15.0))
    monkeypatch.setattr(wrist_camera, "hull_tris", lambda: stand_in)
    half = P.CAMERA_CABLE_D / 2
    parts = {"head": (slice(12, 24), (0.0, P.CAMERA_PLUG_RA[0], -6.0, 6.0, -25.0, 3.5)),
             "cable": (slice(24, 36), (6.0 - half, 6.0 + half, -half, half, -55.0, -25.0))}
    for port in (1, -1):
        pose = wrist_camera.make_pose(1, port, 20.0, (3.0, 40.0, -60.0))
        m = wrist_camera.pose_matrix(pose)
        package = wrist_camera.camera_package(pose)
        mouth = wrist_camera._moved(np.array(P.CAMERA_USB_PORT), m)
        for name, (where, want) in parts.items():
            rel = package[where].reshape(-1, 3) - mouth
            along, across, through = rel @ (float(port), 0.0, 0.0), rel @ m[:3, 1], rel @ m[:3, 2]
            got = (along.min(), along.max(), across.min(), across.max(), through.min(), through.max())
            assert got == approx(want, abs=1e-9), (name, port)
            assert np.abs(rel - np.outer(along, (port, 0.0, 0.0)) - np.outer(across, m[:3, 1])
                          - np.outer(through, m[:3, 2])).max() < 1e-9, (name, port)     # nothing off those axes
        bare = wrist_camera.camera_package(pose, cable=False)
        rest = np.concatenate([package[:24], package[36:]])
        assert bare.shape == rest.shape and np.abs(bare - rest).max() < 1e-12, port


@needs_meshes
def test_gap_points_between_the_fingers():
    """Ruling P9, at 30 deg: every gap point lies between the two fingers' inner surfaces (the way from it toward the
    other finger crosses neither finger's own surface; under both tips, its x lies between theirs), none is inside a
    finger or nearer one than RAY_GRID / 2, and all lie in the tool point's x-z plane within P.CAMERA_GAP_HALF of it."""
    fingers = wrist_camera.finger_tris(30.0)
    pts = wrist_camera.gap_points(30.0)
    tool = wrist_camera._tool_mm()
    assert len(pts)
    assert np.abs(pts[:, 1] - tool[1]).max() < 1e-9
    assert np.abs(pts[:, 0] - tool[0]).max() <= P.CAMERA_GAP_HALF + 1e-9
    plus, minus = sorted(fingers, key=lambda f: -fingers[f][..., 0].mean())      # the finger on +x, then on -x
    tip = {f: t.reshape(-1, 3)[t.reshape(-1, 3)[:, 2].argmin()] for f, t in fingers.items()}
    far = np.array((200.0, 0.0, 0.0))
    g = wrist_camera.RAY_GRID / 2
    for p in pts:
        assert not _crossings(p, p - far, fingers[plus]) and not _crossings(p, p + far, fingers[minus]), p
        if p[2] < min(t[2] for t in tip.values()):
            assert tip[minus][0] < p[0] < tip[plus][0], p
        for t in fingers.values():
            gap = np.maximum(0.0, np.maximum(t.min(axis=1) - p, p - t.max(axis=1)))
            near = t[np.linalg.norm(gap, axis=1) < g]
            if len(near):
                assert np.linalg.norm(_point_tri(np.tile(p, (len(near), 1)), near) - p, axis=1).min() >= g - 1e-9, p


# --- the camera's pose (spec C2, C3: the raised SO-101-style mount, [M1]-[M5]) ---

def test_depth_pair_over_the_mirror_plane():
    """[M1]: the depth imagers' midpoint is on the jaws' mirror plane, the tool point's x (params only)."""
    lenses = wrist_camera.lens_points(wrist_camera.stored_pose())
    tool_x = so101.site("gripperframe")[1][0] * 1000.0
    assert lenses[1:, 0].mean() == approx(tool_x, abs=0.01), "P.CAMERA_POSE: the depth pair is off the mirror plane"


def test_camera_on_the_plus_y_side():
    """[M1]: the +y side, away from the gear band (params only)."""
    assert P.CAMERA_SIDE == 1 and wrist_camera.stored_pose().side == 1, "P.CAMERA_SIDE"


def test_flex_axis_height():
    """[M2]: flex_axis_z_mm is the wrist link's origin's height in the gripper frame, and the wrist_flex axis lies level
    there: the same at any arm pose (the roll turns the gripper frame about its z)."""
    rng = np.random.default_rng(0)
    lim = shared.joint_limits()
    axis = np.array(next(l.axis for l in so101.links() if l.joint == "wrist_flex"), dtype=float)
    height = wrist_camera.flex_axis_z_mm()
    for _ in range(5):
        q = rng.uniform(lim[:, 0], lim[:, 1])
        t = shared.link_transforms(q)
        rel = np.linalg.inv(t["gripper"]) @ t["wrist"]
        assert rel[2, 3] * 1000.0 == approx(height, abs=1e-9), q
        assert (rel[:3, :3] @ axis)[2] == approx(0.0, abs=1e-9), q
    assert height == approx(61.1, abs=0.1), f"the arm model moved: the wrist-flex axis is {height} mm up, not 61.1"


@needs_camera_stl
@needs_meshes
def test_package_top_under_the_flex_axis():
    """[M2], ruling P15: the package's top (the camera, the plug's head and the bracket's slab; the cable's run leaves
    upward past it) is at or under the wrist-flex axis."""
    top = wrist_camera.camera_package(wrist_camera.stored_pose(), cable=False)[..., 2].max()
    assert top <= wrist_camera.flex_axis_z_mm() + 1e-6, "P.CAMERA_POSE z: the package's top is over the flex axis"


@needs_camera_stl
@needs_meshes
def test_stow_band():
    """Ruling P14: stow_band_mm is the least, over the wrist roll's range, of the package's largest torso |y| at the
    stow's fold (ARM_STOW_DEG's lift, elbow and flex; final review M1), with the roll where it falls."""
    from cad import arm
    pose = wrist_camera.stored_pose()
    mm, roll = wrist_camera.stow_band_mm(pose)
    lo, hi = wrist_camera.roll_window_deg()
    assert lo <= roll <= hi
    package = wrist_camera.camera_package(pose).reshape(-1, 3)

    def half_width(r: float) -> float:
        g = shared.link_transforms(np.radians((arm.STOW_PAN_DEG, *P.ARM_STOW_DEG[1:4], r, arm.closed_gripper_deg())))
        return float(np.abs(package @ g["gripper"][1, :3] + g["gripper"][1, 3] * 1000.0).max())
    assert mm == approx(half_width(roll), abs=1e-6)
    whole = min(half_width(float(r)) for r in range(math.ceil(lo), math.floor(hi) + 1))
    assert whole >= mm - 1e-9, (whole, mm)


@pytest.fixture
def fresh_search():
    """The pose search's cache cleared before and after."""
    wrist_camera.camera_pose_search.cache_clear()
    yield
    wrist_camera.camera_pose_search.cache_clear()


@needs_camera_stl
@needs_meshes
@pytest.mark.slow
def test_camera_pose_is_params():
    """The pose search re-measured ([M1]-[M5]): its result is P.CAMERA_SIDE, P.CAMERA_PORT, P.CAMERA_TILT_DEG and
    P.CAMERA_POSE."""
    got, want = wrist_camera.camera_pose_search(), wrist_camera.stored_pose()
    assert got.side == want.side, "P.CAMERA_SIDE"
    assert got.port == want.port, "P.CAMERA_PORT"
    assert got.tilt_deg == want.tilt_deg, "P.CAMERA_TILT_DEG"
    assert got.pos == approx(want.pos, abs=0.01), "P.CAMERA_POSE position"
    assert got.quat == approx(want.quat, abs=1e-6), "P.CAMERA_POSE quaternion"
    assert got.quat == approx(P.CAMERA_POSE[1], abs=1e-6), "P.CAMERA_POSE quaternion"


@needs_camera_stl
@needs_meshes
def test_stored_pose_passes():
    """The stored pose passes the grasp view (C3), stands CAMERA_STANDOFF_Y off the roll axis ([M3]) and clears the
    jaws and the wrist's roll (C5)."""
    pose = wrist_camera.stored_pose()
    view = wrist_camera.grasp_view(pose)
    assert view.ok, view.worst
    hull = wrist_camera._moved(wrist_camera.hull_tris(), wrist_camera.pose_matrix(pose))
    assert hull[..., 1].min() == approx(P.CAMERA_STANDOFF_Y, abs=0.01), "P.CAMERA_POSE y"
    package = wrist_camera.camera_package(pose)
    assert wrist_camera.jaw_clearance_mm(package)[0] >= P.ARM_STOW_CLEAR
    assert wrist_camera.wrist_roll_clearance_mm(package) >= P.ARM_STOW_CLEAR
    assert 0 <= P.CAMERA_TILT_DEG <= 30


@needs_camera_stl
@needs_meshes
def test_stored_pose_clear_when_open():
    """[M8], rulings P17 and P18: with the jaws open, nothing of the gripper or the wrist (at any roll) is in the RGB
    lens's frame at the stored pose, on the search's grid (OPEN_VIEW_STEP_DEG) and on a 0.25 deg one, edges included
    in both."""
    pose = wrist_camera.stored_pose()
    for step in (wrist_camera.OPEN_VIEW_STEP_DEG, 0.25):
        shares = wrist_camera.open_view_hidden(pose, step)
        assert shares[0] == 0, (f"P.CAMERA_POSE: on a {step:g} deg grid the open frame's shares (RGB, depth -x, "
                                f"depth +x) are {shares}")


@needs_camera_stl
@needs_meshes
def test_jaw_clearance_cap():
    """Ruling P16: with a cap, jaw_clearance_mm stops once it knows the least is at least the cap and returns a value
    no less than it; uncapped it is as before. At the stored pose, capped at ARM_STOW_CLEAR: at least that. Uncapped
    at C3's first pose (8942e43: the 55 mm stand-off, port -1, tilt 19, at (-0.5, 68.52, 22.70)): 42.31500639328852 mm
    (jaw A at 96 deg), its value before the cap (2026-12-05). Under a cap the least is exact: the 2 mm box 5 mm under
    jaw A's tip at 30 deg (test_jaw_clearance_matches_brute_force's) gives the uncapped result with a cap over it, and
    the cap or more with one under it."""
    package = wrist_camera.camera_package(wrist_camera.stored_pose())
    assert wrist_camera.jaw_clearance_mm(package, cap=P.ARM_STOW_CLEAR)[0] >= P.ARM_STOW_CLEAR
    first = wrist_camera.make_pose(1, -1, 19.0, (-0.5, 68.52, 22.70))
    d, deg, finger = wrist_camera.jaw_clearance_mm(wrist_camera.camera_package(first))
    assert d == approx(42.31500639328852, abs=1e-9) and (deg, finger) == (96.0, "jaw_a"), (d, deg, finger)
    tips = wrist_camera.finger_tris(30.0)["jaw_a"].reshape(-1, 3)
    centre = tips[tips[:, 2].argmin()] + (0.0, 0.0, -5.0)
    box = wrist_camera._box_tris(centre - 1.0, centre + 1.0)
    whole = wrist_camera.jaw_clearance_mm(box)
    over = wrist_camera.jaw_clearance_mm(box, cap=whole[0] + 1.0)
    assert over[0] == approx(whole[0], abs=1e-9) and over[1:] == whole[1:], (over, whole)
    assert wrist_camera.jaw_clearance_mm(box, cap=whole[0] - 1.0)[0] >= whole[0] - 1.0


def _view(ok: bool, out_of_view=(0, 0, 0), depth: float = 0.0) -> "wrist_camera.GraspView":
    """A stand-in grasp view: ok or not, its item points out of view per lens and both depth imagers' worst item
    share."""
    return wrist_camera.GraspView(ok=ok, out_of_view=0, gap_blocked=0, item_blocked=0, grip_block=0.0, palm_block=0.0,
                                  item_depth_mm=(105.0, 105.0), worst="(a stand-in)", item_out_of_view=out_of_view,
                                  item_hidden=(0.1, depth, depth))


@needs_camera_stl
@needs_meshes
def test_search_ranks(monkeypatch, fresh_search):
    """[M5]: of the passing poses, the fewest item points out of view, then the smallest worst depth item share, then
    the smaller tilt, then port -1. The stand-in passes tilts 18 to 22 with either port: 18 has 3 item points out of
    view (and the least depth share), 19 and 22 a depth share of 0.16, and 20 and 21 0.15. Every open view is clear."""
    monkeypatch.setattr(wrist_camera, "wrist_roll_clearance_mm", lambda tris: 100.0)
    monkeypatch.setattr(wrist_camera, "jaw_clearance_mm", lambda tris, cap=None: (100.0, 0.0, "jaw_a"))
    monkeypatch.setattr(wrist_camera, "open_view_hidden", lambda pose: (0.0, 0.0, 0.0))
    depth = {18: 0.10, 19: 0.16, 20: 0.15, 21: 0.15, 22: 0.16}

    def stand_in(pose):
        tilt = round(pose.tilt_deg)
        return _view(tilt in depth, (3, 0, 0) if tilt == 18 else (0, 0, 0), depth.get(tilt, 0.0))
    monkeypatch.setattr(wrist_camera, "grasp_view", stand_in)
    got = wrist_camera.camera_pose_search()
    assert (got.side, got.port, got.tilt_deg) == (1, -1, 20.0), got


@needs_camera_stl
@needs_meshes
def test_search_raises_with_the_numbers(monkeypatch, fresh_search):
    """With no pose passing, the search raises, one line per port: the tilt that got furthest, the step that failed
    there and its numbers. The z loop and both clearances are the real ones; every open view is clear, and only the
    grasp view (step 7) fails."""
    monkeypatch.setattr(wrist_camera, "open_view_hidden", lambda pose: (0.0, 0.0, 0.0))
    monkeypatch.setattr(wrist_camera, "grasp_view", lambda pose: _view(False))
    with pytest.raises(ValueError) as raised:
        wrist_camera.camera_pose_search()
    text = str(raised.value)
    ports = re.findall(r"^port ([+-]1): tilt \d+ got furthest, failing step [4-7], \S.*$", text, re.MULTILINE)
    assert ports == ["-1", "+1"], text


@needs_camera_stl
@needs_meshes
def test_search_needs_a_clear_open_view(monkeypatch, fresh_search):
    """[M8], ruling P17: step 6 is hard and comes before the grasp view. Both clearances pass, and so would every grasp
    view; no palm and no wrist, and jaw A a 4 m square level 200 mm under the gripper at every degree, so it fills part
    of every pose's frame. The search raises at step 6, naming the open view, and never takes a grasp view."""
    calls = []

    def passing(pose):
        calls.append(pose)
        return _view(True)
    tool = wrist_camera._tool_mm()
    a, b, c, d = (np.array([tool[0] + sx * 2000.0, tool[1] + sy * 2000.0, -200.0])
                  for sx, sy in ((-1, -1), (1, -1), (1, 1), (-1, 1)))
    floor = np.array([[a, b, c], [a, c, d]])
    monkeypatch.setattr(wrist_camera, "wrist_roll_clearance_mm", lambda tris: 100.0)
    monkeypatch.setattr(wrist_camera, "jaw_clearance_mm", lambda tris, cap=None: (100.0, 0.0, "jaw_a"))
    monkeypatch.setattr(wrist_camera, "grasp_view", passing)
    monkeypatch.setattr(wrist_camera, "gripper_tris", lambda: EMPTY)
    monkeypatch.setattr(wrist_camera, "wrist_tris", lambda: EMPTY)
    monkeypatch.setattr(wrist_camera, "finger_tris", lambda deg: {"jaw_a": floor, "jaw_b": EMPTY})
    with pytest.raises(ValueError) as raised:
        wrist_camera.camera_pose_search()
    text = str(raised.value)
    ports = re.findall(r"^port ([+-]1): tilt \d+ got furthest, failing step 6, the open view,.*$", text, re.MULTILINE)
    assert ports == ["-1", "+1"], text
    assert not calls, f"the grasp view ran {len(calls)} times"


@needs_camera
def test_camera_inertial_is_params():
    """P.CAMERA_INERTIAL is the camera, its bracket, four screws and two nuts, measured (wrist_camera.camera_inertial)
    in the gripper frame; re-measure it with that and write it into params.py if this fails."""
    from cad.parts import wrist_cam_bracket
    got, want = wrist_camera.camera_inertial(), P.CAMERA_INERTIAL
    msg = "CAMERA_INERTIAL in params.py is stale: re-measure it with wrist_camera.camera_inertial()"
    assert got.mass == approx(want[0], abs=1e-6), msg
    assert got.com == approx(want[1], abs=1e-6), msg
    assert got.inertia == approx(want[2], abs=1e-9), msg
    screws = sum(wrist_cam_bracket.build().screws) * P.M3_SCREW_G_PER_MM
    total = P.VENDOR["gemini_336"].mass_g + wrist_cam_bracket.mass_g() + screws + 2 * P.M3_NUT_MASS_G
    assert got.mass * 1000 == approx(total, abs=1e-6), msg


@needs_camera
def test_camera_box_is_params():
    """P.CAMERA_COLLISION is the camera package's two boxes (wrist_camera.fit_collision_box), to 0.1 mm."""
    got, want = wrist_camera.fit_collision_box(), P.CAMERA_COLLISION
    msg = f"CAMERA_COLLISION in params.py is stale: it is {want}, fit_collision_box() measures {got}"
    assert len(got) == len(want) == 2, msg
    for g, w in zip(got, want):
        assert g[0] == w[0] == "box", msg
        for a, b in zip(g[1:], w[1:]):
            assert a == approx(b, abs=0.1), msg


def test_gripper_collision_ends_with_the_camera_box():
    """The camera's boxes are appended last to the gripper's collision shapes, after the twin gripper's."""
    assert P.ARM_COLLISION["gripper"][-len(P.CAMERA_COLLISION):] == P.CAMERA_COLLISION
    assert P.ARM_COLLISION["gripper"][:-len(P.CAMERA_COLLISION)] == P.TWIN_COLLISION["gripper"]


@needs_camera
def test_camera_box_covers_the_package():
    """Every vertex of the camera, its plug, cable, bracket and screw heads lies inside one of P.CAMERA_COLLISION's
    boxes (within 1 mm, and in fact all inside)."""
    from tests.arm_meshes import primitive_distance
    package = wrist_camera.camera_package(wrist_camera.stored_pose(), "part").reshape(-1, 3)
    out = np.min([primitive_distance(b, package) for b in P.CAMERA_COLLISION], axis=0)
    assert out.max() <= 1.0, f"the package lies {out.max():.2f} mm outside CAMERA_COLLISION"
    assert out.max() < 0.01, f"the package's vertices lie up to {out.max():.3f} mm outside CAMERA_COLLISION"   # the
    # quaternion's 7 decimals leave a few microns


# --- the camera's check rows and its cable (spec C8, C9; Task C9) ---

def test_camera_rows_fail_naming_the_missing_files(monkeypatch):
    """Without the camera's files (wrist_camera.missing()) each of the four rows fails, hard, with that text."""
    from cad import checks
    monkeypatch.setattr(wrist_camera, "missing", lambda: "no camera files here")
    rows = checks.camera_checks()
    assert [r.name for r in rows] == [checks.CAMERA_VIEW_ROW, checks.CAMERA_JAW_ROW, checks.CAMERA_WRIST_ROW, checks.CAMERA_STL_ROW]
    assert len({r.name for r in rows}) == 4
    for r in rows:
        assert r.hard and not r.ok and "no camera files here" in r.value, r


@needs_camera
@needs_meshes
def test_camera_rows():
    """The four rows are hard and pass at the stored pose (the STL row: the generated gripper meshes the clearances
    read are current); the view row reports the item depth."""
    from cad import checks
    rows = checks.camera_checks()
    assert [r.name for r in rows] == [checks.CAMERA_VIEW_ROW, checks.CAMERA_JAW_ROW, checks.CAMERA_WRIST_ROW, checks.CAMERA_STL_ROW]
    for r in rows:
        assert r.hard and r.ok, f"{r.name}: {r.value}"
    assert "item depth" in rows[0].value


def test_cable_route(monkeypatch):
    """cable_route's labels in order; each loop is the joint's range x CAMERA_CABLE_LOOP_R, each link leg 1000 x |pos|;
    cable_length_mm is their sum, 900 to 2500 mm."""
    route = wrist_camera.cable_route()
    labels = [n for n, _ in route]
    assert labels[0] == "port to the gripper"
    assert labels[1:6] == [f"link: {n}" for n in ("gripper", "wrist", "lower_arm", "upper_arm", "shoulder")]
    assert labels[6:] == ["base to its rear exit", "loop: wrist_roll", "loop: wrist_flex", "loop: elbow_flex",
                          "loop: shoulder_lift", "loop: shoulder_pan", "deck to the Jetson"]
    legs = dict(route)
    lim = shared.joint_limits()
    for joint in ("wrist_roll", "wrist_flex", "elbow_flex", "shoulder_lift", "shoulder_pan"):
        lo, hi = lim[shared.ARM_JOINTS.index(joint)]
        assert legs[f"loop: {joint}"] == approx((hi - lo) * P.CAMERA_CABLE_LOOP_R, abs=1e-6), joint
    links = {l.name: l for l in so101.links()}
    for name in ("gripper", "wrist", "lower_arm", "upper_arm", "shoulder"):
        assert legs[f"link: {name}"] == approx(1000 * np.linalg.norm(links[name].pos), abs=1e-6), name
    assert all(v > 0 for v in legs.values())
    total = wrist_camera.cable_length_mm()
    assert total == approx(sum(v for _, v in route), abs=1e-6)
    assert 900 < total < 2500
