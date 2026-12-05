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
from cad.finray_fit import _point_tri, mesh_distance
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
    assert view.grip_block == 1.0 and not view.ok


def test_grasp_view_counts_the_palm(monkeypatch):
    pose = _down_pose()
    _parts(monkeypatch, palm=_wall(pose))
    view = wrist_camera.grasp_view(pose)
    assert view.gap_blocked == 0 and view.item_blocked == 0, view
    assert view.palm_block == 1.0 and view.grip_block == 1.0 and not view.ok


@needs_meshes
def test_fingers_apart_from_0_deg():
    """Ruling P12: the fingers are apart where their faces (past the gear band, whose teeth stay in mesh) are RAY_GRID
    or more apart: not at the closed end (0.02 mm) nor at -1 deg (3.8), but at 0 (4.8) and 20 deg. Where they aren't,
    there are no gap targets."""
    assert wrist_camera.APART_MM == wrist_camera.RAY_GRID
    for deg, apart in ((wrist_camera.gripper_degrees()[0], False), (-1.0, False), (0.0, True), (20.0, True)):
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


def test_plug_runs_along_port_x(monkeypatch):
    """camera_package's plug (its second 12 triangles, after a 12-triangle stand-in hull) starts at P.CAMERA_USB_PORT
    and runs P.CAMERA_PLUG[0] along the gripper's port x, 12 mm wide along the camera's y and 7 thick along its z,
    centred on the port, for either port."""
    stand_in = wrist_camera._box_tris((-45.0, -12.5, -15.0), (45.0, 12.5, 15.0))
    monkeypatch.setattr(wrist_camera, "hull_tris", lambda: stand_in)
    for port in (1, -1):
        pose = wrist_camera.make_pose(1, port, 20.0, (3.0, 40.0, -60.0))
        m = wrist_camera.pose_matrix(pose)
        plug = wrist_camera.camera_package(pose)[12:24].reshape(-1, 3)
        rel = plug - wrist_camera._moved(np.array(P.CAMERA_USB_PORT), m)
        along, across, through = rel @ (float(port), 0.0, 0.0), rel @ m[:3, 1], rel @ m[:3, 2]
        assert (along.min(), along.max()) == approx((0.0, P.CAMERA_PLUG[0]), abs=1e-9), port
        assert (across.min(), across.max()) == approx((-6.0, 6.0), abs=1e-9), port
        assert (through.min(), through.max()) == approx((-3.5, 3.5), abs=1e-9), port
        assert np.abs(rel - np.outer(along, (port, 0.0, 0.0)) - np.outer(across, m[:3, 1])
                      - np.outer(through, m[:3, 2])).max() < 1e-9      # nothing off those three axes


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
