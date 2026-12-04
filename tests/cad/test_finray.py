"""The Fin-Ray gripper's 3MF reader (stdlib only) and the STLs it writes; where its plates sit on its jaws."""
import struct
import subprocess
import sys
from pathlib import Path

import numpy as np
import pytest
from build123d import Location, Plane
from pytest import approx

from cad import arm, finray, so101
from cad import params as P

REPO = Path(__file__).resolve().parents[2]
needs_steps = pytest.mark.skipif(not so101.steps_present(), reason=arm.steps_missing())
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


# --- where the plates sit on the jaws (spec F2) ---

JAWS = ("finray_fixed_jaw", "finray_moving_jaw")


def _rot(quat):
    """A quaternion (w, x, y, z) as a 3x3 rotation matrix (normalised first, as MuJoCo does)."""
    w, x, y, z = np.asarray(quat, dtype=float) / np.linalg.norm(quat)
    return np.array([[1 - 2 * (y * y + z * z), 2 * (x * y - w * z), 2 * (x * z + w * y)],
                     [2 * (x * y + w * z), 1 - 2 * (x * x + z * z), 2 * (y * z - w * x)],
                     [2 * (x * z - w * y), 2 * (y * z + w * x), 1 - 2 * (x * x + y * y)]])


def _transform(pos, quat):
    t = np.eye(4)
    t[:3, :3], t[:3, 3] = _rot(quat), pos
    return t


def _tris(mesh):
    return np.array(finray.triangles(mesh))


# finray_fit's pure helpers on shapes made here, so they run without the 3MF (a fresh clone)

def _wall(centre, radii, h, n, arc_deg=360.0, inward=True):
    """A wall round z, from z 0 to h, through n facets of an ellipse (radii (rx, ry); a circle when equal) about
    centre (x, y), over arc_deg: triangles (2n, 3, 3), their normals toward the axis (a hole's) or away from it (a
    boss's). Neighbouring facets share their corners exactly, so they join edge to edge."""
    k = np.arange(n if arc_deg >= 360.0 else n + 1)
    t = np.radians(arc_deg) * k / n
    ring = list(zip(centre[0] + radii[0] * np.cos(t), centre[1] + radii[1] * np.sin(t)))
    out = []
    for i in range(n):
        (x0, y0), (x1, y1) = ring[i], ring[(i + 1) % len(ring)]
        b0, b1, t0, t1 = (x0, y0, 0.0), (x1, y1, 0.0), (x0, y0, h), (x1, y1, h)
        out += [(b0, t1, b1), (b0, t0, t1)] if inward else [(b0, b1, t1), (b0, t1, t0)]
    return out


def test_bores_on_synthetic_walls(monkeypatch):
    """finray_fit.bores finds a hole's wall that goes right round on a circle, facing its axis: its centre, axis,
    radius and span. A boss (its walls face out), a fillet's quarter arc and an oval hole aren't bores. Along y too,
    the axis given either way round."""
    from cad import finray_fit
    hole = _wall((5.0, -2.0), (1.6, 1.6), 4.0, 24)
    others = (_wall((20.0, 0.0), (3.0, 3.0), 4.0, 24, inward=False) + _wall((-10.0, 0.0), (2.0, 2.0), 4.0, 6, 90.0)
              + _wall((0.0, 15.0), (2.0, 3.0), 4.0, 32))
    to_y = np.array([[1.0, 0.0, 0.0], [0.0, 0.0, 1.0], [0.0, -1.0, 0.0]])     # z onto y, a proper turn
    shapes = {"synthetic plate z": hole + others, "synthetic plate y": [tuple(to_y @ p for p in t) for t in hole]}
    monkeypatch.setattr(finray, "triangles", lambda mesh: shapes[mesh])
    (b,) = finray_fit.bores("synthetic plate z", (0.0, 0.0, 1.0))
    assert b.centre == approx((5.0, -2.0, 2.0), abs=1e-9) and b.axis == approx((0.0, 0.0, 1.0))
    assert b.radius == approx(1.6, abs=1e-9) and b.span == approx((0.0, 4.0), abs=1e-9)
    assert finray_fit._off_axis(np.array((5.0, 1.0, 7.0)), b) == approx(3.0)
    (b,) = finray_fit.bores("synthetic plate y", (0.0, -1.0, 0.0))
    assert b.axis == approx((0.0, 1.0, 0.0)) and b.centre == approx(to_y @ (5.0, -2.0, 2.0), abs=1e-9)
    assert b.radius == approx(1.6, abs=1e-9)


def test_circle_fit_and_axes():
    """finray_fit._circle fits a circle through 2-D points; _positive turns an axis so its largest component is
    positive; _across gives two unit vectors square to an axis and to each other."""
    from cad import finray_fit
    t = np.linspace(0.0, 2 * np.pi, 7, endpoint=False)
    centre, r = finray_fit._circle(np.c_[3.0 + 2.5 * np.cos(t), -1.0 + 2.5 * np.sin(t)])
    assert centre == approx((3.0, -1.0), abs=1e-12) and r == approx(2.5, abs=1e-12)
    assert finray_fit._positive((0.0, -2.0, 0.0)) == approx((0.0, 1.0, 0.0))
    assert finray_fit._positive((-3.0, 1.0, 0.0)) == approx(np.array((3.0, -1.0, 0.0)) / np.sqrt(10))
    for axis in ((1.0, 0.0, 0.0), (0.0, 1.0, 0.0), np.array((1.0, 2.0, -2.0)) / 3):
        b1, b2 = finray_fit._across(np.asarray(axis))
        m = np.column_stack([axis, b1, b2])
        assert m.T @ m == approx(np.eye(3), abs=1e-12)


def test_quat_of_known_turns():
    """finray_fit._quat: a rotation matrix as MuJoCo's quaternion, w >= 0 (and where w is 0, its first non-zero part
    positive): known turns, half turns about each axis (each of its four branches), and seeded random turns back
    through hexapod.arm's matrix."""
    from cad import finray_fit
    from hexapod.arm import _quat_matrix
    c = np.cos(np.pi / 4)
    assert finray_fit._quat(np.eye(3)) == approx((1.0, 0.0, 0.0, 0.0))
    assert finray_fit._quat(np.diag([1.0, -1.0, -1.0])) == approx((0.0, 1.0, 0.0, 0.0))     # half turn about x
    assert finray_fit._quat(np.diag([-1.0, 1.0, -1.0])) == approx((0.0, 0.0, 1.0, 0.0))     # about y (or -y)
    assert finray_fit._quat(np.diag([-1.0, -1.0, 1.0])) == approx((0.0, 0.0, 0.0, 1.0))     # about z
    assert finray_fit._quat(np.array([[0.0, -1.0, 0.0], [1.0, 0.0, 0.0], [0.0, 0.0, 1.0]])) == approx((c, 0, 0, c))
    rng = np.random.default_rng(3)
    turns = [_quat_matrix(q) for q in rng.normal(size=(20, 4))]
    turns += [_quat_matrix((np.cos(1.48), *(np.sin(1.48) * np.eye(3)[i]))) for i in range(3)]   # 170 deg turns
    for r in turns:
        q = finray_fit._quat(r)
        assert q[0] >= 0 and np.linalg.norm(q) == approx(1.0) and _quat_matrix(q) == approx(r, abs=1e-12)


def test_plate_rotation_turns_the_plate_onto_its_jaw():
    """finray_fit.plate_rotation: a proper turn whose z (the plate's tip) is TIP's and whose -x (its ridged edge) is
    FACING's, per jaw; P.FINRAY_PLATE_POSES' quaternions are those turns (plate_poses writes _quat of them; params
    keeps 8 places)."""
    from cad import finray_fit
    for jaw in JAWS:
        r = finray_fit.plate_rotation(jaw)
        assert r.T @ r == approx(np.eye(3), abs=1e-12) and np.linalg.det(r) == approx(1.0)
        assert r[:, 2] == approx(finray_fit.TIP[jaw]) and -r[:, 0] == approx(finray_fit.FACING[jaw])
        for _, quat in P.FINRAY_PLATE_POSES[jaw]:
            assert quat == approx(finray_fit._quat(r), abs=1e-8), jaw


@needs_finray
def test_plate_poses_match_the_holes():
    """FINRAY_PLATE_POSES is what cad.finray_fit measures from the meshes."""
    from cad import finray_fit
    got = finray_fit.plate_poses()
    assert set(got) == set(P.FINRAY_PLATE_POSES) == set(JAWS)
    for jaw in JAWS:
        assert len(got[jaw]) == len(P.FINRAY_PLATE_POSES[jaw]) == 2, jaw
        for (pos, quat), (want_pos, want_quat) in zip(got[jaw], P.FINRAY_PLATE_POSES[jaw]):
            assert pos == approx(want_pos, abs=0.02) and quat == approx(want_quat, abs=1e-6), (
                f"FINRAY_PLATE_POSES[{jaw!r}] is stale: cad.finray_fit.plate_poses() measures {got[jaw]}")


@needs_finray
def test_plate_holes_line_up():
    """At FINRAY_PLATE_POSES each plate's two bolt holes run along two of its jaw's: parallel, the axes within
    0.05 mm."""
    from cad import finray_fit
    plate = finray_fit.plate_holes()
    assert len(plate) == 2
    for jaw in JAWS:
        holes = finray_fit.jaw_holes(jaw)
        assert len(holes) == 2, jaw
        for pos, quat in P.FINRAY_PLATE_POSES[jaw]:
            r, p, matched = _rot(quat), np.array(pos), set()
            for h in plate:
                c, a = r @ h.centre + p, r @ h.axis
                off = [float(np.linalg.norm(np.cross(c - j.centre, j.axis))) for j in holes]   # c off each jaw axis
                k = int(np.argmin(off))
                assert np.linalg.norm(np.cross(a, holes[k].axis)) < 1e-6, (jaw, pos)
                assert off[k] <= 0.05, (jaw, pos, off[k])
                matched.add(k)
            assert matched == {0, 1}, (jaw, pos)


def _slot_gaps(jaw, pos, quat):
    """The plate at (pos, quat) on its jaw: how far its broad faces stand off the nearest jaw faces they look at (mm),
    below it then above it along the jaw's axis that its thickness (local y) runs along, the bolt holes' axis; the jaw
    faces over the plate's footprint across that axis."""
    r, p = _rot(quat), np.array(pos)
    plate = _tris("finray_blade").reshape(-1, 3) @ r.T + p
    k = int(np.argmax(np.abs(r[:, 1])))                      # the jaw's axis along the plate's thickness (local y)
    assert abs(r[k, 1]) == approx(1.0)
    across = [i for i in range(3) if i != k]
    lo, hi = plate[:, k].min(), plate[:, k].max()
    f0, f1 = plate[:, across].min(0), plate[:, across].max(0)
    t = _tris(jaw)
    n = np.cross(t[:, 1] - t[:, 0], t[:, 2] - t[:, 0])
    size = np.linalg.norm(n, axis=1)
    t, n = t[size > 0], n[size > 0] / size[size > 0, None]
    flat = (np.abs(n[:, k]) > 1 - 1e-9) & np.all((t[:, :, across].min(1) < f1) & (t[:, :, across].max(1) > f0), 1)
    at = t[:, 0, k]
    below = at[flat & (n[:, k] > 0) & (at <= lo + 1e-6)]
    above = at[flat & (n[:, k] < 0) & (at >= hi - 1e-6)]
    return float(lo - below.max()), float(above.min() - hi)


@needs_finray
def test_plates_sit_in_the_slots():
    """Each plate shares under 1 mm^3 with its jaw and stands 0.5 mm off the slot's faces on both sides."""
    from cad import arm
    blade = arm._polyhedron(finray.triangles("finray_blade"))
    for jaw in JAWS:
        body = arm._polyhedron(finray.triangles(jaw))
        for pos, quat in P.FINRAY_PLATE_POSES[jaw]:
            r = _rot(quat)
            placed = blade.moved(Location(Plane(origin=pos, x_dir=tuple(r[:, 0]), z_dir=tuple(r[:, 2]))))
            common = placed & body
            overlap = 0.0 if common is None else common.volume
            assert overlap < 1.0, (jaw, pos, overlap)
            gaps = _slot_gaps(jaw, pos, quat)
            assert gaps == approx((0.5, 0.5), abs=0.05), (jaw, pos, gaps)


@needs_finray
def test_ridged_faces_face_each_other():
    """In the gripper body's frame at gripper 0, each plate's ridged edge (its local -x edge) is nearer the other
    finger's plates than its back edge (local +x) is: halfway up the plate, its farthest points either way."""
    v = np.unique(_tris("finray_blade").reshape(-1, 3), axis=0)
    mid = v[np.abs(v[:, 2]) < 3.0]
    edges = np.array([mid[mid[:, 0].argmin()], mid[mid[:, 0].argmax()]])     # ridged, back
    links = {l.name: l for l in so101.links()}
    hinge = _transform(np.array(links["moving_jaw_so101_v1"].pos) * 1000, links["moving_jaw_so101_v1"].quat)
    fingers = {}
    for name, at in (("gripper", np.eye(4)), ("moving_jaw_so101_v1", hinge)):
        fingers[name] = [at @ _transform(np.array(m.pos) * 1000, m.quat)
                         for m in links[name].meshes if m.name == "finray_blade" and not m.collision]
        assert len(fingers[name]) == 2, name
    for name, other in (("gripper", "moving_jaw_so101_v1"), ("moving_jaw_so101_v1", "gripper")):
        them = np.concatenate([v @ t[:3, :3].T + t[:3, 3] for t in fingers[other]])
        for t in fingers[name]:
            ridged, back = edges @ t[:3, :3].T + t[:3, 3]
            near = [float(np.linalg.norm(them - e, axis=1).min()) for e in (ridged, back)]
            assert near[0] < near[1], (name, t[:3, 3].round(2), near)


@needs_finray
def test_tool_point_is_measured():
    """P.FINRAY_TOOL_POS is what cad.finray_fit measures at P.FINRAY_GRIP_DEPTH (spec F4)."""
    from cad import finray_fit
    got = finray_fit.tool_pos_mm(P.FINRAY_GRIP_DEPTH)
    assert got == approx(P.FINRAY_TOOL_POS, abs=0.01), (
        f"P.FINRAY_TOOL_POS is stale: cad.finray_fit.tool_pos_mm({P.FINRAY_GRIP_DEPTH}) measures {got}")


def test_tool_point_on_the_fixed_finger_box():
    """The stored tool point against the fixed finger's box (P.ARM_COLLISION["gripper"][2]: fitted over the same two
    plates, its centre rounded to 0.1 mm and its half sizes out to 0.1, so to 0.15 here): on its inner face, the one
    toward the moving finger (the official site's z, the closing axis), and midway across it along the plates'
    thickness (the site's y) (spec F4). Its depth from the tip is test_tool_point_is_measured's."""
    from hexapod.arm import _quat_matrix
    _, half, centre, quat = P.ARM_COLLISION["gripper"][2]
    site = _quat_matrix(so101.official_site("gripperframe")[2])
    box = _quat_matrix(quat)
    near = np.abs(box.T @ site)                            # [box axis, site axis]
    i, j = int(np.argmax(near[:, 1])), int(np.argmax(near[:, 2]))
    assert i != j, ('P.ARM_COLLISION["gripper"][2] is off: no box axis lies along the site\'s y (the thickness) and '
                    "another along its z (the face): rerun finray_fit.fit_collision()")
    tool = box.T @ (np.array(P.FINRAY_TOOL_POS) - centre)  # in the box's frame
    which = (f'P.FINRAY_TOOL_POS {P.FINRAY_TOOL_POS} or P.ARM_COLLISION["gripper"][2] is off. If '
             "test_collision_fit_is_params fails, the box is: rerun finray_fit.fit_collision(), then tool_pos_mm. "
             "Otherwise the tool point is: test_tool_point_is_measured re-measures it")
    face = tool[j] * np.sign(box[:, j] @ site[:, 2])
    assert face == approx(half[j], abs=0.15), (
        f"the tool point stands {face - half[j]:+.2f} mm off the box's inner face. {which}")
    assert tool[i] == approx(0.0, abs=0.15), (
        f"the tool point stands {tool[i]:+.2f} mm off the box's mid-thickness. {which}")


@needs_finray
def test_tips_clear_the_ground():
    """At every pick pose the lower fingertip clears the ground by ARM_TIP_CLEAR, to 0.1 mm (spec F4): the lower of
    both fingers' plates and their two finger boxes in P.ARM_COLLISION (the sim's contact shapes, whose lowest corner
    sits about 0.3 mm below the plates'), the gripper at the poses' 0."""
    from cad import finray_fit
    c = finray_fit.tip_clearance_mm()
    assert c == approx(P.ARM_TIP_CLEAR, abs=0.1), (
        f"P.FINRAY_GRIP_DEPTH ({P.FINRAY_GRIP_DEPTH}) / P.FINRAY_TOOL_POS are stale: clearance {c:.3f} mm, want "
        f"P.ARM_TIP_CLEAR ({P.ARM_TIP_CLEAR}) to 0.1; rerun the Newton steps in FINRAY_GRIP_DEPTH's comment, then "
        f"tool_pos_mm")


CREST_FACE_MM = 1.0        # spec F6: each finger box's inner face lies within this of its blades' ridge crests


@needs_finray
def test_finger_box_faces_lie_on_the_crests():
    """Each finger's box in P.ARM_COLLISION (the gripper's third, the moving jaw's second) has its inner face, the one
    toward the other finger, on the ridge crests (spec F6): along the finger's length (the crest line's span,
    finray_fit.crest_line), every point of that face over each plate's mid-thickness lies within CREST_FACE_MM of the
    plate's surface (sampled every 0.25 mm)."""
    from cad import finray_fit
    base, tip = finray_fit.crest_line()
    tris = _tris("finray_blade")
    for link, k in (("gripper", 2), ("moving_jaw_so101_v1", 1)):
        _, half, centre, quat = P.ARM_COLLISION[link][k]
        axes, centre = _rot(quat), np.array(centre)
        plates = [m for m in finray_fit.so101_link(link).meshes if m.name == "finray_blade" and m.collision]
        assert len(plates) == 2, link
        for m in plates:
            r, pos = _rot(m.quat), np.array(m.pos) * 1000
            facing = -r[:, 0]                                  # the ridged side, toward the other finger
            f = int(np.argmax(np.abs(axes.T @ facing)))
            normal = axes[:, f] * np.sign(axes[:, f] @ facing)
            ends = [r @ e + pos for e in (base, tip)]          # the crest line, at the plate's mid-thickness
            ends = [e + (half[f] - (e - centre) @ normal) * normal for e in ends]      # onto the face
            n = int(np.ceil(np.linalg.norm(ends[1] - ends[0]) / 0.25)) + 1
            placed = tris @ r.T + pos
            worst = max(float(np.linalg.norm(finray_fit._point_tri(np.broadcast_to(p, (len(placed), 3)), placed) - p,
                                             axis=1).min())
                        for p in np.linspace(ends[0], ends[1], n))
            assert worst <= CREST_FACE_MM, (
                f"P.ARM_COLLISION[{link!r}][{k}]'s inner face stands {worst:.2f} mm off the plate at {pos.round(2)}'s "
                f"ridge crests: rerun finray_fit.fit_collision()")


@needs_finray
def test_collision_fit_is_params():
    """P.ARM_COLLISION's two gripper links' entries are the Fin-Ray fit (finray_fit.fit_collision), to 0.1."""
    from cad import finray_fit
    for link, fit in finray_fit.fit_collision().items():
        have = P.ARM_COLLISION[link]
        assert len(have) == len(fit), f"P.ARM_COLLISION[{link!r}] has {len(have)} entries, the fit {len(fit)}"
        for h, f in zip(have, fit):
            msg = f"P.ARM_COLLISION[{link!r}]: {h} is not the fit {f}: rerun finray_fit.fit_collision()"
            assert h[0] == f[0] == "box", msg
            for a, b in ((h[1], f[1]), (h[2], f[2])):
                assert tuple(a) == approx(tuple(b), abs=0.1), msg
            assert tuple(h[3]) == approx(tuple(f[3]), abs=1e-6), msg


# --- masses (spec F5) ---

@needs_steps
def test_part_masses():
    """The Fin-Ray parts at the designer's profile: the spec's figures, and P.FINRAY_PART_MASSES_G (what the README's
    BOM reads) to 0.05 g."""
    from cad import finray_fit
    got = finray_fit.part_masses_g()
    assert got["finray_fixed_jaw"] == approx(55.5, abs=0.5)
    assert got["finray_moving_jaw"] == approx(14.7, abs=0.3)
    assert got["finray_blade"] == approx(7.9, abs=0.2)
    for name, g in got.items():
        assert g == approx(P.FINRAY_PART_MASSES_G[name], abs=0.05), (
            f"{name}: part_masses_g() is {g:.3f} g; P.FINRAY_PART_MASSES_G has {P.FINRAY_PART_MASSES_G[name]}: re-measure it")


@needs_steps
def test_link_inertials_are_params():
    from cad import finray_fit
    got = finray_fit.link_inertials()
    assert set(got) == set(P.FINRAY_INERTIALS)
    for link, (mass, com, inertia) in P.FINRAY_INERTIALS.items():
        i = got[link]
        msg = f"{link}: link_inertials() is {i}; P.FINRAY_INERTIALS has {(mass, com, inertia)}: re-measure it"
        assert i.mass == approx(mass, abs=1e-6), msg
        assert i.com == approx(com, abs=1e-6), msg
        assert i.inertia == approx(inertia, abs=1e-9), msg
