"""The SO-101 data module: the official MJCF parsed with the standard library, and the vendor fetch table."""
import math
import random
import re
import subprocess
import sys
import urllib.error
import xml.etree.ElementTree as ET
from dataclasses import replace
from pathlib import Path

import numpy as np
import pytest

from cad import finray, params as P, so101, vendor_fetch
from hexapod.cad_props import Inertial

REPO = Path(__file__).resolve().parents[2]
WAVESHARE = "waveshare_mounting_plate_so101_v2"
STOCK_JAWS = {"wrist_roll_follower_so101_v1": "finray_fixed_jaw", "moving_jaw_so101_v1": "finray_moving_jaw"}


def test_joints_match_the_official_model():
    assert so101.joint_names() == ("shoulder_pan", "shoulder_lift", "elbow_flex", "wrist_flex", "wrist_roll", "gripper")
    pan = next(l for l in so101.links() if l.joint == "shoulder_pan")
    assert pan.range_rad == pytest.approx((-1.9198621771937616, 1.9198621771937634))


def test_arm_mass_above_the_base():
    assert sum(l.inertial.mass for l in so101.official_links() if l.name != "base") == pytest.approx(0.485006, abs=1e-6)
    assert sum(l.inertial.mass for l in so101.links() if l.name != "base") == pytest.approx(
        0.485006 + 0.0195 + sum(P.FINRAY_INERTIALS[n][0] for n in P.FINRAY_INERTIALS) - 0.087 - 0.012, abs=1e-6)
    # + the STS3250's extra 19.5 g, and the Fin-Ray gripper's two links for the official 87 g and 12 g


def test_shoulder_carries_the_sts3250():
    from cad import mass_report
    off = {l.name: l for l in so101.official_links()}
    fit = {l.name: l for l in so101.links()}
    assert P.ARM_LIFT_SERVO_AT == pytest.approx((-30.4, 0.0, -41.7))
    want = mass_report.combine([off["shoulder"].inertial,
                                Inertial(0.0195, tuple(v / 1000 for v in P.ARM_LIFT_SERVO_AT), (0.0,) * 6)])
    got = fit["shoulder"].inertial
    assert got.mass == pytest.approx(want.mass, abs=1e-12)
    assert got.com == pytest.approx(want.com, abs=1e-12) and got.inertia == pytest.approx(want.inertia, abs=1e-12)
    # every other link is the XML's but for the gripper links' meshes (test_gripper_meshes_are_finray) and the
    # gripper's range (P.FINRAY_GRIPPER_RANGE_DEG) and inertials (P.FINRAY_INERTIALS)
    assert all(replace(fit[n], meshes=off[n].meshes, range_rad=off[n].range_rad, inertial=off[n].inertial) == off[n]
               for n in off if n != "shoulder")
    assert all(fit[n].inertial == off[n].inertial for n in off if n != "shoulder" and n not in P.FINRAY_INERTIALS)
    assert fit["moving_jaw_so101_v1"].range_rad == pytest.approx(tuple(math.radians(d) for d in P.FINRAY_GRIPPER_RANGE_DEG))


def test_links_in_official_order_base_first():
    ls = so101.links()
    assert [l.name for l in ls] == ["base", "shoulder", "upper_arm", "lower_arm", "wrist", "gripper",
                                    "moving_jaw_so101_v1"]
    assert ls[0].parent is None and ls[0].joint is None and ls[0].axis is None
    assert [l.parent for l in ls[1:]] == [l.name for l in ls[:-1]]
    assert all(l.axis == (0.0, 0.0, 1.0) for l in ls[1:])


def test_tool_site():
    """The tool point, `gripperframe`, moved onto the Fin-Ray fixed finger's ridged face (spec F4 of the Fin-Ray
    design): on `gripper` at P.FINRAY_TOOL_POS, with the official site's orientation. official_site keeps the XML's,
    and every other site is the XML's."""
    body, pos, quat = so101.site("gripperframe")
    assert body == "gripper" and pos == pytest.approx(tuple(v / 1000 for v in P.FINRAY_TOOL_POS))
    off_body, off_pos, off_quat = so101.official_site("gripperframe")
    assert off_body == "gripper" and quat == off_quat
    assert off_pos == pytest.approx((-0.0079, -0.000218121, -0.0981274))
    assert so101.site("baseframe") == so101.official_site("baseframe")


def test_collision_meshes_flagged():
    shoulder = next(l for l in so101.links() if l.name == "shoulder")
    assert {(m.name, m.collision) for m in shoulder.meshes} >= {("sts3215_03a_v1", True), ("sts3215_03a_v1", False)}
    base = so101.links()[0]
    assert not any(m.collision for m in base.meshes)


# --- forward kinematics: a stdlib FK from links() against MuJoCo's ---

def _qmul(a, b):
    w1, x1, y1, z1 = a
    w2, x2, y2, z2 = b
    return (w1 * w2 - x1 * x2 - y1 * y2 - z1 * z2, w1 * x2 + x1 * w2 + y1 * z2 - z1 * y2,
            w1 * y2 - x1 * z2 + y1 * w2 + z1 * x2, w1 * z2 + x1 * y2 - y1 * x2 + z1 * w2)


def _qrot(q, v):
    w, x, y, z = q
    u = (x, y, z)
    c1 = (u[1] * v[2] - u[2] * v[1], u[2] * v[0] - u[0] * v[2], u[0] * v[1] - u[1] * v[0])
    t = tuple(2 * c for c in c1)
    c2 = (u[1] * t[2] - u[2] * t[1], u[2] * t[0] - u[0] * t[2], u[0] * t[1] - u[1] * t[0])
    return tuple(v[i] + w * t[i] + c2[i] for i in range(3))


def _unit(q):
    n = math.sqrt(sum(c * c for c in q))
    return tuple(c / n for c in q)


def _fk(q_by_joint):
    poses = {}
    for l in so101.links():
        pos, quat = l.pos, _unit(l.quat)
        if l.parent is None:
            poses[l.name] = (pos, quat)
            continue
        ppos, pquat = poses[l.parent]
        wpos = tuple(a + b for a, b in zip(ppos, _qrot(pquat, pos)))
        wquat = _qmul(pquat, quat)
        if l.joint is not None:
            half = q_by_joint[l.joint] / 2
            axis = l.axis
            wquat = _qmul(wquat, (math.cos(half),) + tuple(math.sin(half) * a for a in axis))
        poses[l.name] = (wpos, wquat)
    return poses


def test_fk_matches_mujoco():
    mujoco = pytest.importorskip("mujoco")
    root = ET.parse(so101.XML_PATH).getroot()
    for parent in root.iter():
        for child in list(parent):
            if child.tag == "asset" or (child.tag == "geom" and child.get("mesh")):
                parent.remove(child)
    model = mujoco.MjModel.from_xml_string(ET.tostring(root, encoding="unicode"))
    data = mujoco.MjData(model)
    rng = random.Random(7)
    for _ in range(5):
        q = {}
        for l in so101.links():
            if l.joint is None:
                continue
            lo, hi = l.range_rad
            q[l.joint] = rng.uniform(lo, hi)
            data.qpos[model.joint(l.joint).qposadr[0]] = q[l.joint]
        mujoco.mj_forward(model, data)
        for name, (pos, quat) in _fk(q).items():
            b = model.body(name).id
            assert pos == pytest.approx(tuple(data.xpos[b]), abs=1e-9), name
            want = tuple(data.xquat[b])
            sign = 1 if sum(a * c for a, c in zip(quat, want)) >= 0 else -1
            assert tuple(sign * c for c in quat) == pytest.approx(want, abs=1e-9), name


def test_parses_without_assets(tmp_path, monkeypatch):
    (tmp_path / "so101_new_calib.xml").write_bytes(so101.XML_PATH.read_bytes())
    monkeypatch.setattr(so101, "XML_PATH", tmp_path / "so101_new_calib.xml")
    monkeypatch.setattr(so101, "ASSETS_DIR", tmp_path / "assets")
    monkeypatch.setattr(so101, "STEP_DIR", tmp_path / "step")
    assert len(so101.links()) == 7
    assert not so101.assets_present() and not so101.steps_present() and not so101.official_steps_present()
    assert so101.FETCH in so101.assets_missing() and finray.FETCH in so101.assets_missing()


def test_assets_present_needs_the_finray_meshes(tmp_path, monkeypatch):
    """assets_present() wants every mesh links() names, the Fin-Ray STLs too (the official ones alone don't do), and
    steps_present() the Fin-Ray STLs besides the STEPs (the CAD builds those parts from them); official_steps_present()
    the STEPs alone. assets_missing() names the fetch for whichever meshes are missing."""
    monkeypatch.setattr(so101, "ASSETS_DIR", tmp_path)
    for m in ET.parse(so101.XML_PATH).getroot().iter("mesh"):
        (tmp_path / m.get("file")).write_bytes(b"")
    assert not so101.assets_present() and not so101.finray_present() and not so101.steps_present()
    steps = all((so101.STEP_DIR / v).is_file() for v in so101.STEP_FOR_MESH.values())
    assert so101.official_steps_present() == steps                           # the Fin-Ray STLs aren't STEPs
    missing = so101.assets_missing()
    assert finray.FETCH in missing and so101.FETCH not in missing
    for name in so101.FINRAY_MESHES:
        (tmp_path / f"{name}.stl").write_bytes(b"")
    assert so101.finray_present() and so101.assets_present() and so101.assets_missing() == ""
    assert so101.steps_present() == steps
    (tmp_path / "wrist_roll_follower_so101_v1.stl").unlink()                  # no link carries the stock jaws now
    assert so101.assets_present()
    (tmp_path / "upper_arm_so101_v1.stl").unlink()
    assert so101.FETCH in so101.assets_missing() and finray.FETCH not in so101.assets_missing()


def _t(pos, quat):
    """A pose (m, MuJoCo quaternion) as a 4x4 transform."""
    w, x, y, z = np.asarray(quat, dtype=float) / np.linalg.norm(quat)
    t = np.eye(4)
    t[:3, :3] = [[1 - 2 * (y * y + z * z), 2 * (x * y - w * z), 2 * (x * z + w * y)],
                 [2 * (x * y + w * z), 1 - 2 * (x * x + z * z), 2 * (y * z - w * x)],
                 [2 * (x * z - w * y), 2 * (y * z + w * x), 1 - 2 * (x * x + y * y)]]
    t[:3, 3] = pos
    return t


def test_gripper_meshes_are_finray():
    """The gripper's fixed jaw and the moving jaw are the Fin-Ray jaws, each with two blade plates (visual and
    collision, as the XML gives the jaws); no stock jaw is left in any link."""
    assert so101.FINRAY_MESHES == ("finray_fixed_jaw", "finray_moving_jaw", "finray_blade")
    ls = {l.name: l for l in so101.links()}
    for link, want in (("gripper", {"sts3215_03a_v1", "finray_fixed_jaw", "finray_blade"}),
                       ("moving_jaw_so101_v1", {"finray_moving_jaw", "finray_blade"})):
        meshes = ls[link].meshes
        assert {m.name for m in meshes} == want, link
        assert sorted(m.collision for m in meshes if m.name == "finray_blade") == [False, False, True, True], link
    assert not any(m.name in STOCK_JAWS for l in so101.links() for m in l.meshes)
    off = {l.name: l for l in so101.official_links()}
    assert all(ls[n].meshes == off[n].meshes for n in off if n not in ("gripper", "moving_jaw_so101_v1"))


def test_plate_mesh_poses_compose():
    """Each blade entry sits at its jaw's XML pose composed with FINRAY_PLATE_POSES (mm there): the jaw's visual entry's
    plates, then its collision entry's."""
    off = {l.name: l for l in so101.official_links()}
    for link, (stock, jaw) in zip(("gripper", "moving_jaw_so101_v1"), STOCK_JAWS.items()):
        want = [(_t(m.pos, m.quat) @ _t(np.array(pos) / 1000, quat), m.collision)
                for m in off[link].meshes if m.name == stock for pos, quat in P.FINRAY_PLATE_POSES[jaw]]
        got = [(_t(m.pos, m.quat), m.collision)
               for m in next(l for l in so101.links() if l.name == link).meshes if m.name == "finray_blade"]
        assert len(got) == len(want) == 4, link
        for (g, gc), (w, wc) in zip(got, want):
            assert gc == wc and g == pytest.approx(w, abs=1e-12), link
        jaws = [m for m in next(l for l in so101.links() if l.name == link).meshes if m.name == jaw]
        assert [(m.pos, m.quat, m.collision) for m in jaws] == [(m.pos, m.quat, m.collision)
                                                              for m in off[link].meshes if m.name == stock]


def test_gripper_links_carry_the_finray_mass():
    by = {l.name: l for l in so101.links()}
    assert by["gripper"].inertial.mass == pytest.approx(0.055 + 0.0555 + 2 * 0.0079 + 4 * 0.0016, abs=0.002)
    assert by["moving_jaw_so101_v1"].inertial.mass == pytest.approx(0.0147 + 2 * 0.0079 + 4 * 0.0016, abs=0.002)
    for name in ("gripper", "moving_jaw_so101_v1"):
        assert by[name].inertial == Inertial(*P.FINRAY_INERTIALS[name])


def test_jaw_b_pose_mirrors_the_moving_jaw():
    """jaw_b's link (the twin-jaw gripper's jaw B, its spec G1, R6) sits 2 TWIN_PITCH_R along -x from the official
    moving jaw's, turned as it is."""
    assert so101.JAW_B == "jaw_b" and P.TWIN_PITCH_R == 20.7
    mj = next(l for l in so101.official_links() if l.name == "moving_jaw_so101_v1")
    # The official moving jaw: pos (0.0202, 0.0188, -0.0234) m, quat (0.707107, 0.707107, -1.85362e-08, 1.85362e-08).
    # jaw B's x: 0.0202 - 2 * 20.7 / 1000 = 0.0202 - 0.0414 = -0.0212; y, z and the quat are the moving jaw's.
    pos, quat = so101.jaw_b_pose()
    assert pos == pytest.approx((-0.0212, 0.0188, -0.0234), abs=1e-12)
    assert quat == mj.quat == (0.707107, 0.707107, -1.85362e-08, 1.85362e-08)


def test_jaw_b_link():
    """jaw B's link (spec G1, ruling R6) from the fitted moving jaw: on the gripper at jaw_b_pose, its own joint JAW_B
    about the moving jaw's axis, following the gripper joint at -1, so its range is the moving jaw's mirrored: the
    Fin-Ray's (-16.5, 100) deg (P.FINRAY_GRIPPER_RANGE_DEG) as (-100, 16.5). The inertial and meshes are the ones
    given."""
    moving = next(l for l in so101.links() if l.name == "moving_jaw_so101_v1")
    inertial = Inertial(*P.TWIN_INERTIALS["jaw_b"])
    mesh = so101.Mesh("gripper_jaw_b", (0.0, 0.0, 0.0), (1.0, 0.0, 0.0, 0.0), False)
    link = so101.jaw_b_link(moving, inertial, (mesh,))
    assert (link.name, link.parent, link.joint, link.axis) == ("jaw_b", "gripper", "jaw_b", (0.0, 0.0, 1.0))
    assert link.mimic == ("gripper", -1.0)
    assert link.range_rad == pytest.approx((math.radians(-100.0), math.radians(16.5)), abs=1e-12)
    assert link.pos == pytest.approx((-0.0212, 0.0188, -0.0234), abs=1e-12)
    assert link.quat == (0.707107, 0.707107, -1.85362e-08, 1.85362e-08)
    assert link.inertial == inertial and link.meshes == (mesh,)
    assert so101.jaw_b_link(moving, inertial).meshes == ()
    assert moving.mimic is None and all(l.mimic is None for l in so101.official_links())


def test_joint_names_leave_out_mimic_joints(jaw_b_link):
    """joint_names() are the servos' joints: jaw B's (a mimic of the gripper's) is on a link, not among them."""
    assert jaw_b_link.joint in [l.joint for l in so101.links()]
    assert so101.joint_names() == ("shoulder_pan", "shoulder_lift", "elbow_flex", "wrist_flex", "wrist_roll", "gripper")


def test_twin_lookups_name_a_missing_link(monkeypatch):
    """jaw_b_pose and twin_meshes read the official moving jaw's link: without it, a ValueError that names it."""
    real = so101.official_links()
    monkeypatch.setattr(so101, "official_links", lambda: tuple(l for l in real if l.name != "moving_jaw_so101_v1"))
    for lookup in (so101.jaw_b_pose, so101.twin_meshes):
        with pytest.raises(ValueError, match="no link 'moving_jaw_so101_v1'"):
            lookup()


def test_twin_meshes():
    """The twin-jaw gripper's meshes on its three links (spec G1, G4): the palm where the stock follower is, jaw A where
    the stock moving jaw is, and jaw B at that same mesh pose in its own link (so101.JAW_B, whose frame jaw_b_pose
    mirrors); each jaw's entry followed by its two blades at its TWIN_PLATE_POSES composed with it, as the Fin-Ray jaws'
    (test_plate_mesh_poses_compose). Every entry keeps its stock entry's class."""
    assert so101.TWIN_MESHES == ("gripper_palm", "gripper_jaw_a", "gripper_jaw_b")
    assert so101.TWIN_FETCH.startswith("run python -m cad.twin_jaw")
    got = so101.twin_meshes()
    assert list(got) == ["gripper", "moving_jaw_so101_v1", "jaw_b"]
    off = {l.name: l for l in so101.official_links()}
    assert [m.name for m in got["gripper"]] == ["sts3215_03a_v1"] * 2 + ["gripper_palm"] * 2
    assert [(m.pos, m.quat, m.collision) for m in got["gripper"]] == [(m.pos, m.quat, m.collision)
                                                                     for m in off["gripper"].meshes]
    stock = [m for m in off["moving_jaw_so101_v1"].meshes if m.name == "moving_jaw_so101_v1"]
    assert len(stock) == 2
    for link, jaw in (("moving_jaw_so101_v1", "gripper_jaw_a"), (so101.JAW_B, "gripper_jaw_b")):
        meshes = got[link]
        assert [m.name for m in meshes] == [jaw, "finray_blade", "finray_blade"] * 2, link
        assert [(m.pos, m.quat, m.collision) for m in meshes if m.name == jaw] == [(m.pos, m.quat, m.collision)
                                                                                  for m in stock], link
        want = [(_t(m.pos, m.quat) @ _t(np.array(pos) / 1000, quat), m.collision)
                for m in stock for pos, quat in P.TWIN_PLATE_POSES[jaw]]
        blades = [m for m in meshes if m.name == "finray_blade"]
        assert [m.collision for m in blades] == [False, False, True, True], link
        for m, (w, wc) in zip(blades, want):
            assert m.collision == wc and _t(m.pos, m.quat) == pytest.approx(w, abs=1e-12), link


def test_so101_is_stdlib_only():
    code = ("import cad.so101, sys; "
            "bad = [m for m in ('numpy', 'build123d', 'OCP') if m in sys.modules]; assert not bad, bad")
    r = subprocess.run([sys.executable, "-c", code], cwd=REPO, capture_output=True, text=True)
    assert r.returncode == 0, r.stderr


def test_every_mesh_has_a_step():
    """Every mesh of links() has a STEP but the waveshare plate and the Fin-Ray parts (solids from their meshes); the
    stock jaws' STEPs stay listed (still fetched and checked), though no link carries them now."""
    meshes = {m.name for l in so101.links() for m in l.meshes}
    assert meshes == (set(so101.STEP_FOR_MESH) - set(STOCK_JAWS)) | {WAVESHARE} | set(so101.FINRAY_MESHES)
    steps = {v for k, v in so101.STEP_FOR_MESH.items() if not k.startswith("sts3215")}
    assert len(steps) == 10 == len({v for v in steps})
    # every value resolves from STEP_DIR when the files are here (the STS3215 ones to cad/vendor/STS3215_03a.step)
    if so101.official_steps_present():
        assert all((so101.STEP_DIR / v).resolve().exists() for v in so101.STEP_FOR_MESH.values())


def test_fetch_table_lists_every_mesh_and_step():
    rows = vendor_fetch.FILES["so101"]
    assert len(rows) == 23
    rels = {r[0] for r in rows}
    xml_meshes = {m.get("file") for m in ET.parse(so101.XML_PATH).getroot().iter("mesh")}
    assert {f"assets/{f}" for f in xml_meshes} <= rels
    assert sum(r.startswith("step/") for r in rels) == 10
    for rel, url, size, sha in rows:
        assert url.startswith("https://raw.githubusercontent.com/TheRobotStudio/SO-ARM100/main/")
        assert size > 0 and re.fullmatch(r"[0-9a-f]{64}", sha)


def test_fetch_reports_a_network_error_per_file(capsys, monkeypatch, tmp_path):
    """A download that raises URLError counts as that file's failure with a one-line message, not a traceback; every
    file is tried and the exit code is 1. (An empty directory stands in for cad/vendor/so101; nothing is fetched.)"""
    def boom(url):
        raise urllib.error.URLError("no route to host")
    monkeypatch.setitem(vendor_fetch.SET_DIRS, "so101", tmp_path)
    monkeypatch.setattr(vendor_fetch, "_download", boom)
    n = len(vendor_fetch.FILES["so101"])
    assert vendor_fetch.fetch("so101") == (0, 0, [r[0] for r in vendor_fetch.FILES["so101"]])
    assert vendor_fetch.main(["so101"]) == 1
    cap = capsys.readouterr()
    assert f"downloaded 0, failed {n}" in cap.out
    assert cap.err.count("could not download") == 2 * n and "no route to host" in cap.err
    assert list(tmp_path.iterdir()) == []


def test_fetch_is_a_no_op_when_everything_verifies(capsys, monkeypatch):
    """With every file the fetch lists in place (vendor_fetch.FILES: the official meshes and STEPs, not the Fin-Ray
    STLs, which come from the user's 3MF), it downloads nothing."""
    base = vendor_fetch.SET_DIRS["so101"]
    if not all((base / rel).is_file() for rel, *_ in vendor_fetch.FILES["so101"]):
        pytest.skip(f"the SO-101's fetched files aren't all here: {so101.FETCH}")
    monkeypatch.setattr(vendor_fetch, "_download",
                        lambda *a, **k: pytest.fail("downloaded although every file verifies"))
    assert vendor_fetch.main(["so101"]) == 0
    assert "downloaded 0" in capsys.readouterr().out
