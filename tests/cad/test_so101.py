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

from cad import params as P, so101, vendor_fetch
from hexapod.cad_props import Inertial

REPO = Path(__file__).resolve().parents[2]
WAVESHARE = "waveshare_mounting_plate_so101_v2"
STOCK_JAWS = ("wrist_roll_follower_so101_v1", "moving_jaw_so101_v1")     # the stock jaws, which no link carries now
GRIPPER_LINKS = ("gripper", "moving_jaw_so101_v1", "jaw_b")              # the twin-jaw gripper's three links


def test_joints_match_the_official_model():
    assert so101.joint_names() == ("shoulder_pan", "shoulder_lift", "elbow_flex", "wrist_flex", "wrist_roll", "gripper")
    pan = next(l for l in so101.links() if l.joint == "shoulder_pan")
    assert pan.range_rad == pytest.approx((-1.9198621771937616, 1.9198621771937634))


def test_arm_mass_above_the_base():
    assert sum(l.inertial.mass for l in so101.official_links() if l.name != "base") == pytest.approx(0.485006, abs=1e-6)
    assert sum(l.inertial.mass for l in so101.links() if l.name != "base") == pytest.approx(
        0.485006 - 0.100006 + P.SHOULDER_INERTIAL[0] + sum(P.TWIN_INERTIALS[n][0] for n in P.TWIN_INERTIALS)
        - 0.087 - 0.012 + P.CAMERA_INERTIAL[0] + P.ARM_REST_INERTIAL[0]
        - 0.286 + sum(i[0] for i in P.STOCK_LINK_INERTIALS.values()), abs=1e-6)
    # the shoulder's parts (SHOULDER_INERTIAL, the 2026-12-10 turntable spec 5.11: the new bracket, the turning parts,
    # the inner rings, their fasteners, the stock holder and the STS3250) for the official 100.006 g, the twin-jaw
    # gripper's three links for the official 87 g and 12 g, the wrist camera's 112.93 g (the camera, its bracket, four
    # screws, two nuts: CAMERA_INERTIAL) and the rest pad's 1.73 g (ARM_REST_INERTIAL, on main's slicer skin since the
    # merge), and the stock links as printed (STOCK_LINK_INERTIALS) for the official 103, 104 and 79 g:
    # 0.485006 - 0.100006 + 0.186995 + (0.091413 + 0.035100 + 0.031552) - 0.099 + 0.112925 + 0.001725
    # - 0.286 + (0.108796 + 0.109865 + 0.080537) = 0.758908 (the palm with the bosses; each jaw with its claw and two
    # M3x35; the camera's plate 5 mm and its bracket ASA since 2026-12-07; the shoulder's parts, the palm and the stock
    # links ASA since 2026-12-28; the 20-tooth gears and jaw A's shoulder since 2026-12-29, was 0.758627)
    assert sum(l.inertial.mass for l in so101.links() if l.name != "base") == pytest.approx(0.758908, abs=1e-6)


def test_shoulder_is_its_parts():
    """The shoulder's inertial is P.SHOULDER_INERTIAL (the 2026-12-10 turntable spec 5.11: its parts, the STS3250
    among them; cad.turntable.shoulder_inertial, test_shoulder_inertial_is_params), not the official model's: no point
    mass on top of it."""
    off = {l.name: l for l in so101.official_links()}
    fit = {l.name: l for l in so101.links()}
    assert fit["shoulder"].inertial == Inertial(*P.SHOULDER_INERTIAL) != off["shoulder"].inertial
    assert not hasattr(P, "ARM_LIFT_SERVO_AT") and not hasattr(so101, "_plus_point_mass")
    # every other official link is the XML's but for the gripper links' meshes (test_gripper_meshes_are_twin), the
    # gripper's range (P.TWIN_GRIPPER_RANGE_DEG), the wrist roll's (P.TWIN_WRIST_ROLL_DEG, ruling S31), the gripper
    # links' inertials (P.TWIN_INERTIALS), the stock links' (P.STOCK_LINK_INERTIALS, test_stock_links) and the rest
    # pad's link's mesh and mass (test_rest_pad_on_its_link); jaw_b isn't in the XML
    assert all(replace(fit[n], meshes=off[n].meshes, range_rad=off[n].range_rad, inertial=off[n].inertial) == off[n]
               for n in off if n != "shoulder")
    assert all(fit[n].inertial == off[n].inertial for n in off
               if n != "shoulder" and n not in P.STOCK_LINK_INERTIALS and n not in P.TWIN_INERTIALS)
    assert fit["moving_jaw_so101_v1"].range_rad == pytest.approx((math.radians(-4.5), math.radians(96.0)), abs=1e-12)
    assert fit["gripper"].range_rad == pytest.approx(tuple(map(math.radians, P.TWIN_WRIST_ROLL_DEG)), abs=1e-12)
    assert fit["gripper"].range_rad != pytest.approx(off["gripper"].range_rad)          # narrowed: not the XML's
    assert P.TWIN_GRIPPER_RANGE_DEG == (-4.5, 96.0)


def test_links_in_official_order_base_first():
    ls = so101.links()
    assert [l.name for l in ls] == ["base", "shoulder", "upper_arm", "lower_arm", "wrist", "gripper",
                                    "moving_jaw_so101_v1"] + ["jaw_b"]
    assert ls[0].parent is None and ls[0].joint is None and ls[0].axis is None
    assert [l.parent for l in ls[1:-1]] == [l.name for l in ls[:-2]]
    assert ls[-1].parent == "gripper"                                       # jaw B, last, on the gripper beside jaw A
    assert all(l.axis == (0.0, 0.0, 1.0) for l in ls[1:])


def test_tool_site():
    """The tool point, `gripperframe`, moved onto the twin jaws' mirror plane between the fingertips (spec G8 of the
    twin-jaw design): on `gripper` at P.TWIN_TOOL_POS, with the official site's orientation. official_site keeps the
    XML's, and every other site is the XML's."""
    body, pos, quat = so101.site("gripperframe")
    assert body == "gripper" and pos == pytest.approx(tuple(v / 1000 for v in P.TWIN_TOOL_POS))
    assert pos == pytest.approx((-0.0005, -0.0001, -0.10196), abs=1e-12)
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
    """The official links' poses (not jaw B's: the XML has no jaw B) at the joint angles q_by_joint."""
    poses = {}
    for l in so101.links():
        if l.mimic is not None:
            continue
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
    """links()' official links (not jaw B's: the XML has no jaw B), at 5 random poses within their ranges, where the
    official XML's MuJoCo model puts them, to 1e-9."""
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
            if l.joint is None or l.mimic is not None:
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
    assert len(so101.links()) == 8
    assert not so101.assets_present() and not so101.steps_present() and not so101.official_steps_present()
    missing = so101.assets_missing()
    assert so101.FETCH in missing and so101.TWIN_FETCH in missing and so101.REST_FETCH in missing


def test_assets_present_needs_the_gripper_meshes(tmp_path, monkeypatch):
    """assets_present() wants every mesh links() names, the twin gripper's STLs too (its claws' among them: no link
    the official ones alone don't do; steps_present() the STEPs and the camera's STLs;
    official_steps_present() the STEPs alone. assets_missing() names the way to get whichever meshes are missing:
    TWIN_FETCH exactly when a gripper_*.stl is missing, FETCH for the official ones."""
    monkeypatch.setattr(so101, "ASSETS_DIR", tmp_path)
    for m in ET.parse(so101.XML_PATH).getroot().iter("mesh"):
        (tmp_path / m.get("file")).write_bytes(b"")
    for name in (*so101.REST_MESHES, *so101.TURNTABLE_MESHES):   # the rest pad's and the turntable's: their own tests
        (tmp_path / f"{name}.stl").write_bytes(b"")
    assert not so101.assets_present() and not so101.steps_present()
    steps = all((so101.STEP_DIR / v).is_file() for v in so101.STEP_FOR_MESH.values())
    assert so101.official_steps_present() == steps                           # the gripper's STLs aren't STEPs
    missing = so101.assets_missing()
    assert so101.TWIN_FETCH in missing and so101.FETCH not in missing
    for name in so101.TWIN_MESHES:
        (tmp_path / f"{name}.stl").write_bytes(b"")
    assert not so101.assets_present() and so101.assets_missing() == (
        f"the wrist camera's STLs aren't in cad/vendor/so101/assets: {so101.CAMERA_FETCH}")    # the camera's, last
    for name in so101.CAMERA_MESHES:
        (tmp_path / f"{name}.stl").write_bytes(b"")
    assert so101.assets_present() and so101.assets_missing() == ""
    assert so101.steps_present() == steps                                    # the STEPs and the camera's STLs
    for stock in STOCK_JAWS:                                                 # no link carries the stock jaws now
        (tmp_path / f"{stock}.stl").unlink()
    assert so101.assets_present()
    for name in so101.TWIN_MESHES:                                           # each gripper_*.stl, one at a time
        (tmp_path / f"{name}.stl").unlink()
        assert so101.assets_missing() == (f"the twin-jaw gripper's STLs aren't in cad/vendor/so101/assets: "
                                          f"{so101.TWIN_FETCH}"), name
        (tmp_path / f"{name}.stl").write_bytes(b"")
    (tmp_path / "upper_arm_so101_v1.stl").unlink()
    missing = so101.assets_missing()
    assert so101.FETCH in missing and so101.TWIN_FETCH not in missing


def test_nothing_reads_the_finray_3mf():                 # K8
    import importlib.util
    assert importlib.util.find_spec("cad.finray") is None and importlib.util.find_spec("cad.finray_fit") is None
    assert not hasattr(so101, "FINRAY_MESHES") and not hasattr(P, "TWIN_PLATE_POSES")
    assert "finray" not in so101.assets_missing().lower()


def _t(pos, quat):
    """A pose (m, MuJoCo quaternion) as a 4x4 transform."""
    w, x, y, z = np.asarray(quat, dtype=float) / np.linalg.norm(quat)
    t = np.eye(4)
    t[:3, :3] = [[1 - 2 * (y * y + z * z), 2 * (x * y - w * z), 2 * (x * z + w * y)],
                 [2 * (x * y + w * z), 1 - 2 * (x * x + z * z), 2 * (y * z - w * x)],
                 [2 * (x * z - w * y), 2 * (y * z + w * x), 1 - 2 * (x * x + y * y)]]
    t[:3, 3] = pos
    return t


def test_gripper_meshes_are_twin():
    """The gripper's three links carry the twin-jaw gripper's meshes (twin_meshes: the palm, jaw A, and jaw B, each jaw
    with its claw); no stock jaw is left on any link, and every other link has the XML's, but the rest pad's link and
    the shoulder (the turntable's: turntable_meshes, test_arm_shoulder_bracket)."""
    ls = {l.name: l for l in so101.links()}
    camera = {n: so101.camera_meshes() if n == "gripper" else () for n in GRIPPER_LINKS}   # the wrist camera's: on gripper
    assert {n: ls[n].meshes for n in GRIPPER_LINKS} == {n: (*m, *camera[n]) for n, m in so101.twin_meshes().items()}
    assert {m.name for n in GRIPPER_LINKS for m in ls[n].meshes} == {
        "sts3215_03a_v1", "gripper_palm", "gripper_jaw_a", "gripper_jaw_b", "gripper_claw", *so101.CAMERA_MESHES}
    assert not any(m.name in STOCK_JAWS for l in so101.links() for m in l.meshes)
    off = {l.name: l for l in so101.official_links()}
    assert all(ls[n].meshes == off[n].meshes for n in off if n not in (*GRIPPER_LINKS, P.ARM_REST_LINK, "shoulder"))
    assert ls["shoulder"].meshes == so101.turntable_meshes()
    assert ls[P.ARM_REST_LINK].meshes == (*off[P.ARM_REST_LINK].meshes, *so101.rest_meshes())   # the pad's, last


def test_claw_mesh_poses_compose():
    """On links(), each claw entry sits at its jaw's stock moving-jaw pose (the XML's, in jaw B's own link for jaw B)
    composed with TWIN_CLAW_POSES (mm there): the jaw's visual entry's claw, then its collision entry's. The palm
    carries none, at the stock follower's poses."""
    off = {l.name: l for l in so101.official_links()}
    ls = {l.name: l for l in so101.links()}
    stock = [m for m in off["moving_jaw_so101_v1"].meshes if m.name == "moving_jaw_so101_v1"]
    for link, jaw in (("moving_jaw_so101_v1", "gripper_jaw_a"), ("jaw_b", "gripper_jaw_b")):
        want = [(_t(m.pos, m.quat) @ _t(np.array(pos) / 1000, quat), m.collision)
                for m in stock for pos, quat in P.TWIN_CLAW_POSES[jaw]]
        got = [(_t(m.pos, m.quat), m.collision) for m in ls[link].meshes if m.name == "gripper_claw"]
        assert len(got) == len(want) == 2, link
        for (g, gc), (w, wc) in zip(got, want):
            assert gc == wc and g == pytest.approx(w, abs=1e-12), link
        assert [(m.pos, m.quat, m.collision) for m in ls[link].meshes if m.name == jaw] == [
            (m.pos, m.quat, m.collision) for m in stock]
    palm = [(m.pos, m.quat, m.collision) for m in ls["gripper"].meshes if m.name == "gripper_palm"]
    assert palm == [(m.pos, m.quat, m.collision) for m in off["gripper"].meshes
                    if m.name == "wrist_roll_follower_so101_v1"] and len(palm) == 2
    assert not any(m.name == "gripper_claw" for m in ls["gripper"].meshes)


def test_gripper_links_carry_the_twin_mass():
    """The three gripper links' inertials are TWIN_INERTIALS: the gripper the STS3215 (55 g), the palm (34.1) and the
    pin stack (2.34); each jaw its jaw (18.3 for A, 14.7 for B), its claw (11.2) and two M3x35 (2.8 each)."""
    by = {l.name: l for l in so101.links()}
    # the gripper link also carries the wrist camera's 112.93 g (test_gripper_mass_adds_the_camera)
    assert by["gripper"].inertial.mass == pytest.approx(0.055 + 0.0340 + 0.00234 + 0.11293, abs=0.002)
    assert by["moving_jaw_so101_v1"].inertial.mass == pytest.approx(0.0183 + 0.0112 + 2 * 0.0028, abs=0.002)
    assert by["jaw_b"].inertial.mass == pytest.approx(0.0149 + 0.0112 + 2 * 0.0028, abs=0.002)
    for name in GRIPPER_LINKS:
        if name != "gripper":       # the gripper link also carries the wrist camera (test_gripper_mass_adds_the_camera)
            assert by[name].inertial == Inertial(*P.TWIN_INERTIALS[name])


def test_gripper_carries_the_camera_meshes():
    """The wrist camera (spec C6 of the 2026-12-03 wrist-camera design) is on the gripper link: the Gemini 336 at
    P.CAMERA_POSE, its bracket at the origin, each once as a visual and once as a collision-class entry (the XML's
    pairs), and on no other link."""
    by = {l.name: l for l in so101.links()}
    pos, quat = P.CAMERA_POSE
    want = {"gemini_336": (tuple(v / 1000 for v in pos), tuple(quat)),
            "wrist_cam_bracket": ((0.0, 0.0, 0.0), (1.0, 0.0, 0.0, 0.0))}
    assert so101.CAMERA_MESHES == tuple(want)
    for name, (at, q) in want.items():
        got = sorted((m.collision, m.pos, m.quat) for m in by["gripper"].meshes if m.name == name)
        assert got == [(False, at, q), (True, at, q)], name
    for l in so101.links():
        if l.name != "gripper":
            assert not any(m.name in so101.CAMERA_MESHES for m in l.meshes), l.name


def test_gripper_mass_adds_the_camera():
    """The gripper link's mass is TWIN_INERTIALS' (the STS3215, the palm with its bosses, the pin stack) plus
    CAMERA_INERTIAL's (the camera, its bracket, four screws and two nuts); its CoM the mass-weighted mean."""
    gripper = next(l for l in so101.links() if l.name == "gripper").inertial
    twin, camera = P.TWIN_INERTIALS["gripper"], P.CAMERA_INERTIAL
    assert gripper.mass == pytest.approx(twin[0] + camera[0], abs=1e-9)
    want = tuple((twin[0] * a + camera[0] * b) / (twin[0] + camera[0]) for a, b in zip(twin[1], camera[1]))
    assert gripper.com == pytest.approx(want, abs=1e-12)
    assert gripper == so101._combine(Inertial(*twin), Inertial(*camera))


def test_combine_is_mass_report_combine():
    """so101._combine (stdlib) is cad.mass_report.combine (numpy): the same total mass, CoM and inertia."""
    from cad import mass_report
    rng = random.Random(0)

    def inertial():
        xx, yy, zz = (rng.uniform(1e-6, 1e-4) for _ in range(3))
        return Inertial(rng.uniform(0.01, 0.2), tuple(rng.uniform(-0.05, 0.05) for _ in range(3)),
                        (xx, yy, zz, *(rng.uniform(-1e-7, 1e-7) for _ in range(3))))

    items = [inertial() for _ in range(3)]
    want = mass_report.combine(items)
    got = so101._combine(so101._combine(items[0], items[1]), items[2])
    assert got.mass == pytest.approx(want.mass, abs=1e-12)
    assert got.com == pytest.approx(want.com, abs=1e-12)
    assert got.inertia == pytest.approx(want.inertia, abs=1e-12)


def test_rest_pad_on_its_link():
    """The rest pad (ruling SR1, S2-2) is on ARM_REST_LINK only: its one STL (both its solids, in the link's frame) at
    the origin with the identity quaternion, once as a visual and once as a collision-class entry, after the XML's.
    The link's mass is the printed link's (P.STOCK_LINK_INERTIALS) plus ARM_REST_INERTIAL's (so101._combine), and its
    collision shapes end with the pad's two boxes."""
    by = {l.name: l for l in so101.links()}
    assert so101.REST_MESHES == ("arm_rest_pad",)
    got = sorted((m.collision, m.pos, m.quat) for m in by[P.ARM_REST_LINK].meshes if m.name == "arm_rest_pad")
    assert got == [(False, (0.0, 0.0, 0.0), (1.0, 0.0, 0.0, 0.0)), (True, (0.0, 0.0, 0.0), (1.0, 0.0, 0.0, 0.0))]
    for l in so101.links():
        if l.name != P.ARM_REST_LINK:
            assert not any(m.name in so101.REST_MESHES for m in l.meshes), l.name
    link, own = by[P.ARM_REST_LINK].inertial, Inertial(*P.STOCK_LINK_INERTIALS[P.ARM_REST_LINK])
    assert link.mass == pytest.approx(own.mass + P.ARM_REST_INERTIAL[0], abs=1e-9)
    assert link == so101._combine(own, Inertial(*P.ARM_REST_INERTIAL))
    assert P.ARM_COLLISION[P.ARM_REST_LINK][-len(P.ARM_REST_COLLISION):] == P.ARM_REST_COLLISION


@pytest.mark.skipif(not so101.assets_present(), reason=so101.assets_missing())
def test_assets_present_needs_the_rest_pad(monkeypatch, tmp_path):
    """Without the rest pad's STL the assets aren't present, and assets_missing names REST_FETCH, once (the SO-101's
    meshes clause leaves it out)."""
    import shutil
    for f in so101.ASSETS_DIR.glob("*.stl"):
        if f.stem not in so101.REST_MESHES:
            shutil.copy(f, tmp_path / f.name)
    monkeypatch.setattr(so101, "ASSETS_DIR", tmp_path)
    assert not so101.assets_present()
    missing = so101.assets_missing()
    assert so101.REST_FETCH in missing and missing.count(so101.REST_FETCH) == 1
    assert so101.FETCH not in missing and so101.CAMERA_FETCH not in missing


@pytest.mark.skipif(not so101.assets_present(), reason=so101.assets_missing())
def test_assets_present_needs_the_camera_meshes(monkeypatch, tmp_path):
    """Without the camera's two STLs the assets aren't present, and assets_missing names CAMERA_FETCH (once: the
    SO-101's meshes clause leaves them out, ruling P7)."""
    import shutil
    for f in so101.ASSETS_DIR.glob("*.stl"):
        if f.stem not in so101.CAMERA_MESHES:
            shutil.copy(f, tmp_path / f.name)
    monkeypatch.setattr(so101, "ASSETS_DIR", tmp_path)
    assert not so101.assets_present()
    missing = so101.assets_missing()
    assert so101.CAMERA_FETCH in missing and missing.count(so101.CAMERA_FETCH) == 1
    assert so101.FETCH not in missing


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
    twin gripper's (-4.5, 96) deg (P.TWIN_GRIPPER_RANGE_DEG) as (-96, 4.5). The inertial and meshes are the ones
    given; links() carries the same link, with jaw B's TWIN_INERTIALS and twin_meshes."""
    moving = next(l for l in so101.links() if l.name == "moving_jaw_so101_v1")
    inertial = Inertial(*P.TWIN_INERTIALS["jaw_b"])
    mesh = so101.Mesh("gripper_jaw_b", (0.0, 0.0, 0.0), (1.0, 0.0, 0.0, 0.0), False)
    link = so101.jaw_b_link(moving, inertial, (mesh,))
    assert (link.name, link.parent, link.joint, link.axis) == ("jaw_b", "gripper", "jaw_b", (0.0, 0.0, 1.0))
    assert link.mimic == ("gripper", -1.0)
    assert link.range_rad == pytest.approx((math.radians(-96.0), math.radians(4.5)), abs=1e-12)
    assert link.pos == pytest.approx((-0.0212, 0.0188, -0.0234), abs=1e-12)
    assert link.quat == (0.707107, 0.707107, -1.85362e-08, 1.85362e-08)
    assert link.inertial == inertial and link.meshes == (mesh,)
    assert so101.jaw_b_link(moving, inertial).meshes == ()
    assert moving.mimic is None and all(l.mimic is None for l in so101.official_links())
    assert next(l for l in so101.links() if l.name == "jaw_b") == so101.jaw_b_link(
        moving, Inertial(*P.TWIN_INERTIALS["jaw_b"]), so101.twin_meshes()["jaw_b"])


def test_joint_names_leave_out_mimic_joints():
    """joint_names() are the servos' joints: jaw B's (a mimic of the gripper's) is on a link, not among them."""
    assert "jaw_b" in [l.joint for l in so101.links()]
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
    mirrors); each jaw's entry followed by its claw at its TWIN_CLAW_POSES composed with it
    (test_claw_mesh_poses_compose). Every entry keeps its stock entry's class."""
    assert so101.TWIN_MESHES == ("gripper_palm", "gripper_jaw_a", "gripper_jaw_b", "gripper_claw")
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
        assert [m.name for m in meshes] == [jaw, "gripper_claw"] * 2, link
        assert [(m.pos, m.quat, m.collision) for m in meshes if m.name == jaw] == [(m.pos, m.quat, m.collision)
                                                                                  for m in stock], link
        want = [(_t(m.pos, m.quat) @ _t(np.array(pos) / 1000, quat), m.collision)
                for m in stock for pos, quat in P.TWIN_CLAW_POSES[jaw]]
        claws = [m for m in meshes if m.name == "gripper_claw"]
        assert [m.collision for m in claws] == [False, True], link
        for m, (w, wc) in zip(claws, want):
            assert m.collision == wc and _t(m.pos, m.quat) == pytest.approx(w, abs=1e-12), link


def test_so101_is_stdlib_only():
    code = ("import cad.so101, sys; "
            "bad = [m for m in ('numpy', 'build123d', 'OCP') if m in sys.modules]; assert not bad, bad")
    r = subprocess.run([sys.executable, "-c", code], cwd=REPO, capture_output=True, text=True)
    assert r.returncode == 0, r.stderr


def test_every_mesh_has_a_step():
    """Every mesh of links() has a STEP but the waveshare plate, the twin gripper's parts (built from the official
    STEPs, cad.parts, and its claw from params), the wrist camera's two (its hull, its bracket), the
    rest pad (cut from the upper arm's STEPs, cad.parts.arm_rest_pad) and the turntable's (the shoulder bracket, cut
    from the stock bracket's STEP, cad.parts.arm_shoulder_bracket, and the turning parts, from params); the stock jaws'
    and the stock bracket's STEPs stay listed (fetched and checked, and the twin parts and the new bracket are cut from
    them), though no link carries them now."""
    meshes = {m.name for l in so101.links() for m in l.meshes}
    assert meshes == ((set(so101.STEP_FOR_MESH) - set(STOCK_JAWS) - {"rotation_pitch_so101_v1"}) | {WAVESHARE}
                      | set(so101.TWIN_MESHES) | set(so101.CAMERA_MESHES) | set(so101.REST_MESHES)
                      | set(so101.TURNTABLE_MESHES))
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
    """With every file the fetch lists in place (vendor_fetch.FILES: the official meshes and STEPs, not the claw's
    or the camera's STLs, which other commands write), it downloads nothing."""
    base = vendor_fetch.SET_DIRS["so101"]
    if not all((base / rel).is_file() for rel, *_ in vendor_fetch.FILES["so101"]):
        pytest.skip(f"the SO-101's fetched files aren't all here: {so101.FETCH}")
    monkeypatch.setattr(vendor_fetch, "_download",
                        lambda *a, **k: pytest.fail("downloaded although every file verifies"))
    assert vendor_fetch.main(["so101"]) == 0
    assert "downloaded 0" in capsys.readouterr().out


def test_wrist_cam_is_the_rgb_lens():
    """so101.wrist_cam (spec C7): on the gripper link, at the RGB lens (CAMERA_RGB_LENS, in the camera frame) put
    through CAMERA_POSE, in m, with CAMERA_POSE's quaternion (the camera's axes: z the view, x right, y down)."""
    body, pos, quat = so101.wrist_cam()
    assert body == "gripper"
    at, q = P.CAMERA_POSE
    turned = so101._qrot(q, tuple(P.CAMERA_RGB_LENS))
    want = tuple((a + b) / 1000 for a, b in zip(turned, at))
    assert pos == pytest.approx(want, abs=1e-9)
    assert quat == pytest.approx(q, abs=1e-12)

