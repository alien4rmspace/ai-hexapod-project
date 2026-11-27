"""Task 16: the URDF from the CAD, and the MJCF MuJoCo compiles from it."""
import struct
import xml.etree.ElementTree as ET

import numpy as np
import pytest

mujoco = pytest.importorskip("mujoco")

from build123d import Compound, Location  # noqa: E402
from OCP.BRep import BRep_Tool  # noqa: E402
from OCP.TopLoc import TopLoc_Location  # noqa: E402

from cad import assembly, body, checks, leg, mass_report, urdf  # noqa: E402
from cad import params as P  # noqa: E402
from cad.stances import STANCES  # noqa: E402
from cad.urdf import COLLISION_TOL, VISUAL_TOL, write_mjcf, write_urdf  # noqa: E402
from hexapod.cad_props import Inertial  # noqa: E402
from hexapod.config import JOINT_NAMES, LEG_NAMES, RobotConfig, leg_mounts  # noqa: E402
from hexapod.kinematics import leg_fk, leg_to_body  # noqa: E402

CFG = RobotConfig(mass_props=None)
# The brief's test had the tibia at -70 .. 70 (the knee from 20); R26 raised the knee to 28, so the limits come from
# params: the tibia is the knee less 90.
RANGES_DEG = {"coxa": P.COXA_RANGE_DEG, "femur": P.FEMUR_RANGE_DEG,
              "tibia": (P.KNEE_RANGE_DEG[0] - 90.0, P.KNEE_RANGE_DEG[1] - 90.0)}
FOOT_MM = P.TIBIA_LEN - P.FOOT_R          # knee axis -> foot centre, down the tibia


@pytest.fixture(scope="module")
def urdf_path(tmp_path_factory):
    return write_urdf(tmp_path_factory.mktemp("urdf"))


@pytest.fixture(scope="module")
def model(urdf_path):
    return mujoco.MjModel.from_xml_path(str(urdf_path))


@pytest.fixture(scope="module")
def mjcf_path(urdf_path):
    return write_mjcf(urdf_path)


@pytest.fixture(scope="module")
def mjcf(mjcf_path):
    return mujoco.MjModel.from_xml_path(str(mjcf_path))


def _pose(model, angles_deg: dict[str, tuple[float, float, float]]):
    data = mujoco.MjData(model)
    for n, a in angles_deg.items():
        for j, v in zip(JOINT_NAMES, np.radians(a)):
            data.qpos[model.joint(f"{n}_{j}").qposadr[0]] = v
    mujoco.mj_kinematics(model, data)
    return data


# --- the brief's tests ---

def test_joints_and_limits(model):
    """18 hinges, every one limited to params' range (R26: derived, not the brief's -70 .. 70 for the tibia)."""
    assert model.njnt == 18
    for n in LEG_NAMES:
        for j in JOINT_NAMES:
            jnt = model.joint(f"{n}_{j}")
            assert jnt.type[0] == mujoco.mjtJoint.mjJNT_HINGE
            assert model.jnt_limited[jnt.id]
            assert jnt.range == pytest.approx(np.radians(RANGES_DEG[j]))
            assert jnt.range == pytest.approx(np.radians(CFG.joint_ranges_deg()[JOINT_NAMES.index(j)]))


def test_mass_matches_report(model):
    """The URDF's mass is this CAD's (mass_report.properties), as urdf.check compares it: the committed JSON's equals it
    only with the vendor STEPs it was written from (a clone without the gitignored STEPs builds boxes)."""
    assert model.body_mass.sum() == pytest.approx(mass_report.properties().total_mass, abs=1e-6)


def test_feet_at_walk_stance(model):
    a = STANCES["walk"].sim_angles_deg()
    data = _pose(model, {n: a for n in LEG_NAMES})
    for m in leg_mounts(CFG):
        want = leg_to_body(leg_fk(np.radians(a), CFG), m)
        assert data.body(f"{m.name}_foot").xpos == pytest.approx(want, abs=0.5e-3), m.name


def test_mjcf_written(urdf_path, mjcf_path, mjcf):
    """MuJoCo's own XML of the URDF loads beside it (its meshes found: one per file the URDF names) and excludes the
    base_link-coxa contacts (R44); mj_saveLastXML writes 6 significant digits, so the mass holds to that."""
    assert mjcf_path == urdf_path.parent / "hexapod_cad.xml"
    files = {m.get("filename") for m in ET.parse(urdf_path).getroot().iter("mesh")}
    assert mjcf.nu == 0 and mjcf.njnt == 18 and mjcf.nmesh == len(files)
    assert mjcf.body_mass.sum() == pytest.approx(mass_report.properties().total_mass, rel=1e-5)
    excluded = {tuple(sorted(mjcf.body(b).name for b in divmod(int(x), 1 << 16))) for x in mjcf.exclude_signature}
    assert excluded == {tuple(sorted(("base_link", f"{n}_coxa"))) for n in LEG_NAMES}


# --- joints ---

def test_effort_and_velocity(urdf_path, model):
    """Each joint's effort is its servo's stall torque and its velocity the no-load speed (hexapod.config); MuJoCo
    keeps the effort as the joint's actuator force range."""
    joints = {j.get("name"): j for j in ET.parse(urdf_path).getroot().iter("joint")}
    for n in LEG_NAMES:
        for j, servo in zip(JOINT_NAMES, CFG.servos()):
            lim = joints[f"{n}_{j}"].find("limit")
            assert joints[f"{n}_{j}"].get("type") == "revolute"
            assert float(lim.get("effort")) == pytest.approx(servo.stall_torque)
            assert float(lim.get("velocity")) == pytest.approx(servo.no_load_speed)
            assert model.jnt_actfrcrange[model.joint(f"{n}_{j}").id] == pytest.approx(
                [-servo.stall_torque, servo.stall_torque])


def test_joint_frames(model):
    """The coxa about z at the leg mount (hip xy, turned by its yaw), the femur and tibia about -y at (COXA_LEN, 0, 0)
    and (FEMUR_LEN, 0, 0), the foot fixed TIBIA_LEN - FOOT_R down the tibia; each joint on its body's origin."""
    for m in leg_mounts(CFG):
        yaw = np.array([np.cos(m.yaw / 2), 0, 0, np.sin(m.yaw / 2)])
        frames = {"coxa": ((*m.hip_xy, 0.0), yaw), "femur": ((P.COXA_LEN / 1000, 0, 0), (1, 0, 0, 0)),
                  "tibia": ((P.FEMUR_LEN / 1000, 0, 0), (1, 0, 0, 0)), "foot": ((0, 0, -FOOT_MM / 1000), (1, 0, 0, 0))}
        for link, (pos, quat) in frames.items():
            b = model.body(f"{m.name}_{link}")
            assert b.pos == pytest.approx(pos, abs=1e-12) and b.quat == pytest.approx(quat, abs=1e-9)
        for j, axis in zip(JOINT_NAMES, ((0, 0, 1), (0, -1, 0), (0, -1, 0))):
            jnt = model.joint(f"{m.name}_{j}")
            assert jnt.axis == pytest.approx(axis) and jnt.pos == pytest.approx((0, 0, 0))
            assert model.body(jnt.bodyid[0]).name == f"{m.name}_{j}"
        assert model.body(f"{m.name}_foot").jntnum[0] == 0


def test_link_frames_match_the_cad(model):
    """Every link body sits where the CAD puts its link frame (cad.assembly.link_location), each leg at its own coxa
    angle off the walk stance: the meshes and inertials, built in the CAD's link frames, ride with the joints."""
    coxa = dict(zip(LEG_NAMES, (30.0, -20.0, 10.0, -30.0, 20.0, -10.0)))
    angles = {n: assembly.leg_angles("walk", coxa[n]) for n in LEG_NAMES}
    data = _pose(model, angles)
    for n in LEG_NAMES:
        for link in leg.LINKS:
            t = assembly.link_location(n, link, angles[n]).wrapped.Transformation()
            pos = [t.Value(i, 4) / 1000 for i in (1, 2, 3)]
            rot = np.array([[t.Value(i, k) for k in (1, 2, 3)] for i in (1, 2, 3)])
            b = data.body(f"{n}_{link}")
            assert b.xpos == pytest.approx(pos, abs=1e-9) and b.xmat.reshape(3, 3) == pytest.approx(rot, abs=1e-9)


# --- inertials ---

def _inertial(model, name: str) -> Inertial:
    """A body's inertial from MuJoCo (principal axes and moments) as the full tensor in the body frame."""
    b = model.body(name)
    r = np.zeros(9)
    mujoco.mju_quat2Mat(r, b.iquat)
    r = r.reshape(3, 3)
    t = r @ np.diag(b.inertia) @ r.T
    return Inertial(float(b.mass[0]), tuple(b.ipos), (t[0, 0], t[1, 1], t[2, 2], t[0, 1], t[0, 2], t[1, 2]))


def _assert_same(a: Inertial, b: Inertial) -> None:
    assert a.mass == pytest.approx(b.mass, rel=1e-9)
    assert a.com == pytest.approx(b.com, abs=1e-9)
    assert a.inertia == pytest.approx(b.inertia, rel=1e-6, abs=1e-12)


def test_inertials_match_the_report(model):
    """Each body's mass, CoM and full inertia tensor (its products' signs too) are mass_report's link inertials; the
    tibia's is split between the tibia and the foot (its foot cap), which together are mass_report's tibia."""
    li = mass_report.link_inertials()
    _assert_same(_inertial(model, "base_link"), li["torso"])
    for n in LEG_NAMES:
        _assert_same(_inertial(model, f"{n}_coxa"), li["coxa"])
        _assert_same(_inertial(model, f"{n}_femur"), li["femur"])
        tibia, foot = _inertial(model, f"{n}_tibia"), _inertial(model, f"{n}_foot")
        shift = model.body(f"{n}_foot").pos
        _assert_same(mass_report.combine([tibia, Inertial(foot.mass, tuple(np.add(foot.com, shift)), foot.inertia)]),
                     li["tibia"])
    cap = dict(leg.link_solids()["tibia"])["foot_cap"]
    assert _inertial(model, "LF_foot").mass == pytest.approx(
        mass_report.solid_inertial(cap, mass_report._density("foot_cap")).mass, rel=1e-9)


# --- geometry ---

def test_foot_sphere(model):
    """The foot's one collision geom is a FOOT_R sphere on its body's origin (the foot centre)."""
    for n in LEG_NAMES:
        b = model.body(f"{n}_foot")
        spheres = [g for g in range(model.ngeom) if model.geom_bodyid[g] == b.id
                   and model.geom_type[g] == mujoco.mjtGeom.mjGEOM_SPHERE]
        assert len(spheres) == 1
        g = model.geom(spheres[0])
        assert g.size[0] == pytest.approx(P.FOOT_R / 1000) and g.pos == pytest.approx((0, 0, 0), abs=1e-12)
        assert g.contype[0] or g.conaffinity[0]


def _stl(path) -> tuple[np.ndarray, np.ndarray, int]:
    """A binary STL's vertex bounding box (min, max; its own units) and triangle count."""
    data = path.read_bytes()
    n = struct.unpack_from("<I", data, 80)[0]
    assert len(data) == 84 + 50 * n
    rec = np.dtype([("normal", "<f4", 3), ("v", "<f4", (3, 3)), ("attr", "<u2")])
    v = np.frombuffer(data, dtype=rec, count=n, offset=84)["v"].reshape(-1, 3).astype(float)
    return v.min(axis=0), v.max(axis=0), n


def _cad_solids() -> dict:
    """Each mesh's solids from the CAD, in its link frame (mm): the foot cap in the foot frame."""
    ls = leg.link_solids()
    return {"base_link": [s for _, s, _ in body.body_solids()], "coxa": [s for _, s in ls["coxa"]],
            "femur": [s for _, s in ls["femur"]], "tibia": [s for label, s in ls["tibia"] if label != "foot_cap"],
            "foot": [s.moved(Location((0, 0, FOOT_MM))) for label, s in ls["tibia"] if label == "foot_cap"]}


def _box(solids) -> tuple[np.ndarray, np.ndarray]:
    box = Compound(solids).bounding_box()
    return np.array(tuple(box.min)), np.array(tuple(box.max))


def _spans(mesh: tuple[np.ndarray, np.ndarray], box: tuple[np.ndarray, np.ndarray], tol: float) -> bool:
    """A mesh's box (min, max) lies inside the solids' box and within tol of it (its nodes lie on the surface)."""
    (mlo, mhi), (lo, hi) = mesh, box
    return bool(np.all(mlo >= lo - 1e-3) and np.all(mlo <= lo + tol + 1e-3)
                and np.all(mhi <= hi + 1e-3) and np.all(mhi >= hi - tol - 1e-3))


def test_meshes_are_the_cad_in_link_frames(urdf_path):
    """Every mesh (STL in mm, scale 0.001) spans its solids' bounding box in its link frame, to within its deflection:
    each visual mesh the CAD's link, each collision mesh its collision_solids entry, the coxa's, femur's and tibia's
    their links again, and base_link's pieces together the whole body. The meshes folder holds just these."""
    meshes = {}
    for link in ET.parse(urdf_path).getroot().iter("link"):
        for use in ("visual", "collision"):
            for el in link.iter(use):
                mesh = el.find("geometry/mesh")
                if mesh is not None:
                    assert mesh.get("scale") == "0.001 0.001 0.001"
                    meshes[mesh.get("filename")] = use
    pieces = [f"base_link_{p}" for p in urdf.base_collision_pieces()]
    want = ({f"meshes/{link}_visual.stl": "visual" for link in ("base_link", "coxa", "femur", "tibia", "foot")}
            | {f"meshes/{name}_collision.stl": "collision" for name in (*pieces, "coxa", "femur", "tibia")})
    assert meshes == want
    assert {p.name for p in (urdf_path.parent / "meshes").iterdir()} == {f.split("/")[1] for f in want}
    stl = {f: _stl(urdf_path.parent / f) for f in want}
    tol = {"visual": VISUAL_TOL[0], "collision": COLLISION_TOL[0]}
    cad = _cad_solids()
    for link, solids in cad.items():
        assert _spans(stl[f"meshes/{link}_visual.stl"][:2], _box(solids), tol["visual"]), link
    for name, solids in urdf.collision_solids().items():
        assert _spans(stl[f"meshes/{name}_collision.stl"][:2], _box(solids), tol["collision"]), name
        if name in cad:
            assert _spans(stl[f"meshes/{name}_collision.stl"][:2], _box(cad[name]), tol["collision"]), name
            assert stl[f"meshes/{name}_collision.stl"][2] < stl[f"meshes/{name}_visual.stl"][2]
    base = (np.min([stl[f"meshes/{p}_collision.stl"][0] for p in pieces], axis=0),
            np.max([stl[f"meshes/{p}_collision.stl"][1] for p in pieces], axis=0))
    assert _spans(base, _box(cad["base_link"]), tol["collision"])


def _area(p: np.ndarray) -> float:
    return float(sum(p[i - 1][0] * p[i][1] - p[i][0] * p[i - 1][1] for i in range(len(p))) / 2)


def _convex(p: np.ndarray) -> bool:
    n = len(p)
    return all((p[i] - p[i - 1])[0] * (p[(i + 1) % n] - p[i])[1] - (p[i] - p[i - 1])[1] * (p[(i + 1) % n] - p[i])[0]
               >= -1e-9 for i in range(n))


def test_convex_polygons():
    """A comb (three teeth on a bar, four reflex corners) splits into convex polygons with the same area."""
    comb = np.array([(0, 0), (50, 0), (50, 30), (40, 30), (40, 10), (30, 10), (30, 30), (20, 30), (20, 10), (10, 10),
                     (10, 30), (0, 30)], dtype=float)
    pieces = urdf.convex_polygons(comb)
    assert all(_convex(p) for p in pieces) and 2 <= len(pieces) <= 5
    assert sum(_area(p) for p in pieces) == pytest.approx(_area(comb)) == 50 * 10 + 3 * 10 * 20


def test_plates_tiled_by_convex_prisms():
    """base_link's plate pieces are prisms over convex polygons that tile the plates' outline (cad.body.plate_outline,
    its nose arcs as chords just inside) and span the plates' depth."""
    outline = urdf.outline_polygon()
    tiles = urdf.convex_polygons(outline)
    assert all(_convex(t) for t in tiles)
    assert sum(_area(t) for t in tiles) == pytest.approx(_area(outline), rel=1e-12)
    assert _area(outline) == pytest.approx(body.plate_outline().area, rel=1e-3)
    prisms = {k: v for k, v in urdf.base_collision_pieces().items() if k.startswith("plates_")}
    assert len(prisms) == len(tiles)
    plates = [s.bounding_box() for label, s, _ in body.body_solids() if label in ("body_bottom", "body_top")]
    (lo, hi) = _box([s for (s,) in prisms.values()])
    assert lo[2] == pytest.approx(min(b.min.Z for b in plates)) and hi[2] == pytest.approx(max(b.max.Z for b in plates))
    assert all(lo[0] - 1e-6 <= b.min.X and b.max.X <= hi[0] + 1e-6 and lo[1] - 1e-6 <= b.min.Y
               and b.max.Y <= hi[1] + 1e-6 for b in plates)


def _contact_poses() -> dict[str, tuple[float, float, float] | None]:
    """R44's poses, every leg alike: qpos 0; each stance; its stride extremes (cad.checks); femur and knee at both range
    ends, the other joints at the stance, with the coxa at 0 and at both its range ends; the R27 boundary pose; and the
    gait's poses (cad.body.gait_angles)."""
    out: dict[str, tuple[float, float, float] | None] = {"qpos 0": None}
    for s, st in STANCES.items():
        a = st.sim_angles_deg()
        out[s] = a
        out |= {f"{s} {k}": v for k, v in checks.stride_extremes(s).items()}
        for c in (0.0, *P.COXA_RANGE_DEG):
            out[f"{s} coxa {c:g}"] = st.sim_angles_deg(c)
            out |= {f"{s} coxa {c:g} femur {f:g}": (c, f, a[2]) for f in P.FEMUR_RANGE_DEG}
            out |= {f"{s} coxa {c:g} knee {k:g}": (c, a[1], k - 90.0) for k in P.KNEE_RANGE_DEG}
    out["R27"] = (0.0, P.FEMUR_RANGE_DEG[0], P.KNEE_MIN_AT_FEMUR_MIN - 90.0)
    out |= {f"gait pose {i}": a for i, a in enumerate(body.gait_angles())}
    return out


def test_no_self_contact(model, mjcf):
    """R44: the MJCF has no contact in any of the poses; the URDF compiled as it is has only the base_link-coxa ones
    the MJCF excludes (the femurs and tibias clear base_link's pieces: one hull of the body or of a plate fills the
    plates' cut-outs for the legs' sweeps, where the femurs pass at the ends of the coxa range)."""
    base_coxa = {tuple(sorted(("base_link", f"{n}_coxa"))) for n in LEG_NAMES}
    poses = _contact_poses()
    assert {p: h for p, a in poses.items() if (h := urdf.self_contacts(mjcf, a))} == {}
    assert {p: h for p, a in poses.items() if (h := set(urdf.self_contacts(model, a)) - base_coxa)} == {}
    assert set(urdf.self_contacts(model)) == base_coxa


def test_urdf_points_mujoco_at_the_mjcf(urdf_path):
    """The URDF's header says to load the MJCF in MuJoCo (a URDF can't exclude a contact)."""
    head = urdf_path.read_text(encoding="utf-8").split("<robot", 1)[0]
    assert "<!--" in head and "hexapod_cad.xml" in head and "exclude" in head


def _triangulations(shapes) -> list[int]:
    """The triangle count of the triangulation each face of the shapes carries (0: none)."""
    out = []
    for s in shapes:
        for f in s.faces():
            t = BRep_Tool.Triangulation_s(f.wrapped, TopLoc_Location())
            out.append(0 if t is None else t.NbTriangles())
    return out


def test_meshing_leaves_the_cad_untouched(tmp_path):
    """Meshing stores a triangulation on the shape it meshes, and the build caches' solids are shared (one STS3215 at
    six hips): write_urdf meshes copies, so the cached solids' faces carry what they carried before."""
    shapes = ([s for items in leg.link_solids().values() for _, s in items]
              + [s for _, s, _ in body.body_solids()])
    before = _triangulations(shapes)
    write_urdf(tmp_path)
    assert _triangulations(shapes) == before


# --- run_all ---

def test_urdf_row_in_run_all(monkeypatch, tmp_path):
    """run_all reports (not hard) that the URDF and the MJCF it writes into cad/urdf compile in MuJoCo with the 18
    joints, no actuators and the CAD's mass, the MJCF free of self-contact at qpos 0 and the stances, with each mesh's
    triangle count."""
    monkeypatch.setattr(urdf, "URDF_DIR", tmp_path)
    assert checks.urdf_checks in checks.CHECKS
    (row,) = checks.urdf_checks()
    assert row.name == "URDF compiles in MuJoCo" and row.ok and not row.hard
    assert "18 joints, 0 actuators" in row.value and "no self-contact" in row.value
    assert f"in {len(urdf.base_collision_pieces())} pieces" in row.value
    assert (tmp_path / "hexapod.urdf").exists() and (tmp_path / "hexapod_cad.xml").exists()
