"""The robot as a URDF from the CAD, and the MJCF MuJoCo compiles from it.

    python -m cad.urdf [--out DIR]    writes DIR/hexapod.urdf, DIR/meshes/*.stl and DIR/hexapod_cad.xml
                                      (default cad/urdf, gitignored)

A deliverable beside the sim, not part of it: hexapod.model_builder builds its own MuJoCo model and reads the CAD's
masses from cad/out/mass_properties.json. No arm is modelled.

Links, in hexapod.kinematics' frames (positions in m): `base_link` is the body frame, the body's solids
(cad.body.body_solids, the battery at BATT_X) and mass_report's torso inertial (with the wiring allowance); per leg
`{LEG}_coxa`, `{LEG}_femur` and `{LEG}_tibia` in their link frames (cad.leg.link_solids, the same for every leg), and
`{LEG}_foot`, fixed to the tibia at the foot centre (TIBIA_LEN - FOOT_R down the tibia axis), its collision a FOOT_R
sphere there. The foot carries the foot cap (its mass, inertia and visual mesh) and the tibia the rest of its link:
MuJoCo gives a body without an inertial its geoms' mass (the sphere at 1000 kg/m^3), and the two add up to
mass_report's tibia. Inertials are the full tensor about the CoM (hexapod.cad_props.Inertial: the tensor's own
products, as URDF's ixy .. iyz and MuJoCo's fullinertia take them).

Joints `{LEG}_{coxa|femur|tibia}` (the sim's names): the coxa about z at the leg mount (hexapod.config.leg_mounts: the
hip, turned by the leg's yaw), the femur and tibia about -y at (COXA_LEN, 0, 0) and (FEMUR_LEN, 0, 0) in their parent
links. Limits are hexapod.config's joint ranges in rad (the sim's convention: the tibia is the knee less 90), effort
the servo's stall torque (N m) and velocity its no-load speed (rad/s). URDF limits are per joint, so the R27 coupled
limit (with the femur at its floor the knee folds only to KNEE_MIN_AT_FEMUR_MIN) isn't in them.

Meshes: binary STL in mm (scale 0.001), which the six legs share: `meshes/<link>_visual.stl` per link type, meshed at
VISUAL_TOL, and `meshes/<name>_collision.stl` per collision mesh (`collision_solids`), at COLLISION_TOL (absolute
deflections). The foot has a visual mesh only. Each is meshed from a deep copy of its solids: meshing stores a
triangulation on the shape, and the build caches' solids are shared (cad.body.body_parts places one STS3215 at six
hips). MuJoCo reads at most STL_FACES_MAX triangles from an STL: at the visual meshes' 0.1 mm and OCCT's usual 0.1 rad
the six coxa STS3215 STEPs alone make 240k, so their angular deflection is 0.3 rad (the body's about 100k).

Collision (R44). MuJoCo collides a mesh as its convex hull, and a hull of the whole body, or of a plate, fills the
plates' cut-outs for the legs' sweeps, where the femurs pass at the ends of the coxa range. So base_link collides as
pieces (`base_collision_pieces`): the plate slab as prisms over a convex tiling of the plates' outline
(`convex_polygons`), and the other body solids in groups by where they stand. The coxa turns on the body's yaw stack,
and its hull overlaps base_link's at rest; there is no free joint, so base_link is welded to the world and MuJoCo's
parent-child filter doesn't apply. A URDF can't exclude a contact (MuJoCo ignores <contact> in its <mujoco> element),
so `write_mjcf` adds the base_link-{LEG}_coxa excludes to the MJCF: in MuJoCo, load hexapod_cad.xml (the URDF says so
in its header).

The <mujoco> element sets MuJoCo's compiler: meshdir, the visual geoms kept (discardvisual false), inertias balanced
and the static foot bodies kept (fusestatic false, for the tests); and strippath, so MuJoCo finds a mesh as meshdir
plus its file name while the URDF's own path (meshes/..., relative to the URDF) stays right for other URDF readers
(MuJoCo 4 no longer strips URDF paths by default). `write_mjcf` compiles the URDF and saves MuJoCo's own XML of it.
"""
from __future__ import annotations

import argparse
import functools
import math
import xml.etree.ElementTree as ET
from pathlib import Path
from typing import Sequence

import numpy as np
from build123d import Face, GeomType, Location, Shape, Vector, Wire
from OCP.BRep import BRep_Builder
from OCP.BRepBuilderAPI import BRepBuilderAPI_Copy
from OCP.BRepMesh import BRepMesh_IncrementalMesh
from OCP.StlAPI import StlAPI_Writer
from OCP.TopoDS import TopoDS_Compound

from cad import body, leg, mass_report
from cad import params as P
from cad.stances import STANCES
from hexapod.cad_props import Inertial
from hexapod.config import JOINT_NAMES, LEG_NAMES, RobotConfig, leg_mounts

URDF_DIR = Path(__file__).parent / "urdf"
URDF_NAME, MJCF_NAME = "hexapod.urdf", "hexapod_cad.xml"
VISUAL_TOL = (0.1, 0.3)       # mm and rad: the visual meshes' linear and angular deflection (not a part dimension)
COLLISION_TOL = (2.0, 0.5)    # mm and rad: the collision meshes' (not a part dimension)
STL_FACES_MAX = 200_000       # MuJoCo's STL reader takes at most this many triangles
FOOT_LABEL = "foot_cap"       # the tibia link's solid the foot link carries
_PLATES = ("body_bottom", "body_top")
_ARC_CHORD = 2.0     # mm: the plate outline's arcs (the noses, convex) as chords this long, 0.02 mm in (not a part dim)
_SIN_EPS = 1e-9      # a turn whose sine is under this is straight (not a dimension)
_LEN_EPS = 1e-6      # mm: points closer than this are one (not a dimension)
_AXES = {"coxa": "0 0 1", "femur": "0 -1 0", "tibia": "0 -1 0"}
_MUJOCO = {"meshdir": "meshes", "strippath": "true", "discardvisual": "false", "balanceinertia": "true",
           "fusestatic": "false"}
_HEADER = ("Generated by cad.urdf from the CAD (python -m cad.urdf). In MuJoCo load hexapod_cad.xml beside it, not "
           "this file: it also excludes the contacts between base_link and each {LEG}_coxa, whose hulls overlap at the "
           "yaw joint, and a URDF can't exclude a contact.")


# --- the links ---

def link_solids() -> dict[str, list[tuple[str, Shape]]]:
    """(label, solid) per URDF link type in its frame, mm: "base_link" the body's, "coxa", "femur" and "tibia"
    cad.leg's (the tibia's without its foot cap), "foot" the foot cap in the foot frame (origin at the foot centre)."""
    ls = leg.link_solids()
    to_foot = Location((0.0, 0.0, P.TIBIA_LEN - P.FOOT_R))
    return {"base_link": [(label, s) for label, s, _ in body.body_solids()],
            "coxa": ls["coxa"], "femur": ls["femur"],
            "tibia": [(label, s) for label, s in ls["tibia"] if label != FOOT_LABEL],
            "foot": [(label, s.moved(to_foot)) for label, s in ls["tibia"] if label == FOOT_LABEL]}


def inertials() -> dict[str, Inertial]:
    """Per URDF link type, SI in its frame: mass_report's link inertials, the tibia's split between the tibia and the
    foot (each its solids' inertials, as mass_report combines them)."""
    li, solids = mass_report.link_inertials(), link_solids()

    def of(link: str) -> Inertial:          # mass_report's own density per solid (a printed part's or a VENDOR mass)
        return mass_report.combine([mass_report.solid_inertial(s, mass_report._density(label))
                                    for label, s in solids[link]])
    return {"base_link": li["torso"], "coxa": li["coxa"], "femur": li["femur"],
            "tibia": of("tibia"), "foot": of("foot")}


# --- collision ---

def _cross(u: np.ndarray, v: np.ndarray) -> float:
    return float(u[0] * v[1] - u[1] * v[0])


def _turn(p: np.ndarray, i: int) -> float:
    """The sine of polygon p's turn at vertex i: positive to the left."""
    u, v = p[i] - p[i - 1], p[(i + 1) % len(p)] - p[i]
    return _cross(u, v) / float(np.linalg.norm(u) * np.linalg.norm(v))


def _clean(p: np.ndarray) -> np.ndarray:
    """Polygon p counter-clockwise, without repeated vertices or ones it runs straight through."""
    while True:
        n = len(p)
        keep = [i for i in range(n) if np.linalg.norm(p[i] - p[i - 1]) >= _LEN_EPS]
        p = p[keep]
        n = len(p)
        keep = [i for i in range(n)                          # a turn, or a spike's tip (it turns right back)
                if abs(_turn(p, i)) >= _SIN_EPS or np.dot(p[i] - p[i - 1], p[(i + 1) % n] - p[i]) < 0]
        if len(keep) == n:
            break
        p = p[keep]
    area = sum(_cross(p[i - 1], p[i]) for i in range(len(p))) / 2
    return p if area > 0 else p[::-1]


@functools.cache
def outline_polygon() -> np.ndarray:
    """cad.body.plate_outline (both plates' plan outline) as a counter-clockwise polygon (n x 2, mm): its line edges'
    ends and its arcs (the noses round the hips, convex) as chords of at most _ARC_CHORD, which lie inside them."""
    runs = []
    for e in body.plate_outline().outer_wire().order_edges():
        n = 1 if e.geom_type == GeomType.LINE else max(2, math.ceil(e.length / _ARC_CHORD))
        runs.append([np.array(tuple(e.position_at(k / n))[:2]) for k in range(n + 1)])
    ends = [(a, b) for a in (0, -1) for b in (0, -1)]
    if min(ends, key=lambda ab: np.linalg.norm(runs[0][ab[0]] - runs[1][ab[1]]))[0] == 0:
        runs[0].reverse()                                    # the first edge runs against the wire
    for a, b in zip(runs, runs[1:]):
        if np.linalg.norm(a[-1] - b[-1]) < np.linalg.norm(a[-1] - b[0]):
            b.reverse()
    if np.linalg.norm(runs[-1][-1] - runs[0][0]) > 1e-3:
        raise ValueError("the plate outline's edges don't close")
    return _clean(np.array([q for r in runs for q in r[:-1]]))


def _split(p: np.ndarray, i: int) -> tuple[np.ndarray, np.ndarray]:
    """Polygon p cut at its reflex vertex i: along its incoming edge, on to the nearest boundary it meets."""
    n = len(p)
    q = np.roll(p, -i, axis=0)                               # q[0] is the reflex vertex
    d = (q[0] - q[-1]) / np.linalg.norm(q[0] - q[-1])
    best = None
    for j in range(1, n - 1):                                # edges q[j] .. q[j + 1], not those at q[0]
        e, w = q[(j + 1) % n] - q[j], q[j] - q[0]
        den = _cross(d, e)
        if abs(den) < _SIN_EPS * np.linalg.norm(e):
            continue                                         # parallel
        t, s = _cross(w, e) / den, _cross(w, d) / den
        if t > _LEN_EPS and -_SIN_EPS <= s <= 1 + _SIN_EPS and (best is None or t < best[0]):
            best = (t, j)
    if best is None:
        raise ValueError("a reflex vertex's cut meets no boundary")
    t, j = best
    h = q[0] + t * d
    return _clean(np.vstack([q[:j + 1], h])), _clean(np.vstack([h, q[j + 1:], q[:1]]))


def convex_polygons(p: np.ndarray) -> list[np.ndarray]:
    """Simple polygon p (counter-clockwise, n x 2) as convex polygons that tile it: each reflex vertex is cut away along
    its incoming edge, which leaves it convex on both sides and makes no new one."""
    todo, out = [p], []
    while todo:
        q = todo.pop()
        reflex = [i for i in range(len(q)) if _turn(q, i) < -_SIN_EPS]
        if not reflex:
            out.append(q)
        elif len(out) + len(todo) > len(p):
            raise ValueError("the convex split doesn't converge")
        else:
            todo += _split(q, reflex[0])
    return sorted(out, key=lambda c: tuple(np.round(c.mean(axis=0), 6)))


@functools.cache
def _base_pieces() -> tuple[tuple[str, tuple[Shape, ...]], ...]:
    solids = body.body_solids()
    plates = [s.bounding_box() for label, s, _ in solids if label in _PLATES]
    z0, z1, top = min(b.min.Z for b in plates), max(b.max.Z for b in plates), body.top_z()[1]
    out: dict[str, list[Shape]] = {"core": [], **{f"hip_{n}": [] for n in LEG_NAMES}, "deck": []}
    for label, s, _ in solids:
        if label in _PLATES:
            continue                                         # the slab's prisms stand for them
        if label.rsplit("_", 1)[-1] in LEG_NAMES:            # a hip's coxa STS3215 and its pad
            out[f"hip_{label.rsplit('_', 1)[-1]}"].append(s)
        elif s.bounding_box().min.Z >= top - 1e-6:           # on or over the top plate
            out["deck"].append(s)
        else:
            out["core"].append(s)
    for k, c in enumerate(convex_polygons(outline_polygon())):
        face = Face(Wire.make_polygon([Vector(x, y, 0.0) for x, y in c], close=True))
        out[f"plates_{k:02d}"] = [body.prism(face, z0, z1)]
    return tuple((name, tuple(v)) for name, v in out.items())


def base_collision_pieces() -> dict[str, list[Shape]]:
    """base_link's collision pieces (body frame, mm), each a convex hull in MuJoCo. "plates_NN": the plate slab (the
    bottom plate's underside to the top plate's top) as prisms over a convex tiling of the plates' outline, which the
    legs' swept footprints were cut from with BODY_LEG_CLEAR (cad.body.plate_outline), so no leg reaches one; a hull
    of the plates themselves would fill those cut-outs. The other body solids go with where they stand: "hip_{LEG}"
    each hip's coxa STS3215 and pad, "deck" everything on or over the top plate (the deck, the lidar mast and their
    components) and "core" the rest (the spacers, the battery on its rail and the parts on the bottom plate)."""
    return {name: list(v) for name, v in _base_pieces()}


def collision_solids() -> dict[str, list[Shape]]:
    """Each collision mesh's solids (mm, in its link's frame) by mesh name: base_link's pieces ("base_link_<piece>")
    and the coxa's, femur's and tibia's links (the tibia without its foot cap). The foot collides as its sphere."""
    ls = link_solids()
    return {**{f"base_link_{name}": v for name, v in base_collision_pieces().items()},
            **{j: [s for _, s in ls[j]] for j in JOINT_NAMES}}


def self_contacts(model, angles_deg: Sequence[float] | None = None) -> list[tuple[str, str]]:
    """The pairs of bodies (names, sorted) in contact in the compiled model (mujoco.MjModel) with every leg at
    angles_deg (the sim's (coxa, femur, tibia), deg; None: every joint at 0)."""
    import mujoco
    data = mujoco.MjData(model)
    for n in LEG_NAMES:
        for j, a in zip(JOINT_NAMES, angles_deg or (0.0, 0.0, 0.0)):
            data.qpos[model.joint(f"{n}_{j}").qposadr[0]] = math.radians(a)
    mujoco.mj_forward(model, data)
    return sorted({tuple(sorted(model.body(model.geom_bodyid[g]).name for g in (c.geom1, c.geom2)))
                   for c in data.contact[:data.ncon]})


# --- the URDF ---

def _v(*values: float) -> str:
    return " ".join(f"{float(v):.12g}" for v in values)


def _origin(parent: ET.Element, xyz: Sequence[float] = (0.0, 0.0, 0.0), rpy: Sequence[float] = (0.0, 0.0, 0.0)):
    ET.SubElement(parent, "origin", xyz=_v(*xyz), rpy=_v(*rpy))


def _geometry(link: ET.Element, use: str) -> ET.Element:
    g = ET.SubElement(link, use)
    _origin(g)
    return ET.SubElement(g, "geometry")


def _link(robot: ET.Element, name: str, mesh: str, inertial: Inertial, collision: Sequence[str] | float) -> None:
    """A link: its inertial, its visual mesh (meshes/<mesh>_visual.stl), and its collision: meshes by name
    (meshes/<name>_collision.stl, collision_solids) or a sphere of that radius (m)."""
    el = ET.SubElement(robot, "link", name=name)
    i = ET.SubElement(el, "inertial")
    _origin(i, inertial.com)
    ET.SubElement(i, "mass", value=_v(inertial.mass))
    xx, yy, zz, xy, xz, yz = inertial.inertia
    ET.SubElement(i, "inertia", ixx=_v(xx), ixy=_v(xy), ixz=_v(xz), iyy=_v(yy), iyz=_v(yz), izz=_v(zz))
    scale = _v(*[mass_report.M_PER_MM] * 3)
    ET.SubElement(_geometry(el, "visual"), "mesh", filename=f"meshes/{mesh}_visual.stl", scale=scale)
    if isinstance(collision, (int, float)):
        ET.SubElement(_geometry(el, "collision"), "sphere", radius=_v(collision))
        return
    for c in collision:
        ET.SubElement(_geometry(el, "collision"), "mesh", filename=f"meshes/{c}_collision.stl", scale=scale)


def _joint(robot: ET.Element, name: str, kind: str, parent: str, child: str, xyz: Sequence[float],
           rpy: Sequence[float] = (0.0, 0.0, 0.0)) -> ET.Element:
    el = ET.SubElement(robot, "joint", name=name, type=kind)
    ET.SubElement(el, "parent", link=parent)
    ET.SubElement(el, "child", link=child)
    _origin(el, xyz, rpy)
    return el


def urdf_text() -> str:
    """The URDF (its meshes as write_urdf writes them): base_link, then per leg its coxa, femur, tibia and foot."""
    inertial, cfg = inertials(), RobotConfig(mass_props=None)
    robot = ET.Element("robot", name="hexapod")
    ET.SubElement(ET.SubElement(robot, "mujoco"), "compiler", **_MUJOCO)
    _link(robot, "base_link", "base_link", inertial["base_link"], [f"base_link_{p}" for p in base_collision_pieces()])
    ranges = dict(zip(JOINT_NAMES, cfg.joint_ranges_deg()))
    servos = dict(zip(JOINT_NAMES, cfg.servos()))
    for m in leg_mounts(cfg):
        origins = {"coxa": ((*m.hip_xy, 0.0), (0.0, 0.0, m.yaw)),          # (xyz, rpy) in the parent link
                   "femur": ((cfg.coxa_length, 0.0, 0.0), (0.0, 0.0, 0.0)),
                   "tibia": ((cfg.femur_length, 0.0, 0.0), (0.0, 0.0, 0.0))}
        parent = "base_link"
        for j in JOINT_NAMES:
            child = f"{m.name}_{j}"
            el = _joint(robot, child, "revolute", parent, child, *origins[j])
            ET.SubElement(el, "axis", xyz=_AXES[j])
            lo, hi = (math.radians(v) for v in ranges[j])
            ET.SubElement(el, "limit", lower=_v(lo), upper=_v(hi), effort=_v(servos[j].stall_torque),
                          velocity=_v(servos[j].no_load_speed))
            _link(robot, child, j, inertial[j], [j])
            parent = child
        foot = f"{m.name}_foot"
        _joint(robot, foot, "fixed", parent, foot, (0.0, 0.0, -cfg.tibia_length))
        _link(robot, foot, "foot", inertial["foot"], cfg.foot_radius)
    ET.indent(robot)
    return f'<?xml version="1.0"?>\n<!-- {_HEADER} -->\n' + ET.tostring(robot, encoding="unicode") + "\n"


# --- the meshes ---

def write_stl(solids: Sequence[Shape], path: Path, tol: tuple[float, float]) -> int:
    """The solids as one binary STL at path (mm), meshed from a deep copy at tol (absolute linear deflection in mm,
    angular in rad); its triangle count."""
    builder, compound = BRep_Builder(), TopoDS_Compound()
    builder.MakeCompound(compound)
    for s in solids:
        builder.Add(compound, s.wrapped)
    shape = BRepBuilderAPI_Copy(compound, True, False).Shape()       # new TShapes, no triangulation copied
    BRepMesh_IncrementalMesh(shape, tol[0], False, tol[1], True)
    writer = StlAPI_Writer()
    writer.ASCIIMode = False
    if not writer.Write(shape, str(path)):
        raise OSError(f"couldn't write {path}")
    n = stl_triangles(path)
    if n > STL_FACES_MAX:
        raise ValueError(f"{Path(path).name}: {n} triangles, past MuJoCo's {STL_FACES_MAX}: mesh it coarser")
    return n


def stl_triangles(path: Path) -> int:
    """A binary STL's triangle count (its header's)."""
    with open(path, "rb") as f:
        return int.from_bytes(f.read(84)[80:], "little")


def write_urdf(out_dir: Path = URDF_DIR) -> Path:
    """Write out_dir/hexapod.urdf and its meshes (out_dir/meshes/<link>_visual.stl per link type and
    <name>_collision.stl per collision_solids entry; any other STL there, left from an older layout, is removed);
    return the URDF's path."""
    out_dir = Path(out_dir)
    meshes = out_dir / "meshes"
    meshes.mkdir(parents=True, exist_ok=True)
    written = set()
    for link, items in link_solids().items():
        written.add(meshes / f"{link}_visual.stl")
        write_stl([s for _, s in items], meshes / f"{link}_visual.stl", VISUAL_TOL)
    for name, solids in collision_solids().items():
        written.add(meshes / f"{name}_collision.stl")
        write_stl(solids, meshes / f"{name}_collision.stl", COLLISION_TOL)
    for stale in set(meshes.glob("*.stl")) - written:
        stale.unlink()
    path = out_dir / URDF_NAME
    path.write_text(urdf_text(), encoding="utf-8")
    return path


def write_mjcf(urdf_path: Path) -> Path:
    """Compile the URDF in MuJoCo, save MuJoCo's XML of it beside it as hexapod_cad.xml with a contact exclude between
    base_link and each {LEG}_coxa (R44: what the URDF can't say), and return its path."""
    import mujoco                                                   # mujoco only for the MJCF
    urdf_path = Path(urdf_path)
    model = mujoco.MjModel.from_xml_path(str(urdf_path))
    path = urdf_path.parent / MJCF_NAME
    mujoco.mj_saveLastXML(str(path), model)
    root = ET.parse(path).getroot()
    contact = root.find("contact")
    if contact is None:
        contact = ET.SubElement(root, "contact")
    for n in LEG_NAMES:
        ET.SubElement(contact, "exclude", body1="base_link", body2=f"{n}_coxa")
    ET.indent(root)
    path.write_text(ET.tostring(root, encoding="unicode") + "\n", encoding="utf-8")
    return path


def check(out_dir: Path | None = None) -> tuple[bool, str]:
    """Write the URDF and the MJCF into out_dir (default URDF_DIR) and load both in MuJoCo: whether each has the 18
    joints, no actuators and the CAD's mass (mass_report; the MJCF to the 6 significant digits mj_saveLastXML
    writes) and the MJCF no self-contact at qpos 0 and the stances, and a line saying so with each mesh's triangle
    count. Without mujoco nothing is written."""
    try:
        import mujoco
    except ImportError:
        return True, "mujoco isn't installed: not compiled"
    out_dir = URDF_DIR if out_dir is None else Path(out_dir)
    want = mass_report.properties().total_mass
    try:
        urdf = write_urdf(out_dir)
        models = {URDF_NAME: (mujoco.MjModel.from_xml_path(str(urdf)), 1e-9),
                  MJCF_NAME: (mujoco.MjModel.from_xml_path(str(write_mjcf(urdf))), 1e-5)}
    except (OSError, ValueError) as e:
        return False, str(e)
    ok = all(m.njnt == len(LEG_NAMES) * len(JOINT_NAMES) and m.nu == 0
             and math.isclose(m.body_mass.sum(), want, rel_tol=rel) for m, rel in models.values())
    poses = {"qpos 0": None, **{s: st.sim_angles_deg() for s, st in STANCES.items()}}
    hits = {p: h for p, a in poses.items() if (h := self_contacts(models[MJCF_NAME][0], a))}
    g = mass_report.KG_PER_G
    each = "; ".join(f"{name} {m.njnt} joints, {m.nu} actuators, {m.body_mass.sum() / g:.1f} g"
                     for name, (m, _) in models.items())
    contact = (f"{MJCF_NAME} self-contact: " + "; ".join(f"{p} {h}" for p, h in hits.items()) if hits else
               f"no self-contact in {MJCF_NAME} at {', '.join(poses)}")
    tris = {p.stem: stl_triangles(p) for p in sorted((out_dir / "meshes").glob("*.stl"))}
    pieces = [v for k, v in tris.items() if k.startswith("base_link_") and k.endswith("_collision")]
    tri_text = ", ".join(f"{k} {v}" for k, v in tris.items() if not (k.startswith("base_link_") and
                                                                      k.endswith("_collision")))
    return ok and not hits, (f"{each} (the CAD's {want / g:.1f} g); {contact}; mesh triangles: {tri_text}, "
                             f"base_link collision {sum(pieces)} in {len(pieces)} pieces")


def main(argv: Sequence[str] | None = None) -> int:
    ap = argparse.ArgumentParser(prog="python -m cad.urdf")
    ap.add_argument("--out", type=Path, default=URDF_DIR)
    args = ap.parse_args(argv)
    urdf = write_urdf(args.out)
    print(urdf)
    print(write_mjcf(urdf))
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
