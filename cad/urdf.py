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

Meshes: binary STL in mm (scale 0.001), one per link type and use, which the six legs share:
`meshes/<link>_visual.stl` meshed at VISUAL_TOL and `meshes/<link>_collision.stl` at COLLISION_TOL (absolute
deflections; MuJoCo collides a mesh as its convex hull). The foot has a visual mesh only. Each is meshed from a deep
copy of its link's solids: meshing stores a triangulation on the shape, and the build caches' solids are shared
(cad.body.body_parts places one STS3215 at six hips). MuJoCo reads at most STL_FACES_MAX triangles from an STL: at the
visual meshes' 0.1 mm and OCCT's usual 0.1 rad the six coxa STS3215 STEPs alone make 240k, so their angular deflection
is 0.3 rad (the body's about 100k).

The <mujoco> element sets MuJoCo's compiler: meshdir, the visual geoms kept (discardvisual false), inertias balanced
and the static foot bodies kept (fusestatic false, for the tests); and strippath, so MuJoCo finds a mesh as meshdir
plus its file name while the URDF's own path (meshes/..., relative to the URDF) stays right for other URDF readers
(MuJoCo 4 no longer strips URDF paths by default). `write_mjcf` compiles the URDF and saves MuJoCo's own XML of it.
"""
from __future__ import annotations

import argparse
import math
import xml.etree.ElementTree as ET
from pathlib import Path
from typing import Sequence

from build123d import Location, Shape
from OCP.BRep import BRep_Builder
from OCP.BRepBuilderAPI import BRepBuilderAPI_Copy
from OCP.BRepMesh import BRepMesh_IncrementalMesh
from OCP.StlAPI import StlAPI_Writer
from OCP.TopoDS import TopoDS_Compound

from cad import body, leg, mass_report
from cad import params as P
from hexapod.cad_props import Inertial
from hexapod.config import JOINT_NAMES, LEG_NAMES, RobotConfig, leg_mounts

URDF_DIR = Path(__file__).parent / "urdf"
URDF_NAME, MJCF_NAME = "hexapod.urdf", "hexapod_cad.xml"
VISUAL_TOL = (0.1, 0.3)       # mm and rad: the visual meshes' linear and angular deflection (not a part dimension)
COLLISION_TOL = (2.0, 0.5)    # mm and rad: the collision meshes' (not a part dimension)
STL_FACES_MAX = 200_000       # MuJoCo's STL reader takes at most this many triangles
FOOT_LABEL = "foot_cap"       # the tibia link's solid the foot link carries
_AXES = {"coxa": "0 0 1", "femur": "0 -1 0", "tibia": "0 -1 0"}
_MUJOCO = {"meshdir": "meshes", "strippath": "true", "discardvisual": "false", "balanceinertia": "true",
           "fusestatic": "false"}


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


# --- the URDF ---

def _v(*values: float) -> str:
    return " ".join(f"{float(v):.12g}" for v in values)


def _origin(parent: ET.Element, xyz: Sequence[float] = (0.0, 0.0, 0.0), rpy: Sequence[float] = (0.0, 0.0, 0.0)):
    ET.SubElement(parent, "origin", xyz=_v(*xyz), rpy=_v(*rpy))


def _link(robot: ET.Element, name: str, mesh: str, inertial: Inertial, collision_r: float | None = None) -> None:
    """A link: its inertial, its visual mesh (meshes/<mesh>_visual.stl), and its collision mesh, or a sphere of
    collision_r (m)."""
    el = ET.SubElement(robot, "link", name=name)
    i = ET.SubElement(el, "inertial")
    _origin(i, inertial.com)
    ET.SubElement(i, "mass", value=_v(inertial.mass))
    xx, yy, zz, xy, xz, yz = inertial.inertia
    ET.SubElement(i, "inertia", ixx=_v(xx), ixy=_v(xy), ixz=_v(xz), iyy=_v(yy), iyz=_v(yz), izz=_v(zz))
    for use in ("visual", "collision"):
        g = ET.SubElement(el, use)
        _origin(g)
        geometry = ET.SubElement(g, "geometry")
        if use == "collision" and collision_r is not None:
            ET.SubElement(geometry, "sphere", radius=_v(collision_r))
        else:
            ET.SubElement(geometry, "mesh", filename=f"meshes/{mesh}_{use}.stl",
                          scale=_v(*[mass_report.M_PER_MM] * 3))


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
    _link(robot, "base_link", "base_link", inertial["base_link"])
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
            _link(robot, child, j, inertial[j])
            parent = child
        foot = f"{m.name}_foot"
        _joint(robot, foot, "fixed", parent, foot, (0.0, 0.0, -cfg.tibia_length))
        _link(robot, foot, "foot", inertial["foot"], collision_r=cfg.foot_radius)
    ET.indent(robot)
    return '<?xml version="1.0"?>\n' + ET.tostring(robot, encoding="unicode") + "\n"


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
    """Write out_dir/hexapod.urdf and its meshes (out_dir/meshes/<link>_visual.stl and <link>_collision.stl, the foot's
    visual only); return the URDF's path."""
    out_dir = Path(out_dir)
    meshes = out_dir / "meshes"
    meshes.mkdir(parents=True, exist_ok=True)
    for link, items in link_solids().items():
        solids = [s for _, s in items]
        write_stl(solids, meshes / f"{link}_visual.stl", VISUAL_TOL)
        if link != "foot":
            write_stl(solids, meshes / f"{link}_collision.stl", COLLISION_TOL)
    path = out_dir / URDF_NAME
    path.write_text(urdf_text(), encoding="utf-8")
    return path


def write_mjcf(urdf_path: Path) -> Path:
    """Compile the URDF in MuJoCo and save MuJoCo's XML of it beside it as hexapod_cad.xml; return its path."""
    import mujoco                                                   # mujoco only for the MJCF
    urdf_path = Path(urdf_path)
    model = mujoco.MjModel.from_xml_path(str(urdf_path))
    path = urdf_path.parent / MJCF_NAME
    mujoco.mj_saveLastXML(str(path), model)
    return path


def check(out_dir: Path | None = None) -> tuple[bool, str]:
    """Write the URDF and the MJCF into out_dir (default URDF_DIR) and load both in MuJoCo: whether each has the 18
    joints, no actuators and the CAD's mass (mass_report; the MJCF to the 6 significant digits mj_saveLastXML
    writes), and a line saying so with each mesh's triangle count. Without mujoco nothing is written."""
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
    g = mass_report.KG_PER_G
    each = "; ".join(f"{name} {m.njnt} joints, {m.nu} actuators, {m.body_mass.sum() / g:.1f} g"
                     for name, (m, _) in models.items())
    tris = ", ".join(f"{p.stem} {stl_triangles(p)}" for p in sorted((out_dir / "meshes").glob("*.stl")))
    return ok, f"{each} (the CAD's {want / g:.1f} g); mesh triangles: {tris}"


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
