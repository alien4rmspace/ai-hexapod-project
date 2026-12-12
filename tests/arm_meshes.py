"""The SO-101's meshes against collision primitives in P.ARM_COLLISION's form, for the tests that re-measure them
(tests/test_arm_kinematics.py, and tests/cad/test_twin_jaw.py for the twin-jaw gripper's P.TWIN_COLLISION): a
primitive's distance and volume, MuJoCo's quaternion as a matrix, the meshes' files, their STL vertices and their
convex hulls' volumes."""
import math
import struct
import xml.etree.ElementTree as ET

import mujoco
import numpy as np

from cad import so101


def primitive_distance(prim: tuple, p: np.ndarray) -> np.ndarray:
    """Distance (mm, 0 inside) from points p (n, 3; the link frame, mm) to one ARM_COLLISION primitive."""
    if prim[0] == "box":
        _, half, centre, quat = prim
        local = (p - np.array(centre)) @ quat_matrix(quat)
        return np.linalg.norm(np.maximum(np.abs(local) - np.array(half), 0.0), axis=1)
    _, r, a, b = prim
    a, ab = np.array(a), np.array(b) - np.array(a)
    s = np.clip((p - a) @ ab / (ab @ ab), 0.0, 1.0)
    return np.maximum(np.linalg.norm(p - a - s[:, None] * ab, axis=1) - r, 0.0)


def primitive_volume(prim: tuple) -> float:
    if prim[0] == "box":
        return 8 * float(np.prod(prim[1]))
    _, r, a, b = prim
    return math.pi * r * r * float(np.linalg.norm(np.subtract(b, a))) + 4 / 3 * math.pi * r ** 3


def quat_matrix(quat) -> np.ndarray:
    mat = np.zeros(9)
    mujoco.mju_quat2Mat(mat, np.asarray(quat, dtype=float) / np.linalg.norm(quat))
    return mat.reshape(3, 3)


def mesh_files() -> dict[str, str]:
    """The XML's meshes, the twin-jaw gripper's, the wrist camera's, the rest pad's and the turntable's: name
    (MuJoCo's default, the file's stem) -> file, in ASSETS_DIR."""
    files = {m.get("name") or m.get("file").rsplit(".", 1)[0]: m.get("file")
             for m in ET.parse(so101.XML_PATH).getroot().iter("mesh")}
    return {**files, **{n: f"{n}.stl" for n in so101.TWIN_MESHES},
            **{n: f"{n}.stl" for n in so101.CAMERA_MESHES}, **{n: f"{n}.stl" for n in so101.REST_MESHES},
            **{n: f"{n}.stl" for n in so101.TURNTABLE_MESHES}}


def stl_vertices(name: str) -> np.ndarray:
    """A mesh's distinct vertices in its own frame (m): its file, a binary STL."""
    data = (so101.ASSETS_DIR / mesh_files()[name]).read_bytes()
    n = struct.unpack_from("<I", data, 80)[0]
    rec = np.dtype([("n", "<f4", 3), ("v", "<f4", (3, 3)), ("a", "<u2")])
    return np.unique(np.frombuffer(data, dtype=rec, count=n, offset=84)["v"].reshape(-1, 3).astype(float), axis=0)


def hull_volumes(names: set[str]) -> dict[str, float]:
    """Each mesh's convex hull volume (mm^3): MuJoCo's, a unit-density geom's mass with the hull's inertia."""
    files = mesh_files()
    assets = "".join(f'<mesh name="{n}" file="{files[n]}" inertia="convex"/>' for n in names)
    bodies = "".join(f'<body name="{n}"><geom type="mesh" mesh="{n}" density="1"/></body>' for n in names)
    m = mujoco.MjModel.from_xml_string(f'<mujoco><compiler meshdir="{so101.ASSETS_DIR.as_posix()}"/>'
                                       f'<asset>{assets}</asset><worldbody>{bodies}</worldbody></mujoco>')
    return {n: float(m.body_mass[m.body(n).id]) * 1e9 for n in names}
