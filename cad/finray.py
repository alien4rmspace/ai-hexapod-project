"""The Fin-Ray gripper's meshes, read from the user's 3MF with the standard library only.

"SO101 Robot Arm Fin-Ray Gripper" by GauravMM (MakerWorld, MakerWorld Exclusive License): the 3MF is the user's own
download, kept out of git in cad/vendor/finray/, and so is everything cut from it. `python -m cad.finray` writes the
three meshes as binary STLs (metres, like the official SO-101 meshes) into cad/vendor/so101/assets/.

Units are the 3MF's, millimetres, except in the written STLs. The jaws come out in their stock SO-101 mesh frames
(the object's vertices plus the part's `source_offset`); the plate is in its object frame. The 3MF's build and
component transforms are ignored.
"""
from __future__ import annotations

import functools
import hashlib
import struct
import sys
import xml.etree.ElementTree as ET
import zipfile
from pathlib import Path

from cad import so101

FINRAY_DIR = so101.VENDOR_DIR / "finray"
THREE_MF = FINRAY_DIR / "SO101_Fin-Ray_Gripper.3mf"
SIZE = 1548415
SHA256 = "8d124f8226e50da1bc47462f7dee930f6dbfc1aa9a8b8952ede28a113e959a3f"
FETCH = ("copy the user's SO101+Fin-Ray+Gripper.3mf to cad/vendor/finray/SO101_Fin-Ray_Gripper.3mf, "
         "then run python -m cad.finray")

# our mesh name -> (the part's name in Metadata/model_settings.config, its object file, its object id).
# All four plates are the same mesh (objects 5, 6, 8 and 9), so one stands for them.
MESHES: dict[str, tuple[str, str, str]] = {
    "finray_fixed_jaw": ("Fixed Jaw.stl", "3D/Objects/object_1.model", "1"),
    "finray_moving_jaw": ("Moving Jaw.stl", "3D/Objects/object_2.model", "3"),
    "finray_blade": ("Gripper Blade.stl", "3D/Objects/object_3.model", "5"),
}
# Only the jaws are placed by their source_offset; the plate stays in its object frame.
_USES_OFFSET = {"finray_fixed_jaw", "finray_moving_jaw"}

_NS = "{http://schemas.microsoft.com/3dmanufacturing/core/2015/02}"
_Vec = tuple[float, float, float]


def present() -> bool:
    return THREE_MF.is_file() and THREE_MF.stat().st_size == SIZE


def verified() -> bool:
    return present() and hashlib.sha256(THREE_MF.read_bytes()).hexdigest() == SHA256


@functools.lru_cache(maxsize=None)
def _read_member(path: str, name: str) -> bytes:
    with zipfile.ZipFile(path) as z:
        return z.read(name)


@functools.lru_cache(maxsize=None)
def _parse_mesh(path: str, member: str, object_id: str) -> tuple[tuple[_Vec, ...], tuple[tuple[int, int, int], ...]]:
    root = ET.fromstring(_read_member(path, member))
    for obj in root.iter(f"{_NS}object"):
        if obj.get("id") == object_id:
            mesh = obj.find(f"{_NS}mesh")
            verts = tuple((float(v.get("x")), float(v.get("y")), float(v.get("z")))
                          for v in mesh.find(f"{_NS}vertices"))
            tris = tuple((int(t.get("v1")), int(t.get("v2")), int(t.get("v3")))
                         for t in mesh.find(f"{_NS}triangles"))
            return verts, tris
    raise KeyError(f"object {object_id} not in {member}")


def _object_mesh(member: str, object_id: str):
    """(vertices, triangle indices) of one object in the current THREE_MF."""
    return _parse_mesh(str(THREE_MF), member, object_id)


def source_offset(mesh: str) -> _Vec:
    """The part's source_offset_x/y/z (mm) from model_settings.config, from its first <part> with that name."""
    name = MESHES[mesh][0]
    root = ET.fromstring(_read_member(str(THREE_MF), "Metadata/model_settings.config"))
    for part in root.iter("part"):
        meta = {m.get("key"): m.get("value") for m in part.findall("metadata")}
        if meta.get("name") == name:
            return tuple(float(meta[f"source_offset_{a}"]) for a in "xyz")
    raise KeyError(f"no part named {name!r} in model_settings.config")


def triangles(mesh: str) -> tuple[tuple[_Vec, _Vec, _Vec], ...]:
    """Each triangle's three vertices (mm) in the part's own frame."""
    _, member, oid = MESHES[mesh]
    verts, tris = _object_mesh(member, oid)
    if mesh in _USES_OFFSET:
        ox, oy, oz = source_offset(mesh)
        verts = tuple((x + ox, y + oy, z + oz) for x, y, z in verts)
    return tuple((verts[a], verts[b], verts[c]) for a, b, c in tris)


def write_stl(mesh: str, path: Path) -> Path:
    """A binary STL of triangles(mesh) in metres, the normals from the vertex order."""
    tris = triangles(mesh)
    out = bytearray(b"Fin-Ray gripper mesh, metres".ljust(80, b"\0"))
    out += struct.pack("<I", len(tris))
    for tri in tris:
        a, b, c = ((x / 1000, y / 1000, z / 1000) for x, y, z in tri)
        u = (b[0] - a[0], b[1] - a[1], b[2] - a[2])
        v = (c[0] - a[0], c[1] - a[1], c[2] - a[2])
        n = (u[1] * v[2] - u[2] * v[1], u[2] * v[0] - u[0] * v[2], u[0] * v[1] - u[1] * v[0])
        length = (n[0] ** 2 + n[1] ** 2 + n[2] ** 2) ** 0.5
        n = tuple(k / length for k in n) if length else (0.0, 0.0, 0.0)
        out += struct.pack("<12fH", *n, *a, *b, *c, 0)
    path = Path(path)
    path.parent.mkdir(parents=True, exist_ok=True)
    path.write_bytes(bytes(out))
    return path


def write_assets() -> list[Path]:
    """Write so101.ASSETS_DIR / f"{mesh}.stl" for each of MESHES; ValueError unless the 3MF is the verified file."""
    if not verified():
        raise ValueError(f"{THREE_MF} is not the expected file (size {SIZE}, sha256 {SHA256})")
    return [write_stl(m, so101.ASSETS_DIR / f"{m}.stl") for m in MESHES]


def main(argv=None) -> int:
    if not present() and not THREE_MF.is_file():
        print(FETCH)
        return 1
    try:
        paths = write_assets()
    except ValueError as e:
        print(e)
        return 2
    for p in paths:
        print(p)
    return 0


if __name__ == "__main__":
    sys.exit(main())
