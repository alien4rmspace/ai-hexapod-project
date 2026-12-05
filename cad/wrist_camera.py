"""The wrist camera as a part (spec C1 of the 2026-12-03 wrist-camera design): the Orbbec Gemini 336, read from
Orbbec's own STEP (`so101.CAMERA_FETCH`, kept out of git in cad/vendor/). `python -m cad.wrist_camera` writes its STL
(metres, in the camera frame) into so101.ASSETS_DIR.

Units: mm, except in the written STL. The camera frame is the STEP's: +z the optical axis (out of the front window),
x the 89.5 mm length (the USB-C receptacle toward +x), y the 25 mm height. The measuring functions read the STEP; their
results are what cad.params' CAMERA_* constants hold (tests/cad/test_wrist_camera.py keeps them equal).
"""
from __future__ import annotations

import functools
import hashlib
import sys
from pathlib import Path

from cad import so101

Vec3 = tuple[float, float, float]
Quat = tuple[float, float, float, float]

STEP_PATH = so101.VENDOR_DIR / "gemini_336.step"
SIZE = 19733052
SHA256 = "79ee563a2917d94a829e26d27ea72f8ca9a97e1be274763777b8ba3ab02b2051"
FETCH = so101.CAMERA_FETCH
_FOV_REACH = 5.0         # mm: a solid reaching further than this past the largest solid's max z is an FOV marker
_LENS_X = (11.0, -25.0, 25.0)   # mm: the RGB lens, then the depth imagers' nominal x (the brief's drawing)
_LENS_X_TOL = 3.0        # mm
_LENS_Z_TOL = 1.0        # mm: a lens edge's centre is within this of the window's z
_RECEPTACLE = (5.0, 10.0, 3.0)  # mm (x, y, z): the USB-C receptacle's bounding box
_RECEPTACLE_TOL = 0.3    # mm
_STL_TOL = (0.2, 0.8)    # mm and rad: the camera's STL mesh deflection; the visual meshes' 0.1 mm gives 311k triangles,
                         # past MuJoCo's 200k
_GRIPPER_LINKS = ("gripper", "moving_jaw_so101_v1", so101.JAW_B)   # the links the camera's mass and view sit on


def step_present() -> bool:
    """The STEP is in cad/vendor/."""
    return STEP_PATH.is_file()


def verified() -> bool:
    """The STEP is Orbbec's file: its size and sha256 match."""
    if not STEP_PATH.is_file() or STEP_PATH.stat().st_size != SIZE:
        return False
    h = hashlib.sha256()
    with open(STEP_PATH, "rb") as f:
        for chunk in iter(lambda: f.read(1 << 20), b""):
            h.update(chunk)
    return h.hexdigest() == SHA256


def missing() -> str:
    """'' when verified(), so101.camera_present() and the gripper links' other STLs are there; else which are missing
    and how to get them."""
    out = []
    if not verified():
        out.append(f"cad/vendor/gemini_336.step is missing or isn't Orbbec's file: {FETCH}")
    names = {m.name for l in so101.links() if l.name in _GRIPPER_LINKS for m in l.meshes} - set(so101.CAMERA_MESHES)
    if not all((so101.ASSETS_DIR / f"{n}.stl").is_file() for n in names):
        out.append(so101.assets_missing())
    if not so101.camera_present():
        out.append(f"the camera's STLs aren't in cad/vendor/so101/assets: {FETCH}")
    return "; ".join(o for o in out if o)


@functools.cache
def camera_solids() -> list:
    """The STEP's solids (mm, camera frame), minus the FOV markers: every solid whose bounding box reaches more than
    _FOV_REACH past the largest solid's max z. (This V2.0 STEP has none, so it keeps all 20.) Cached: the load is
    slow."""
    from build123d import import_step
    solids = list(import_step(str(STEP_PATH)).solids())
    top = max(solids, key=lambda s: s.volume).bounding_box().max.Z
    return [s for s in solids if s.bounding_box().max.Z <= top + _FOV_REACH]


def _window_z() -> float:
    """The housing's max z among the kept solids: the front window."""
    return max(s.bounding_box().max.Z for s in camera_solids())


def _back_z() -> float:
    """The housing's min z: the back face."""
    return min(s.bounding_box().min.Z for s in camera_solids())


def lens_centres() -> tuple[Vec3, Vec3, Vec3]:
    """The RGB lens, then the depth imagers at -x and +x: each the centre of the largest circular edge on the front
    (centre z within _LENS_Z_TOL of the window) within _LENS_X_TOL of its nominal x, at the window's z."""
    from build123d import GeomType
    zw = _window_z()
    circles = [(e.radius, e.arc_center) for s in camera_solids() for e in s.edges()
               if e.geom_type == GeomType.CIRCLE and abs(e.arc_center.Z - zw) <= _LENS_Z_TOL]
    out = []
    for nominal in _LENS_X:
        near = [(r, c) for r, c in circles if abs(c.X - nominal) <= _LENS_X_TOL]
        _, c = max(near, key=lambda rc: rc[0])
        out.append((c.X, c.Y, zw))
    return tuple(out)


def back_holes() -> tuple[Vec3, Vec3]:
    """The two smallest-radius z-axis cylinders opening on the back face, as axis points on it (x, y, back z), -x
    first."""
    from build123d import GeomType
    from OCP.BRepAdaptor import BRepAdaptor_Surface
    zb = _back_z()
    found = []
    for s in camera_solids():
        for f in s.faces():
            if f.geom_type != GeomType.CYLINDER or f.bounding_box().min.Z > zb + 0.5:
                continue
            cyl = BRepAdaptor_Surface(f.wrapped).Cylinder()
            d = cyl.Axis().Direction()
            if abs(d.Z()) > 0.999:
                p = cyl.Axis().Location()
                found.append((cyl.Radius(), p.X(), p.Y()))
    r_min = min(r for r, _, _ in found)
    holes = sorted({(round(x, 3), round(y, 3)) for r, x, y in found if abs(r - r_min) < 1e-3})
    if len(holes) != 2:
        raise ValueError(f"expected two back holes of radius {r_min:.2f}, found {holes}")
    return tuple((x, y, zb) for x, y in holes)


def receptacle():
    """The USB-C receptacle's solid: the one kept solid whose bounding box is _RECEPTACLE (x, y, z) to
    _RECEPTACLE_TOL."""
    hits = []
    for s in camera_solids():
        b = s.bounding_box()
        size = (b.max.X - b.min.X, b.max.Y - b.min.Y, b.max.Z - b.min.Z)
        if all(abs(a - w) <= _RECEPTACLE_TOL for a, w in zip(size, _RECEPTACLE)):
            hits.append(s)
    if len(hits) != 1:
        raise ValueError(f"expected one receptacle solid of {_RECEPTACLE}, found {len(hits)}")
    return hits[0]


def usb_port() -> Vec3:
    """The USB-C receptacle's mouth, facing +x: (its bounding box's max x, centre y, centre z). It is recessed in the
    +x end's notch, with the STEP's dust cap (a thin solid) seated in it."""
    b = receptacle().bounding_box()
    return (b.max.X, (b.min.Y + b.max.Y) / 2, (b.min.Z + b.max.Z) / 2)


def write_assets(dest: Path | None = None) -> list[Path]:
    """Write gemini_336.stl (binary, metres, camera frame) into dest (default so101.ASSETS_DIR): every kept solid, meshed
    at _STL_TOL. ValueError (naming the sha256) unless the STEP is Orbbec's file. Task C4 adds the
    bracket's STL."""
    if not verified():
        raise ValueError(f"{STEP_PATH} is not the expected file (size {SIZE}, sha256 {SHA256})")
    from cad import twin_jaw, urdf
    dest = Path(dest) if dest is not None else so101.ASSETS_DIR
    dest.mkdir(parents=True, exist_ok=True)
    path = dest / "gemini_336.stl"
    tol = (_STL_TOL[0] / 1000, _STL_TOL[1])
    urdf.write_stl([twin_jaw.metres(s) for s in camera_solids()], path, tol)
    return [path]


def main(argv=None) -> int:
    """`python -m cad.wrist_camera`: write the camera's STL (write_assets) and print the measured features."""
    import argparse
    argparse.ArgumentParser(prog="python -m cad.wrist_camera", description=main.__doc__).parse_args(argv)
    if not step_present():
        print(FETCH)
        return 1
    try:
        paths = write_assets()
    except ValueError as e:
        print(e)
        return 2
    for p in paths:
        print(p)
    sizes = [s.bounding_box() for s in camera_solids()]
    print("housing", tuple(round(max(getattr(b.max, a) for b in sizes) - min(getattr(b.min, a) for b in sizes), 2)
                           for a in "XYZ"))
    print("lens_centres", [tuple(round(v, 2) for v in c) for c in lens_centres()])
    print("back_holes", [tuple(round(v, 2) for v in c) for c in back_holes()])
    print("usb_port", tuple(round(v, 2) for v in usb_port()))
    return 0


if __name__ == "__main__":
    sys.exit(main())
