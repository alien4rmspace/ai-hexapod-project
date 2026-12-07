"""The wrist camera as a part (spec C1 of the 2026-12-03 wrist-camera design): the Orbbec Gemini 336, read from
Orbbec's own STEP (`so101.CAMERA_FETCH`, kept out of git in cad/vendor/). `python -m cad.wrist_camera` writes its STL
(metres, in the camera frame) into so101.ASSETS_DIR.

Units: mm, except in the written STL. The camera frame is the STEP's: +z the optical axis (out of the front window),
x the 89.5 mm length (the USB-C receptacle toward +x), y the 25 mm height. The measuring functions read the STEP; their
results are what cad.params' CAMERA_* constants hold (tests/cad/test_wrist_camera.py keeps them equal).

Rays, views and clearances (spec C3, C5), in the gripper link's frame ("the gripper frame", mm; so101 and the STLs are
in m, converted here):
- the camera's pose (`CameraPose`, `camera_rotation`, `pose_matrix`), its lenses (`lens_points`) and their fields of
  view (`in_view`); `segments_hit` casts rays against triangles; the stowed camera's look-ahead axis rule
  (`look_axis_ok`, `look_axes_ok`: spec C4, which cad.arm's look_ahead holds the stow to);
- the camera as the pose search sees it (`camera_package`): its STL's convex hull (`hull_tris`, ruling R2), the
  right-angle USB-C plug's head and the cable's first run (ruling P14), and the bracket as a slab over its back (ruling
  R9);
- the gripper's meshes from so101.links()' visual entries: the palm and its servo (`gripper_tris`), each finger, a jaw
  with its two blades, at a gripper angle (`finger_tris`, over `gripper_degrees`), and the wrist at roll 0
  (`wrist_tris`);
- the grasp view (`grasp_view`, `GraspView`: spec C3, rulings R4 to R6, M4) and the clearances from the fingers over
  the gripper's range (`jaw_clearance_mm`) and from the wrist over the wrist roll's (`wrist_roll_clearance_mm`, ruling
  P2); the colour frame with the jaws open (`open_view_hidden`: M8, ruling P17);
- the camera's pose on the raised SO-101-style mount (spec C2, C3; M1 to M5, M8): `camera_pose_search` measures it,
  cad.params' CAMERA_SIDE, CAMERA_PORT, CAMERA_TILT_DEG and CAMERA_POSE hold it (`stored_pose`), and it is reported
  against the stow's |y| band (`stow_half_width_mm`, `stow_band_mm`; rulings R11, P14).
"""
from __future__ import annotations

import functools
import hashlib
import itertools
import math
import sys
from collections.abc import Iterator
from dataclasses import dataclass
from pathlib import Path

import numpy as np

from cad import params as P
from cad import so101
from hexapod import arm as shared
from hexapod.cad_props import Inertial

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
    and how to get them, each file or fetch named once: the STEP's (which also builds the camera's STLs), else the
    camera's STLs alone, then the gripper links' other STLs (so101.assets_missing, but for the camera's)."""
    out = []
    if not verified():
        out.append(f"cad/vendor/gemini_336.step is missing or isn't Orbbec's file: {FETCH}")
    elif not so101.camera_present():
        out.append(f"the camera's STLs aren't in cad/vendor/so101/assets: {FETCH}")
    names = ({m.name for l in so101.links() if l.name in so101.GRIPPER_LINKS for m in l.meshes}
             - set(so101.CAMERA_MESHES))
    if not all((so101.ASSETS_DIR / f"{n}.stl").is_file() for n in names):
        out.append(so101.assets_missing(camera=False))
    return "; ".join(o for o in out if o)


def stale_gripper_stls() -> list[str]:
    """The twin gripper's generated STLs (so101.TWIN_MESHES in so101.ASSETS_DIR; python -m cad.twin_jaw writes them, in
    m, each in its mesh frame) that no longer match the parts as built (cad.twin_jaw.parts): each message names the file
    and the fetch (so101.TWIN_FETCH). The camera's clearances (_link_tris) read these STLs, where the sim's solids
    (cad.arm.mesh_solid) are built live, so a stale one would pass the camera against geometry the sim doesn't have
    (final review M4). An STL matches when its vertex bounding box spans the built solid's over 1000 to within the
    mesh's deflection, urdf.VISUAL_TOL[0] / 1000 m (the mesh's nodes lie on the surface, so its box lies inside the
    solid's, at most that far in), as tests/cad/test_twin_jaw.py's test_gripper_stls_are_current holds it. Needs the
    official STEPs (the parts are built from them)."""
    from cad import twin_jaw, urdf
    tol, slack, out = urdf.VISUAL_TOL[0] / 1000, 1e-6, []
    for name, part in twin_jaw.parts().items():
        path = so101.ASSETS_DIR / f"{name}.stl"
        if not path.is_file():
            out.append(f"{path.name} is missing: {so101.TWIN_FETCH}")
            continue
        v = _stl_m(path).reshape(-1, 3)
        lo, hi = v.min(axis=0), v.max(axis=0)
        box = part.solid.bounding_box()
        want_lo, want_hi = np.array(tuple(box.min)) / 1000, np.array(tuple(box.max)) / 1000
        if not (np.all(lo >= want_lo - slack) and np.all(lo <= want_lo + tol + slack)
                and np.all(hi <= want_hi + slack) and np.all(hi >= want_hi - tol - slack)):
            out.append(f"{path.name} spans {lo.round(4)}..{hi.round(4)} m, the part {want_lo.round(4)}.."
                       f"{want_hi.round(4)} m: stale, {so101.TWIN_FETCH}")
    return out


def _stl_m(path) -> np.ndarray:
    """A binary STL's triangles (n, 3, 3), in its own units (m for the generated meshes)."""
    from cad.arm import _stl_triangles
    return _stl_triangles(path)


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
    """Write into dest (default so101.ASSETS_DIR), binary, metres: gemini_336.stl, every kept solid in the camera frame
    meshed at _STL_TOL; then wrist_cam_bracket.stl, the bracket (cad.parts.wrist_cam_bracket) in the gripper frame (its
    mesh pose is the identity) meshed at cad.urdf.VISUAL_TOL, as the gripper's printed parts. ValueError (naming the
    sha256) unless the STEP is Orbbec's file."""
    if not verified():
        raise ValueError(f"{STEP_PATH} is not the expected file (size {SIZE}, sha256 {SHA256})")
    from cad import twin_jaw, urdf
    from cad.parts import wrist_cam_bracket
    dest = Path(dest) if dest is not None else so101.ASSETS_DIR
    dest.mkdir(parents=True, exist_ok=True)
    path, bracket = dest / "gemini_336.stl", dest / f"{wrist_cam_bracket.NAME}.stl"
    urdf.write_stl([twin_jaw.metres(s) for s in camera_solids()], path, (_STL_TOL[0] / 1000, _STL_TOL[1]))
    urdf.write_stl([twin_jaw.metres(wrist_cam_bracket.build().solid)], bracket,
                   (urdf.VISUAL_TOL[0] / 1000, urdf.VISUAL_TOL[1]))
    return [path, bracket]


def camera_inertial() -> Inertial:
    """The wrist camera's parts as one inertial in the gripper frame, SI (spec C6 of the 2026-12-03 wrist-camera design;
    P.CAMERA_INERTIAL is its measured value), each part once:
    - the camera: VENDOR["gemini_336"].mass_g spread evenly through camera_solids() (one density over their total
      volume), at the stored pose;
    - the bracket (cad.parts.wrist_cam_bracket) at its printed density (cad.part.effective_density);
    - its four screws, P.M3_SCREW_G_PER_MM per mm of length, each a point mass at its mid-length: the camera screws'
      heads on their counterbores' floors (P.CAMERA_BRACKET_T out from each back hole's datum), running into the camera;
      the boss screws' heads on the foot's outer face (P.CAMERA_BOSS_H + P.CAMERA_BRACKET_T out from each boss's
      datum), running -y into the boss;
    - two P.M3_NUT_MASS_G nuts, each at the middle of its boss's slot (cad.parts.gripper_palm.camera_slots).
    The palm's bosses are in P.TWIN_INERTIALS' palm, not here."""
    from build123d import Location
    from cad.mass_report import combine, solid_inertial
    from cad.part import effective_density
    from cad.parts import gripper_palm, wrist_cam_bracket
    pose = pose_matrix(stored_pose())
    place = wrist_cam_bracket._camera_location(pose)
    solids = camera_solids()
    rho = P.VENDOR["gemini_336"].mass_g * 1e-3 / (sum(s.volume for s in solids) * 1e-9)       # kg/m^3
    part = wrist_cam_bracket.build()
    items = [solid_inertial(s.moved(place), rho) for s in solids]
    items.append(solid_inertial(part.solid, effective_density(part)))
    t = P.CAMERA_BRACKET_T
    # (datum, where the screw's head sits along it, the screw's direction of run along it: +1 or -1), then its length
    seats = [(part.datums[f"camera_hole_{k}"], -t, 1.0) for k in range(2)]
    seats += [(part.datums[f"boss_{k}"], P.CAMERA_BOSS_H + t, -1.0) for k in range(2)]
    for (axis, head, run), length in zip(seats, part.screws):
        at = np.array(tuple(axis.position)) + np.array(tuple(axis.direction)) * (head + run * length / 2)
        items.append(Inertial(length * P.M3_SCREW_G_PER_MM * 1e-3, tuple(float(v) * 1e-3 for v in at), (0.0,) * 6))
    for slot in gripper_palm.camera_slots():
        at = (slot * Location((0.0, 0.0, slot.depth / 2))).position
        items.append(Inertial(P.M3_NUT_MASS_G * 1e-3, (at.X * 1e-3, at.Y * 1e-3, at.Z * 1e-3), (0.0,) * 6))
    return combine(items)


# --- rays, views and clearances (spec C3, C5) ---

RAY_GRID = 4.0           # mm between ray targets: the gap's rows and the points along them, the item faces' grid
RAY_START = 0.5          # mm in front of a lens, along the optical axis, where its rays start
SAMPLE = 0.5             # mm: the wrist roll clearance's sampling: every point of either surface lies within SAMPLE / 2
                         # of a sample (_samples), so the sampled distance less SAMPLE is a lower bound (ruling P11)
POSE_TOL = 1e-9          # CameraPose: its quaternion's rotation may differ from camera_rotation's by this much, no more
LEAF = 16                # segments_hit tests the triangles in runs of this many, each first by its box (a tree of the
                         # boxes above them: its nodes of 256 triangles are the brief's chunks)
HIT_T = 1e-9             # segments_hit: a triangle counts where it crosses a segment strictly inside, t in
                         # (HIT_T, 1 - HIT_T)
BOX_PAD = 1e-6           # mm: segments_hit grows each run's box by this, so no crossing is lost to float noise
PAIR_BATCH = 512         # segments_hit tests this many (segment, run) pairs at once, exactly
DEGENERATE = 1e-12       # Moller-Trumbore's determinant under this: the segment runs in the triangle's plane (no
                         # crossing)
ROLL_LEVELS = 10         # wrist_roll_clearance_mm sorts the wrist's samples into 2**this bins of azimuth (0.35 deg
                         # each) under a binary tree of them; an arc's end bins count whole, so the value can come out
                         # low by the bin's width times the radius: 0.23 mm at the wrist's 38 mm, on the safe side
ROLL_COARSE = 2.0        # mm: wrist_roll_clearance_mm first samples the triangles so that every point lies within this
                         # of a sample, and samples finely only the triangles those can't rule out
ROLL_SEED = 256          # wrist_roll_clearance_mm measures first this many sample points nearest the wrist's (r, z) box
FINGERS = {"jaw_a": "moving_jaw_so101_v1", "jaw_b": so101.JAW_B}   # finger -> its link: the jaw and its two blades
FACE_Y_MARGIN = 0.5      # mm: a finger's faces (_faces) are its triangles every corner of which lies more than this
                         # past the gear band's servo-side face, y > P.TWIN_GEAR_Y + this (ruling P12): the jaws' gear
                         # teeth stay in mesh, 0.14 to 0.16 mm apart, at every degree
APART_MM = RAY_GRID      # mm: the fingers are apart (_apart) where their faces are at least this far apart, one ray
                         # grid step (ruling P12)
_GRIPPER_JOINT = "gripper"       # the gripper servo's joint on so101.links()
_ROLL_JOINT = "wrist_roll"       # the wrist roll's joint: it turns the gripper link about its frame's z
_Z = np.array([0.0, 0.0, 1.0])   # the wrist roll's axis in the gripper frame, through its origin
_BOX_FACES = ((0, 2, 1), (0, 3, 2), (4, 5, 6), (4, 6, 7), (0, 1, 5), (0, 5, 4),
              (1, 2, 6), (1, 6, 5), (2, 3, 7), (2, 7, 6), (3, 0, 4), (3, 4, 7))   # _box_tris' 12 faces, outward
CORNER_SIGNS = np.array(list(itertools.product((-1.0, 1.0), repeat=3)))   # a box's 8 corners, in half sizes


@dataclass(frozen=True)
class CameraPose:
    """The camera's pose on the gripper: its frame's origin and axes in the gripper frame. Build one with make_pose. The
    quaternion must agree with (side, port, tilt_deg), through camera_rotation, to POSE_TOL: else ValueError."""
    side: int        # +1 on the gripper's +y side, -1 on its -y side
    port: int        # +1 when the USB-C end points to the gripper's +x, -1 to its -x
    tilt_deg: float  # the optical axis's lean from the gripper's -z toward the gap (-side y)
    pos: Vec3        # mm, gripper frame: the camera frame's origin
    quat: Quat       # (w, x, y, z): the camera frame's rotation in the gripper frame (camera_rotation's)

    def __post_init__(self):
        if self.side not in (-1, 1) or self.port not in (-1, 1):
            raise ValueError(f"CameraPose: side and port are each +1 or -1, not {self.side} and {self.port}")
        off = float(np.abs(shared._quat_matrix(self.quat)
                           - camera_rotation(self.side, self.port, self.tilt_deg)).max())
        if off > POSE_TOL:
            raise ValueError(f"CameraPose: quat {self.quat} is not camera_rotation({self.side}, {self.port}, "
                             f"{self.tilt_deg}) (off by {off:.3g}): build it with make_pose")


def camera_rotation(side: int, port: int, tilt_deg: float) -> np.ndarray:
    """The camera frame's axes in the gripper frame, as columns: x_cam = (port, 0, 0) (its length along the closing
    axis, the USB-C end toward port x), z_cam = (0, -side sin t, -cos t) (the optical axis down the fingers, leaning t
    toward the gap from the camera's side) and y_cam = z_cam x x_cam."""
    t = math.radians(tilt_deg)
    x = np.array([float(port), 0.0, 0.0])
    z = np.array([0.0, -side * math.sin(t), -math.cos(t)])
    return np.column_stack([x, np.cross(z, x), z])


def make_pose(side: int, port: int, tilt_deg: float, pos) -> CameraPose:
    """The CameraPose at pos (mm, gripper frame) turned by camera_rotation(side, port, tilt_deg)."""
    from cad.finray_fit import _quat
    return CameraPose(int(side), int(port), float(tilt_deg), tuple(float(v) for v in pos),
                      _quat(camera_rotation(side, port, tilt_deg)))


def pose_matrix(pose: CameraPose) -> np.ndarray:
    """The camera frame in the gripper frame (4x4, mm)."""
    return shared._pose(pose.pos, pose.quat)


def lens_points(pose: CameraPose) -> np.ndarray:
    """The three lenses' centres in the gripper frame (3, 3), mm: the RGB lens, then the depth imagers at camera -x and
    +x (P.CAMERA_RGB_LENS, P.CAMERA_DEPTH_LENSES)."""
    m = pose_matrix(pose)
    return np.array([P.CAMERA_RGB_LENS, *P.CAMERA_DEPTH_LENSES]) @ m[:3, :3].T + m[:3, 3]


def in_view(d: np.ndarray, fov_deg: tuple[float, float]) -> np.ndarray:
    """Whether each direction d (n, 3), in the camera's axes, is inside a lens's field of view (fov_deg: along camera x,
    then y, full angles): d_z > 0, |atan2(d_x, d_z)| <= fov_x / 2 and |atan2(d_y, d_z)| <= fov_y / 2."""
    d = np.asarray(d, dtype=float).reshape(-1, 3)
    half_x, half_y = (math.radians(a) / 2 for a in fov_deg)
    return ((d[:, 2] > 0) & (np.abs(np.arctan2(d[:, 0], d[:, 2])) <= half_x)
            & (np.abs(np.arctan2(d[:, 1], d[:, 2])) <= half_y))


def look_axes_ok(axes: np.ndarray) -> np.ndarray:
    """(n,) bool: whether each optical axis (n, 3), in the torso frame, looks ahead as the stowed camera must (spec C4):
    it points down (z < 0) and its plan view, (x, y), lies within P.CAMERA_LOOK_YAW_MAX_DEG of +x (x > 0: an axis
    straight down has no plan view and fails)."""
    a = np.asarray(axes, dtype=float).reshape(-1, 3)
    yaw = np.degrees(np.arctan2(a[:, 1], a[:, 0]))
    return (a[:, 2] < 0) & (a[:, 0] > 0) & (np.abs(yaw) <= P.CAMERA_LOOK_YAW_MAX_DEG)


def look_axis_ok(axis: np.ndarray) -> bool:
    """Whether the optical axis (3,), in the torso frame, looks ahead (look_axes_ok: down, and in plan view within
    P.CAMERA_LOOK_YAW_MAX_DEG of +x; spec C4)."""
    return bool(look_axes_ok(axis)[0])


def _tris(tris) -> np.ndarray:
    """Triangles as a float array (n, 3, 3)."""
    return np.asarray(tris, dtype=float).reshape(-1, 3, 3)


def _moved(tris: np.ndarray, t: np.ndarray) -> np.ndarray:
    """Triangles (or points) moved by the 4x4 transform t."""
    return tris @ t[:3, :3].T + t[:3, 3]


def _box_tris(lo, hi) -> np.ndarray:
    """The box [lo, hi] (corner points, mm) as 12 outward triangles."""
    (x0, y0, z0), (x1, y1, z1) = lo, hi
    c = np.array([(x0, y0, z0), (x1, y0, z0), (x1, y1, z0), (x0, y1, z0),
                  (x0, y0, z1), (x1, y0, z1), (x1, y1, z1), (x0, y1, z1)], dtype=float)
    return c[np.array(_BOX_FACES)]


def _spread10(v: np.ndarray) -> np.ndarray:
    """Each 10-bit integer's bits moved to every third place (a Z-order code's one axis)."""
    v = v.astype(np.int64)
    v = (v | (v << 16)) & 0x030000FF
    v = (v | (v << 8)) & 0x0300F00F
    v = (v | (v << 4)) & 0x030C30C3
    return (v | (v << 2)) & 0x09249249


def _coherent(tris: np.ndarray) -> np.ndarray:
    """The triangles reordered along a Z-order curve of their centroids (1024 cells along the largest extent), so that
    a run of them lies close together and segments_hit's runs have tight boxes. Any rigid motion keeps the runs."""
    if len(tris) < 2:
        return tris
    c = tris.mean(axis=1)
    lo = c.min(axis=0)
    size = float((c.max(axis=0) - lo).max()) or 1.0
    cell = np.minimum((c - lo) / size * 1023, 1023).astype(np.int64)
    code = _spread10(cell[:, 0]) | (_spread10(cell[:, 1]) << 1) | (_spread10(cell[:, 2]) << 2)
    return tris[np.argsort(code, kind="stable")]


def _crosses_box(p: np.ndarray, d: np.ndarray, lo: np.ndarray, hi: np.ndarray) -> np.ndarray:
    """Whether each segment p + t d, t in [0, 1], meets its box [lo, hi] (all (n, 3), paired): the slab test."""
    flat = d == 0.0
    inside = (p >= lo) & (p <= hi)
    with np.errstate(divide="ignore", invalid="ignore"):
        t1, t2 = (lo - p) / d, (hi - p) / d
    near = np.where(flat, np.where(inside, -np.inf, np.inf), np.minimum(t1, t2))
    far = np.where(flat, np.where(inside, np.inf, -np.inf), np.maximum(t1, t2))
    return np.maximum(near.max(axis=1), 0.0) <= np.minimum(far.min(axis=1), 1.0)


def _cross(a: np.ndarray, b: np.ndarray) -> np.ndarray:
    """a x b over the last axis, broadcast."""
    return np.stack([a[..., 1] * b[..., 2] - a[..., 2] * b[..., 1], a[..., 2] * b[..., 0] - a[..., 0] * b[..., 2],
                     a[..., 0] * b[..., 1] - a[..., 1] * b[..., 0]], axis=-1)


def _crossings(o: np.ndarray, d: np.ndarray, v0: np.ndarray, e1: np.ndarray, e2: np.ndarray) -> np.ndarray:
    """Moller-Trumbore: whether segments o + t d (b, 1, 3) cross triangles v0 + u e1 + v e2 (b, c, 3) strictly inside,
    t in (HIT_T, 1 - HIT_T), the triangle's edges included: (b, c) bool."""
    h = _cross(d, e2)
    a = (e1 * h).sum(axis=-1)
    s = o - v0
    qv = _cross(s, e1)
    with np.errstate(divide="ignore", invalid="ignore"):
        f = 1.0 / a
        u = f * (s * h).sum(axis=-1)
        v = f * (d * qv).sum(axis=-1)
        t = f * (e2 * qv).sum(axis=-1)
        return (np.abs(a) > DEGENERATE) & (u >= 0) & (v >= 0) & (u + v <= 1) & (t > HIT_T) & (t < 1 - HIT_T)


def segments_hit(starts: np.ndarray, ends: np.ndarray, tris: np.ndarray) -> np.ndarray:
    """(n,) bool: whether a triangle (tris, (m, 3, 3)) crosses each segment starts[i] -> ends[i] strictly inside it
    (t in (HIT_T, 1 - HIT_T): a segment that ends on a triangle isn't blocked by it). Moller-Trumbore, vectorised. The
    triangles go in runs of LEAF (fewer where there are fewer triangles), each run's box (grown by BOX_PAD)
    slab-tested against the segments and only the survivors tested exactly. The boxes are culled as a tree: pairs of
    run boxes under a box round both, and so up to one box round all (its nodes of 256 triangles are the brief's
    chunks); a segment is tried against a box only where it met the box above it. The runs follow the triangles'
    order: a spatially coherent one (_coherent's, as the link meshes here are) keeps their boxes tight."""
    p = np.asarray(starts, dtype=float).reshape(-1, 3)
    q = np.asarray(ends, dtype=float).reshape(-1, 3)
    tris = _tris(tris)
    hit = np.zeros(len(p), dtype=bool)
    if not len(p) or not len(tris):
        return hit
    size = min(LEAF, len(tris))
    n = -(-len(tris) // size)
    t = np.concatenate([tris, np.repeat(tris[-1:], n * size - len(tris), axis=0)]).reshape(n, size, 3, 3)
    levels = [(t.min(axis=(1, 2)) - BOX_PAD, t.max(axis=(1, 2)) + BOX_PAD)]
    while len(levels[-1][0]) > 1:
        lo, hi = levels[-1]
        if len(lo) % 2:
            lo, hi = np.vstack([lo, lo[-1:]]), np.vstack([hi, hi[-1:]])
        levels.append((np.minimum(lo[0::2], lo[1::2]), np.maximum(hi[0::2], hi[1::2])))
    d = q - p
    node, seg = np.zeros(len(p), dtype=int), np.arange(len(p))
    for level in range(len(levels) - 1, -1, -1):
        lo, hi = levels[level]
        keep = _crosses_box(p[seg], d[seg], lo[node], hi[node])
        node, seg = node[keep], seg[keep]
        if level:
            node, seg = np.concatenate([2 * node, 2 * node + 1]), np.concatenate([seg, seg])
            inside = node < len(levels[level - 1][0])
            node, seg = node[inside], seg[inside]
    v0 = t[:, :, 0]
    e1, e2 = t[:, :, 1] - v0, t[:, :, 2] - v0
    for k in range(0, len(seg), PAIR_BATCH):
        s, c = seg[k:k + PAIR_BATCH], node[k:k + PAIR_BATCH]
        live = ~hit[s]
        s, c = s[live], c[live]
        if len(s):
            hit[s[_crossings(p[s, None], d[s, None], v0[c], e1[c], e2[c]).any(axis=1)]] = True
    return hit


def _stl_mm(name: str) -> np.ndarray:
    """A mesh's STL in so101.ASSETS_DIR as triangles (n, 3, 3), mm in its own frame."""
    from cad.arm import _stl_triangles
    return _stl_triangles(so101.ASSETS_DIR / f"{name}.stl") * 1000.0


def _frozen(a: np.ndarray) -> np.ndarray:
    a.setflags(write=False)
    return a


@functools.cache
def hull_tris() -> np.ndarray:
    """The convex hull of gemini_336.stl's vertices (scipy), as outward triangles (n, 3, 3), mm in the camera frame
    (ruling R2: one clean shell, conservative). Cached."""
    from scipy.spatial import ConvexHull
    v = np.unique(_stl_mm("gemini_336").reshape(-1, 3), axis=0)
    hull = ConvexHull(v)
    t = v[hull.simplices]
    inward = (_cross(t[:, 1] - t[:, 0], t[:, 2] - t[:, 0]) * hull.equations[:, :3]).sum(axis=1) < 0
    t[inward] = t[inward][:, ::-1]
    return _frozen(t)


def _plug_boxes() -> tuple[np.ndarray, np.ndarray]:
    """The right-angle plug's head and the cable's straight run (ruling P14), each a box (12 triangles) in the camera
    frame, mm:
    - the head: P.CAMERA_PLUG_RA's reach from the port (P.CAMERA_USB_PORT, the receptacle's mouth) out along +x (the
      gripper's port x), its width along y centred on the port, and along z from half its thickness in front of the
      port's axis to its length behind it (-z, the camera's back, toward the wrist). It stays within the hull's x
      extent (the mouth at x 32.5, the hull's end at 44.7);
    - the run: P.CAMERA_CABLE_D square, on the head's middle in x and y, P.CAMERA_CABLE_RUN on from the head's back end
      along -z (its bend up the arm comes after: spec C8)."""
    port = np.array(P.CAMERA_USB_PORT)
    reach, width, length, thick = P.CAMERA_PLUG_RA
    end, half = port + (reach / 2, 0.0, -length), P.CAMERA_CABLE_D / 2      # the head's back end, mid x and y
    return (_box_tris(port + (0.0, -width / 2, -length), port + (reach, width / 2, thick / 2)),
            _box_tris(end + (-half, -half, -P.CAMERA_CABLE_RUN), end + (half, half, 0.0)))


def plug_tris(pose: CameraPose) -> tuple[np.ndarray, np.ndarray]:
    """The plug's head and the cable's run (_plug_boxes) in the gripper frame at pose, mm."""
    m = pose_matrix(pose)
    head, run = _plug_boxes()
    return _moved(head, m), _moved(run, m)


@functools.cache
def _bracket_tris() -> np.ndarray:
    """The built bracket (cad.parts.wrist_cam_bracket) tessellated, triangles (n, 3, 3) in the gripper frame, mm.
    Cached."""
    from cad.finray_fit import _mesh_of
    from cad.parts import wrist_cam_bracket
    return _frozen(_mesh_of(wrist_cam_bracket.build().solid))


def bracket_tris(pose: CameraPose) -> np.ndarray:
    """The built bracket (cad.parts.wrist_cam_bracket) and its four screws' heads, triangles (n, 3, 3) in the gripper
    frame, mm, in this order: the bracket; the two camera screws' heads, each M3_HEAD_D square and M3_HEAD_H tall on
    its counterbore's floor over its back hole (P.CAMERA_BACK_HOLES; P.CAMERA_BRACKET_T off the back face, sunk
    P.CAMERA_HEAD_SINK into the plate); the two boss screws' heads (ruling P19), each the
    same on the foot's outer face (the bosses' tops, P.CAMERA_BOSSES' y + P.CAMERA_BOSS_H, + P.CAMERA_BRACKET_T) on its
    boss's axis. The bracket is built for the stored pose (stored_pose): any other is a ValueError."""
    if pose != stored_pose():
        raise ValueError(f"the built bracket fits the stored pose only (P.CAMERA_POSE), not {pose}")
    r, h = P.M3_HEAD_D / 2, P.M3_HEAD_H
    top = P.CAMERA_BACK_HOLES[0][2] - P.CAMERA_BRACKET_T                     # camera z: the counterbores' floors
    camera = [_box_tris((x - r, y - r, top - h), (x + r, y + r, top)) for x, y, _ in P.CAMERA_BACK_HOLES]
    foot = P.CAMERA_BOSSES[0][1] + P.CAMERA_BOSS_H + P.CAMERA_BRACKET_T      # gripper y: the foot's outer face
    boss = [_box_tris((x - r, foot, z - r), (x + r, foot + h, z + r)) for x, _, z in P.CAMERA_BOSSES]
    return np.concatenate([_bracket_tris(), _moved(np.concatenate(camera), pose_matrix(pose)), *boss])


def camera_package(pose: CameraPose, bracket: str = "slab", cable: bool = True) -> np.ndarray:
    """The camera as the pose search sees it, triangles (n, 3, 3) in the gripper frame, mm, in this order:
    - the hull (hull_tris);
    - the right-angle plug's head (ruling P14; _plug_boxes);
    - with cable, the cable's straight run (_plug_boxes);
    - with bracket "slab", the bracket as one slab over the camera's back face (the hull's footprint),
      P.CAMERA_BRACKET_T + P.M3_HEAD_H thick (the plate and the screws' heads, sunk P.CAMERA_HEAD_SINK into its
      P.CAMERA_PLATE_T; ruling R9);
    - with bracket "part", the built bracket and its four screws' heads (bracket_tris: the camera screws' and the boss
      screws'). The bracket is built for the stored pose (stored_pose): "part" at any other pose is a ValueError.
    ValueError for any other bracket."""
    if bracket not in ("slab", "part"):
        raise ValueError(f"no bracket {bracket!r}: camera_package takes 'slab' or 'part'")
    if bracket == "part" and pose != stored_pose():
        raise ValueError(f"the built bracket fits the stored pose only (P.CAMERA_POSE), not {pose}")
    hull = hull_tris()
    lo, hi = hull.reshape(-1, 3).min(axis=0), hull.reshape(-1, 3).max(axis=0)
    head, run = _plug_boxes()
    parts = [hull, head] + ([run] if cable else [])
    if bracket == "slab":
        parts.append(_box_tris((lo[0], lo[1], lo[2] - P.CAMERA_BRACKET_T - P.M3_HEAD_H), (hi[0], hi[1], lo[2])))
        return _moved(np.concatenate(parts), pose_matrix(pose))
    return np.concatenate([_moved(np.concatenate(parts), pose_matrix(pose)), bracket_tris(pose)])


def fit_collision_box() -> tuple:
    """The camera package's collision boxes (P.CAMERA_COLLISION; spec C7), two ARM_COLLISION entries ("box", half
    sizes, centre, quaternion) in the gripper frame, mm: (the hull with the bracket and its screws' heads, the plug's
    head with the cable's run). Each is cad.finray_fit's fit (`_box`) over its vertices of
    camera_package(stored_pose(), "part"), in the camera's axes: the centre to the nearest 0.1, the half sizes up to
    the 0.1 that still covers. One box over all of it has empty corners that the forearm meets in the pick."""
    from cad.finray_fit import _box
    pose = stored_pose()
    axes = pose_matrix(pose)[:3, :3]
    head, run = _plug_boxes()
    body = np.concatenate([_moved(hull_tris(), pose_matrix(pose)).reshape(-1, 3), bracket_tris(pose).reshape(-1, 3)])
    plug = np.concatenate([_moved(head, pose_matrix(pose)).reshape(-1, 3), _moved(run, pose_matrix(pose)).reshape(-1, 3)])
    return _box(body, axes), _box(plug, axes)


@functools.cache
def _link_tris(link: str) -> np.ndarray:
    """A link's visual meshes (so101.links()' collision=False entries) but CAMERA_MESHES, each distinct (name, pos,
    quat) once, as triangles (n, 3, 3) in the link's frame, mm, in _coherent order. Cached."""
    meshes = next(l for l in so101.links() if l.name == link).meshes
    out, seen = [], set()
    for m in meshes:
        if m.collision or m.name in so101.CAMERA_MESHES or (m.name, m.pos, m.quat) in seen:
            continue
        seen.add((m.name, m.pos, m.quat))
        out.append(_moved(_stl_mm(m.name), shared._pose(np.asarray(m.pos) * 1000.0, m.quat)))
    return _frozen(_coherent(np.concatenate(out)))


def gripper_tris() -> np.ndarray:
    """The `gripper` link's meshes (the palm and the gripper STS3215) but CAMERA_MESHES, each distinct (name, pos, quat)
    once, triangles (n, 3, 3) in the gripper frame, mm. Cached."""
    return _link_tris("gripper")


def finger_tris(deg: float) -> dict[str, np.ndarray]:
    """Each finger (FINGERS: "jaw_a", "jaw_b"), its jaw and its two blades (its link's meshes), triangles (n, 3, 3) in
    the gripper frame, mm, at gripper angle deg (cad.twin_jaw.jaw_frames: jaw B turns the other way)."""
    from cad import twin_jaw
    frames = twin_jaw.jaw_frames(float(deg))
    return {finger: _moved(_link_tris(link), frames[link]) for finger, link in FINGERS.items()}


@functools.cache
def wrist_tris() -> np.ndarray:
    """The `wrist` link's meshes (the wrist-roll STS3215 and the bracket), triangles (n, 3, 3) in the gripper frame at
    wrist roll 0, mm (hexapod.arm.link_transforms). Cached."""
    t = shared.link_transforms(np.zeros(len(shared.ARM_JOINTS)))
    rel = np.linalg.inv(t["gripper"]) @ t["wrist"]
    rel[:3, 3] *= 1000.0
    return _frozen(_moved(_link_tris("wrist"), rel))


def gripper_degrees() -> np.ndarray:
    """The gripper angles (deg) the views and the jaw clearance are taken at: the gripper joint's range's closed end
    (so101.links()), every whole degree inside it, and its open end."""
    lo, hi = (round(math.degrees(v), 9)
              for v in next(l.range_rad for l in so101.links() if l.joint == _GRIPPER_JOINT and l.mimic is None))
    inside = [float(d) for d in range(math.ceil(lo), math.floor(hi) + 1) if lo < d < hi]
    return np.array([lo, *inside, hi])


def _gap(lo1, hi1, lo2, hi2):
    """The gap between intervals [lo1, hi1] and [lo2, hi2] (0 where they overlap), broadcast."""
    return np.maximum(0.0, np.maximum(lo2 - hi1, lo1 - hi2))


def _box_gap(lo_a, hi_a, lo_b, hi_b):
    """The distance between boxes [lo_a, hi_a] and [lo_b, hi_b] ((..., 3) corners), broadcast: no two points in them
    lie nearer."""
    return np.linalg.norm(_gap(lo_a, hi_a, lo_b, hi_b), axis=-1)


def _about(tris: np.ndarray, axis: np.ndarray) -> tuple[np.ndarray, ...]:
    """Per triangle, its extent along `axis` (unit, through the origin) and its distance from it: (along lo, along hi,
    radius lo, radius hi), the same at every turn about the axis. Radius lo is the distance from the origin to the
    triangle projected square to the axis (finray_fit._point_tri), 0 where that projection is degenerate."""
    from cad.finray_fit import _point_tri
    along = tris @ axis
    flat = tris - along[..., None] * axis
    with np.errstate(all="ignore"):
        near = np.linalg.norm(_point_tri(np.zeros((len(tris), 3)), flat), axis=1)
    return along.min(axis=1), along.max(axis=1), np.nan_to_num(near, nan=0.0), np.linalg.norm(flat, axis=2).max(axis=1)


def _least(a: np.ndarray, b: np.ndarray, best: float) -> float:
    """The least distance between triangles a and b (n, 3, 3) if it is under best, exactly (finray_fit._tri_distance,
    0 where they cross; a pair it gives no number for, NaN, counts as 0, the safe side); else best. Only the pairs
    whose boxes lie nearer than best are measured: each side is first cut to the triangles whose boxes come nearer than
    best to the other side's whole box (twice, the boxes shrinking)."""
    from cad.finray_fit import _tri_distance
    lo_a, hi_a, lo_b, hi_b = a.min(axis=1), a.max(axis=1), b.min(axis=1), b.max(axis=1)
    for _ in range(2):
        keep_a = _box_gap(lo_a, hi_a, lo_b.min(axis=0), hi_b.max(axis=0)) < best
        a, lo_a, hi_a = a[keep_a], lo_a[keep_a], hi_a[keep_a]
        if not len(a):
            return best
        keep_b = _box_gap(lo_b, hi_b, lo_a.min(axis=0), hi_a.max(axis=0)) < best
        b, lo_b, hi_b = b[keep_b], lo_b[keep_b], hi_b[keep_b]
        if not len(b):
            return best
    rows = max(1, 1_000_000 // max(len(b), 1))
    for k in range(0, len(a), rows):
        i, j = np.nonzero(_box_gap(lo_a[k:k + rows, None], hi_a[k:k + rows, None], lo_b[None], hi_b[None]) < best)
        if len(i):
            d = _tri_distance(a[k + i], b[j])
            best = min(best, float(np.nan_to_num(d, nan=0.0).min()))
    return best


@functools.cache
def _finger_about(link: str) -> tuple[np.ndarray, tuple[np.ndarray, ...], tuple[np.ndarray, np.ndarray]]:
    """A finger link's joint axis (unit, its frame's), its triangles' _about ranges and their boxes, in its frame."""
    axis = np.asarray(next(l.axis for l in so101.links() if l.name == link), dtype=float)
    axis = axis / np.linalg.norm(axis)
    tris = _link_tris(link)
    return axis, _about(tris, axis), (tris.min(axis=1), tris.max(axis=1))


def jaw_clearance_mm(tris: np.ndarray, cap: float | None = None) -> tuple[float, float, str]:
    """(mm, deg, finger): the least distance from tris (n, 3, 3, gripper frame, mm) to either finger (finger_tris'
    meshes) over gripper_degrees(), exact (finray_fit._tri_distance), with the gripper angle and the finger where it
    falls (on a tie, the first in that order); (inf, nan, "") for no triangles. Each finger is taken in its link's
    frame, where it stands still and tris turn about the joint's axis: a triangle's extent along that axis and its
    distance from it don't change, so the pairs that can't come nearer than the best found at the first degree are
    dropped once, and the degrees are taken in the order of their boxes' gap (each skipped once that gap reaches the
    best). The first degree is measured whole, with finray_fit.mesh_distance.

    With a cap (ruling P16), the cap is the first best: only pairs nearer than it are measured, at every degree (none
    whole), so a least under the cap is exact, with its degree and finger, and otherwise the result is (cap, nan, "").
    A check against a threshold (camera_pose_search's step 5) passes and fails as it would uncapped; a clearance
    that is reported is measured uncapped."""
    from cad import twin_jaw
    from cad.finray_fit import mesh_distance
    tris = _tris(tris)
    best = (math.inf if cap is None else float(cap), math.nan, "")
    if not len(tris):
        return (math.inf, math.nan, "")
    degs = gripper_degrees()
    frames = [twin_jaw.jaw_frames(float(d)) for d in degs]
    for finger, link in FINGERS.items():
        axis, (fa0, fa1, fr0, fr1), (flo, fhi) = _finger_about(link)
        mine = _link_tris(link)
        theirs = [_moved(tris, np.linalg.inv(f[link])) for f in frames]       # tris in the link's frame, by degree
        gaps = [float(_box_gap(flo.min(0), fhi.max(0), t.reshape(-1, 3).min(0), t.reshape(-1, 3).max(0)))
                for t in theirs]
        order = np.argsort(gaps, kind="stable")
        first = int(order[0])
        if gaps[first] >= best[0]:              # no degree's boxes come nearer than the other finger did (or the cap)
            continue
        rest = order
        if cap is None:                         # the nearest degree measured whole gives the first best
            d = mesh_distance(theirs[first], mine)
            if d < best[0]:
                best = (d, float(degs[first]), finger)
            rest = order[1:]
        ta0, ta1, tr0, tr1 = _about(theirs[first], axis)
        near_mine = np.hypot(_gap(fa0, fa1, ta0.min(), ta1.max()), _gap(fr0, fr1, tr0.min(), tr1.max())) < best[0]
        near_theirs = np.hypot(_gap(ta0, ta1, fa0.min(), fa1.max()), _gap(tr0, tr1, fr0.min(), fr1.max())) < best[0]
        a = mine[near_mine]
        if not len(a) or not near_theirs.any():
            continue
        for i in rest:
            b = theirs[i][near_theirs]
            if _box_gap(a.min((0, 1)), a.max((0, 1)), b.min((0, 1)), b.max((0, 1))) >= best[0]:
                continue
            d = _least(a, b, best[0])
            if d < best[0]:
                best = (d, float(degs[i]), finger)
    return best


class _RollIndex:
    """The wrist's surface samples (_samples) at roll 0, sorted into 2**ROLL_LEVELS bins of azimuth about the roll axis
    (bin k from -pi + k * bin_width): their points and a cKDTree of them; their (r, z) and its box (lo, hi); slack, the
    most an arc's whole end bin can bring a distance under the true one (the largest radius times bin_width); each
    bin's first sample (off); and a binary tree over the bins: node (level, i) holds bins i * 2**level to
    (i + 1) * 2**level, with its samples' (r, z) box (box_lo, box_hi, at level_off[level] + i; inf for none) and,
    built when first asked for (node), a cKDTree of their (r, z). Node (ROLL_LEVELS, 0) holds them all."""

    def __init__(self, tris: np.ndarray):
        from scipy.spatial import cKDTree
        pts = _samples(tris)
        self.bins = 2 ** ROLL_LEVELS
        self.bin_width = 2 * math.pi / self.bins
        k = np.clip(((np.arctan2(pts[:, 1], pts[:, 0]) + math.pi) / self.bin_width).astype(int), 0, self.bins - 1)
        order = np.argsort(k, kind="stable")
        self.pts, k = pts[order], k[order]
        self.tree = cKDTree(self.pts)
        self.rz = np.column_stack([np.hypot(self.pts[:, 0], self.pts[:, 1]), self.pts[:, 2]])
        self.lo, self.hi = self.rz.min(axis=0), self.rz.max(axis=0)
        self.slack = float(self.hi[0]) * self.bin_width     # the most a sample's (r, z) distance undercuts its least
        self.off = np.searchsorted(k, np.arange(self.bins + 1))
        lo, hi = np.full((self.bins, 2), np.inf), np.full((self.bins, 2), -np.inf)
        some = np.flatnonzero(np.diff(self.off))
        lo[some] = np.minimum.reduceat(self.rz, self.off[some], axis=0)
        hi[some] = np.maximum.reduceat(self.rz, self.off[some], axis=0)
        los, his = [lo], [hi]
        while len(lo) > 1:
            lo, hi = np.minimum(lo[0::2], lo[1::2]), np.maximum(hi[0::2], hi[1::2])
            los.append(lo)
            his.append(hi)
        self.box_lo, self.box_hi = np.concatenate(los), np.concatenate(his)
        self.level_off = np.cumsum([0] + [len(b) for b in los[:-1]])
        self._trees: dict[tuple[int, int], object] = {}

    def node(self, level: int, i: int):
        """Node (level, i)'s cKDTree of its samples' (r, z), built once; None for no samples."""
        from scipy.spatial import cKDTree
        if (level, i) not in self._trees:
            rz = self.rz[self.off[i << level]:self.off[(i + 1) << level]]
            self._trees[level, i] = cKDTree(rz) if len(rz) else None
        return self._trees[level, i]


_ROLL_INDEX: dict[int, tuple[np.ndarray, _RollIndex]] = {}


def _roll_index() -> _RollIndex:
    """wrist_tris()' _RollIndex, kept by the array's identity (a patched wrist_tris gets its own)."""
    w = wrist_tris()
    kept = _ROLL_INDEX.get(id(w))
    if kept is None or kept[0] is not w:
        if len(_ROLL_INDEX) >= 4:
            _ROLL_INDEX.clear()
        kept = _ROLL_INDEX[id(w)] = (w, _RollIndex(_tris(w)))
    return kept[1]


def _runs(n: np.ndarray) -> np.ndarray:
    """0, 1, ..., n[0] - 1, 0, 1, ..., n[1] - 1, ...: each item's place in its run (n >= 0, ints)."""
    return np.arange(int(n.sum())) - np.repeat(np.cumsum(n) - n, n)


def _row_cover(h: np.ndarray, s: float, k: np.ndarray) -> np.ndarray:
    """A bound on how far a point of a triangle lies from _samples' nearest sample: rows h apart parallel to its base
    (its longest edge), samples at most s apart along each row (both ends included), k = 1 / sin of its smaller base
    angle. Take a point u above the row under it and v = h - u under the row over it:
    - the row under it reaches right under it (the rows narrow toward the far corner, which stands over the base, as the
      base is the longest edge), so a sample lies within B1 = sqrt(u^2 + s^2 / 4);
    - the row over it gives sqrt(v^2 + s^2 / 4) where it reaches over the point, and otherwise its end lies within k v.
    The worst point is no farther than max over u of min(B1, max(sqrt(v^2 + s^2 / 4), k v)): the larger of
    sqrt(h^2 + s^2) / 2 (where B1 meets the first, at u = h / 2) and B1 where it meets k v."""
    k2 = k * k
    with np.errstate(all="ignore"):
        u = np.where(k2 > 1.0, (k2 * h - np.sqrt(k2 * h * h + (k2 - 1.0) * s * s / 4)) / (k2 - 1.0),
                     (h * h - s * s / 4) / (2 * h))
    u = np.clip(np.nan_to_num(u, nan=0.0), 0.0, h)
    return np.maximum(np.sqrt(h * h + s * s) / 2, np.sqrt(u * u + s * s / 4))


def _samples(tris: np.ndarray, cover: float = SAMPLE / 2) -> np.ndarray:
    """Points on the triangles (n, 3, 3) such that every point of them lies within `cover` of one (ruling P11): _rows',
    shared corners and edges kept once. (m, 3)."""
    pts, _ = _rows(tris, cover)
    _, kept = np.unique(np.round(pts, 6), axis=0, return_index=True)
    return pts[np.sort(kept)]


def _rows(tris: np.ndarray, cover: float) -> tuple[np.ndarray, np.ndarray]:
    """Points on the triangles (n, 3, 3) such that every point of a triangle lies within `cover` of one of its own: on
    each, rows parallel to its longest edge from that edge to the far corner (both included), and points along each row
    at most cover * sqrt(2) apart (both ends included). Each triangle's rows start cover * sqrt(2) apart and halve until
    _row_cover's bound is within cover. (The points (m, 3), each one's triangle (m,).)"""
    tris = _tris(tris)
    if not len(tris):
        return np.zeros((0, 3)), np.zeros(0, dtype=int)
    edges = np.linalg.norm(tris[:, [1, 2, 0]] - tris, axis=2)        # edge j runs from corner j to corner j + 1
    first = edges.argmax(axis=1)
    t = np.take_along_axis(tris, ((first[:, None] + np.arange(3)) % 3)[:, :, None], axis=1)   # t0-t1 the longest
    base = edges.max(axis=1)
    twice_area = np.linalg.norm(np.cross(t[:, 1] - t[:, 0], t[:, 2] - t[:, 0]), axis=1)
    height = np.divide(twice_area, base, out=np.zeros_like(base), where=base > 0)
    along = np.divide(((t[:, 2] - t[:, 0]) * (t[:, 1] - t[:, 0])).sum(axis=1), base, out=np.zeros_like(base),
                      where=base > 0)                                    # the far corner's foot along the base
    with np.errstate(all="ignore"):
        k = np.hypot(1.0, np.maximum(along, base - along) / height)      # 1 / sin of the smaller base angle
    step = cover * math.sqrt(2.0)
    gaps = np.maximum(np.ceil(height / step - 1e-9), 1).astype(int)    # row gaps per triangle
    for _ in range(64):
        wide = _row_cover(height / gaps, step, k) > cover * (1 + 1e-12)
        if not wide.any():
            break
        gaps[wide] *= 2
    tri = np.repeat(np.arange(len(t)), gaps + 1)
    f = (_runs(gaps + 1) / gaps[tri])[:, None]                             # 0 at the longest edge, 1 at the far corner
    start = t[tri, 0] + f * (t[tri, 2] - t[tri, 0])
    end = t[tri, 1] + f * (t[tri, 2] - t[tri, 1])
    steps = np.maximum(np.ceil((1 - f[:, 0]) * base[tri] / step - 1e-9), 1).astype(int)
    row = np.repeat(np.arange(len(tri)), steps + 1)
    s = (_runs(steps + 1) / steps[row])[:, None]
    return start[row] + s * (end[row] - start[row]), tri[row]


def _about_z(turn: float) -> np.ndarray:
    """The rotation by `turn` (rad) about the roll axis, 3x3."""
    c, s = math.cos(turn), math.sin(turn)
    return np.array([[c, -s, 0.0], [s, c, 0.0], [0.0, 0.0, 1.0]])


def _tree_nodes(start: np.ndarray, stop: np.ndarray, levels: int) -> tuple[np.ndarray, np.ndarray, np.ndarray]:
    """The nodes of a binary tree over 2**levels bins that cover bins [start, stop) exactly (0 <= start <= stop <=
    2**levels), for many ranges at once, at most two a level: (the range's index, the node's level, its index)."""
    left, right = start.astype(np.int64), stop.astype(np.int64)
    which = np.arange(len(left))
    out: list[tuple[np.ndarray, np.ndarray, np.ndarray]] = []
    for level in range(levels + 1):
        take = (left < right) & (left % 2 == 1)
        out.append((which[take], np.full(int(take.sum()), level), left[take]))
        left = left + take
        take = (left < right) & (right % 2 == 1)
        right = right - take
        out.append((which[take], np.full(int(take.sum()), level), right[take]))
        left, right = left // 2, right // 2
    return tuple(np.concatenate(c) for c in zip(*out))


def _arc_records(pts: np.ndarray, w: _RollIndex, lo: float, hi: float) -> tuple[np.ndarray, ...]:
    """Each point's arc, [a - hi, a - lo] (the wrist azimuths the window turns onto its azimuth a), as the fewest tree
    nodes that cover its bins, the end bins whole: (the point's index, the node's level, its index, its index in
    w.box_lo and w.box_hi)."""
    width = hi - lo
    arc = np.mod(np.arctan2(pts[:, 1], pts[:, 0]) - hi + math.pi, 2 * math.pi) / w.bin_width   # its start, in bins
    start = np.minimum(arc.astype(np.int64), w.bins - 1)
    stop = (arc + width / w.bin_width).astype(np.int64) + 1                                     # past its end bin
    n = len(pts)
    ranges, level, node = _tree_nodes(np.concatenate([start, np.zeros(n, np.int64)]),
                                      np.concatenate([np.minimum(stop, w.bins), np.clip(stop - w.bins, 0, start)]),
                                      ROLL_LEVELS)
    return ranges % n, level, node, w.level_off[level] + node


def _roll_each(pts: np.ndarray, w: _RollIndex, lo: float, hi: float, cap: float) -> np.ndarray:
    """Each point's least distance (m,) to the wrist's samples turned by any angle in [lo, hi], as _roll_core measures
    it (at the window's ends, and over its arc's bins), or cap where that is cap or more."""
    rz = np.column_stack([np.hypot(pts[:, 0], pts[:, 1]), pts[:, 2]])
    if hi - lo >= 2 * math.pi:
        return np.minimum(w.node(ROLL_LEVELS, 0).query(rz, distance_upper_bound=cap)[0], cap)
    best = np.full(len(pts), cap)
    for turn in (lo, hi):
        best = np.minimum(best, w.tree.query(pts @ _about_z(-turn).T, distance_upper_bound=cap)[0])
    point, level, node, flat = _arc_records(pts, w, lo, hi)
    keep = _box_gap(rz[point], rz[point], w.box_lo[flat], w.box_hi[flat]) < best[point]
    point, level, node, flat = point[keep], level[keep], node[keep], flat[keep]
    order = np.argsort(flat, kind="stable")
    point, level, node, flat = point[order], level[order], node[order], flat[order]
    _, firsts = np.unique(flat, return_index=True)
    for i, j in zip(firsts, np.append(firsts[1:], len(flat))):
        mine = point[i:j]
        d, _ = w.node(int(level[i]), int(node[i])).query(rz[mine], distance_upper_bound=float(best[mine].max()))
        np.minimum.at(best, mine, d)
    return best


def _roll_least(pts: np.ndarray, w: _RollIndex, lo: float, hi: float, best: float) -> float:
    """The least distance between the points pts (m, 3) and the wrist's samples (w) turned by any angle in [lo, hi]
    (rad) about the roll axis, if it is under best; else best (_roll_core). The ROLL_SEED points nearest the wrist's
    (r, z) box go first, for a low best: the rest are measured only within it, which is quick."""
    near = _box_gap(*(2 * [np.column_stack([np.hypot(pts[:, 0], pts[:, 1]), pts[:, 2]])]), w.lo, w.hi)
    order = np.argsort(near, kind="stable")
    best = _roll_core(pts[order[:ROLL_SEED]], w, lo, hi, best)
    rest = order[ROLL_SEED:]
    rest = rest[near[rest] < best]
    return _roll_core(pts[rest], w, lo, hi, best) if len(rest) else best


def _roll_core(pts: np.ndarray, w: _RollIndex, lo: float, hi: float, best: float) -> float:
    """_roll_least's measure, for any points (m, 3). A pair's least comes at an end of the window, or at
    their (r, z) distance where the window turns the wrist's sample onto the point's azimuth (it does if the sample's
    azimuth lies in the point's arc, [a - hi, a - lo]):
    - each point's (r, z) nearest over all the samples bounds its least from below, and is it over a whole turn; only
      the points whose bound is under the best go on;
    - the window's ends: the points turned back by each end, against the wrist's samples at roll 0 (cKDTree in 3D);
    - the arcs: each point's (r, z) nearest among the samples in its arc's bins (_arc_records), through the fewest tree
      nodes that cover them, each node's points queried at once. The arc's end bins count whole: a sample just outside
      the arc counts at its (r, z) distance, under its true least by at most w.slack."""
    rz = np.column_stack([np.hypot(pts[:, 0], pts[:, 1]), pts[:, 2]])
    bound, _ = w.node(ROLL_LEVELS, 0).query(rz, distance_upper_bound=best)
    keep = bound < best
    if not keep.any():
        return best
    if hi - lo >= 2 * math.pi:
        return min(best, float(bound.min()))
    pts, rz, bound = pts[keep], rz[keep], bound[keep]
    for turn in (lo, hi):
        d, _ = w.tree.query(pts @ _about_z(-turn).T, distance_upper_bound=best)
        best = min(best, float(d.min()))
    keep = bound < best
    if not keep.any():
        return best
    pts, rz = pts[keep], rz[keep]
    point, level, node, flat = _arc_records(pts, w, lo, hi)
    gap = _box_gap(rz[point], rz[point], w.box_lo[flat], w.box_hi[flat])
    keep = gap < best
    point, level, node, flat, gap = point[keep], level[keep], node[keep], flat[keep], gap[keep]
    order = np.lexsort((gap, flat))
    point, level, node, flat, gap = point[order], level[order], node[order], flat[order], gap[order]
    _, firsts = np.unique(flat, return_index=True)
    lasts = np.append(firsts[1:], len(flat))
    for g in np.argsort(gap[firsts], kind="stable"):
        i, j = firsts[g], lasts[g]
        if gap[i] >= best:
            break
        mine = point[i:j][gap[i:j] < best]
        d, _ = w.node(int(level[i]), int(node[i])).query(rz[mine], distance_upper_bound=best)
        best = min(best, float(d.min()))
    return best


def roll_window_deg() -> tuple[float, float]:
    """The wrist_roll joint's range (deg): hexapod.arm.joint_limits()' (P.TWIN_WRIST_ROLL_DEG since ruling S31)."""
    lo, hi = shared.joint_limits()[shared.ARM_JOINTS.index(_ROLL_JOINT)]
    return math.degrees(lo), math.degrees(hi)


def wrist_roll_clearance_mm(tris: np.ndarray) -> float:
    """mm: a lower bound on the least distance between tris (n, 3, 3, gripper frame, mm) and the wrist (wrist_tris) over
    every wrist roll in the joint's range (roll_window_deg, ends included; ruling P2): never above it (ruling P11), and
    at most SAMPLE plus _RollIndex.slack (0.23 mm) under it. It is the sampled distance less SAMPLE: both surfaces are
    sampled so that every point of either lies within SAMPLE / 2 of a sample (_samples, _rows; the wrist's once, in
    _roll_index), so no two surface points lie nearer than their samples less SAMPLE, and the arcs' whole end bins
    (ROLL_LEVELS) can only bring the sampled distance lower.

    At roll t the wrist in the gripper frame is inv(T_gripper(t)) @ T_gripper(0) applied to wrist_tris(): turned by -t
    about the gripper frame's z, through its origin, so the window of turns is (-hi, -lo). The fine samples are
    measured only where the coarse ones can't rule them out:
    - the triangles sampled every ROLL_COARSE (_rows): their least (_roll_least) is the first best, and each one's own
      (_roll_each, capped at the best plus ROLL_COARSE and the slack);
    - a point d from a coarse sample lies no nearer to the turned wrist than that sample's least less d and the slack
      (the least over the window is 1-Lipschitz in the point; the end bins undercut it by at most the slack). Every
      point of a triangle lies within ROLL_COARSE of one of its coarse samples, so only the triangles whose coarse
      least is under the cap are sampled finely, and only the fine samples whose bound is under the best are measured
      (_roll_least).
    inf for no triangles."""
    from scipy.spatial import cKDTree
    tris = _tris(tris)
    if not len(tris):
        return math.inf
    w = _roll_index()
    t_lo, t_hi = (math.radians(v) for v in roll_window_deg())
    lo, hi = -t_hi, -t_lo
    pts, which = _rows(tris, ROLL_COARSE)
    best = _roll_least(pts, w, lo, hi, math.inf)
    cap = best + ROLL_COARSE + w.slack                      # a coarse sample's least only matters under this
    each = _roll_each(pts, w, lo, hi, cap)
    least = np.full(len(tris), np.inf)
    np.minimum.at(least, which, each)
    fine, _ = _rows(tris[least < cap], SAMPLE / 2)
    if len(fine):
        d, i = cKDTree(pts).query(fine)                     # each fine sample's nearest coarse one
        fine = fine[each[i] - d + ROLL_COARSE < cap]        # its least less d and the slack, under the best
        if len(fine):
            best = _roll_least(fine, w, lo, hi, best)
    return best - SAMPLE


Shares = tuple[float, float, float]     # one per lens: the RGB lens, then the depth imagers at camera -x and +x


@dataclass(frozen=True)
class GraspView:
    """grasp_view's result (spec C3). The counts are of rays, a lens to a target, at each degree or pick they are cast
    at. "The open degrees" are those of gripper_degrees() where the fingers are apart (_apart; rulings P8, P12). The
    hidden shares (M4) are per lens, in item_out_of_view's order, of the rays the two fingers hide: only the RGB
    lens's bear on ok, against P.CAMERA_RGB_HIDE_MAX; the depth imagers' are reported."""
    ok: bool
    out_of_view: int         # gap rays whose target is outside its lens's field of view, at the open degrees (R4, P10)
    gap_blocked: int         # gap rays a finger blocks, over the open degrees (P8; reported)
    item_blocked: int        # item rays a finger blocks from the pick's fit to the open end, over the picks; a pick
                             # whose item never fits adds all its rays (reported)
    grip_block: float        # the worst pick's share of its item rays that the palm and both fingers block at its grip
                             # (R5, R6)
    palm_block: float        # the palm's largest share of a degree's gap rays over the open degrees (R5, P8; reported)
    item_depth_mm: tuple[float, float]  # the item's nearest point along the RGB lens's axis, from it: min and max over
                             # the picks (reported; the depth works from P.CAMERA_DEPTH_MIN)
    worst: str               # the RGB lens's worst gap degree and worst (pick, degree) with the depth imagers' shares,
                             # the worst of each other rule that fails, the grip's worst pick, and the items out of view
    item_out_of_view: tuple[int, int, int] = (0, 0, 0)  # per lens (the RGB, then the depth imagers at camera -x and
                             # +x): the item targets outside its field of view, summed over the picks (P10; reported)
    grip_deg: float = math.nan  # the gripper angle at the worst pick's grip (R6; reported); nan where no pick fits
    gap_hidden: Shares = (0.0, 0.0, 0.0)       # per lens: the worst open degree's share of its gap rays hidden (M4)
    item_hidden: Shares = (0.0, 0.0, 0.0)      # per lens: the worst (pick, degree)'s share of its rays to the pick's
                             # item hidden, over each pick's degrees from its fit to the open end; 1.0 for a pick whose
                             # item never fits (M4)
    gap_hidden_all: Shares = (0.0, 0.0, 0.0)   # per lens: gap_hidden's rays pooled over every open degree (reported)
    item_hidden_all: Shares = (0.0, 0.0, 0.0)  # per lens: item_hidden's rays pooled over every pick and degree; a pick
                             # whose item never fits adds its rays once, all hidden (reported)


def _tool_mm() -> np.ndarray:
    """The tool point (so101.site("gripperframe")) in the gripper frame, mm."""
    return np.asarray(so101.site(shared.TOOL_SITE)[1]) * 1000.0


@functools.cache
def _item_boxes() -> tuple[tuple[str, np.ndarray, np.ndarray, np.ndarray], ...]:
    """Per pick pose (cad.arm.pick_poses): (label, centre, axes as columns, half sizes), the P.ARM_ITEM_SIZE box,
    torso-aligned, centred at the tool point plus hexapod.arm.GRASP_OFFSET along the closing axis, in the gripper frame
    (inv(T_gripper(q))), mm. Cached."""
    from cad import arm
    out = []
    for target, ik in arm.pick_poses():
        g, tool = shared.link_transforms(ik.q)["gripper"], shared.tool_transform(ik.q)
        inv = np.linalg.inv(g)
        centre = inv[:3, :3] @ (tool[:3, 3] + shared.GRASP_OFFSET * tool[:3, 2]) + inv[:3, 3]
        out.append((arm._target_text(target), centre * 1000.0, inv[:3, :3].copy(), np.array(P.ARM_ITEM_SIZE) / 2))
    return tuple(out)


def _grid(length: float) -> np.ndarray:
    """Offsets RAY_GRID apart, centred, inset half a step or more from either end of `length`."""
    n = max(int(math.floor(length / RAY_GRID + 1e-9)), 1)
    return (np.arange(n) - (n - 1) / 2) * RAY_GRID


def _item_points(box, rgb: np.ndarray) -> np.ndarray:
    """The ray targets on the item box's faces that face the RGB lens (rgb): grid points RAY_GRID apart, inset half a
    step. (n, 3)."""
    _, centre, axes, half = box
    out = []
    for k in range(3):
        b, e = (k + 1) % 3, (k + 2) % 3
        for sign in (-1.0, 1.0):
            normal = sign * axes[:, k]
            face = centre + half[k] * normal
            if (rgb - face) @ normal <= 0:
                continue
            u, v = np.meshgrid(_grid(2 * half[b]), _grid(2 * half[e]), indexing="ij")
            out.append(face + u.reshape(-1, 1) * axes[:, b] + v.reshape(-1, 1) * axes[:, e])
    return np.concatenate(out) if out else np.zeros((0, 3))


def _steps(a: float, b: float) -> list[float]:
    """From a toward b, RAY_GRID apart, and b itself."""
    n = int(math.floor(abs(b - a) / RAY_GRID + 1e-9))
    s = math.copysign(RAY_GRID, b - a)
    out = [a + i * s for i in range(n + 1)]
    return out + [b] if abs(b - out[-1]) > 1e-9 else out


@functools.cache
def _finger_side(finger: str) -> float:
    """+1 for the finger on the mirror plane's +x side (jaw A, on the gripper servo's shaft), -1 for the other."""
    from cad import twin_jaw
    return float(np.sign(twin_jaw.jaw_frames(0.0)[FINGERS[finger]][0, 3] - twin_jaw.mirror_x()))


def _inner_x(tris: np.ndarray, lo, hi, side: float) -> np.ndarray:
    """For each band lo[i] <= z <= hi[i], the innermost x of the triangles' (n, 3, 3) parts inside it: the least x for
    a finger on the +x side (side 1), the most for one on the -x side; side * inf where none reaches the band. The
    extreme of x over a triangle cut to a slab lies at a corner of the cut: a triangle corner in the band, or where an
    edge crosses either of its planes."""
    lo, hi = np.asarray(lo, dtype=float)[:, None], np.asarray(hi, dtype=float)[:, None]    # (bands, 1)
    x, z = side * tris[..., 0], tris[..., 2]                                                  # (n, 3)
    if not len(tris):
        return np.full(len(lo), side * np.inf)
    best = np.where((z[None] >= lo[..., None]) & (z[None] <= hi[..., None]), x[None], np.inf).min(axis=(1, 2))
    with np.errstate(divide="ignore", invalid="ignore"):          # an edge level with a plane: no crossing, masked
        for i, j in ((0, 1), (1, 2), (2, 0)):
            rise = z[:, j] - z[:, i]
            for plane in (lo, hi):
                t = (plane - z[:, i]) / rise
                cut = (rise != 0) & (t >= 0) & (t <= 1)
                best = np.minimum(best, np.where(cut, x[:, i] + t * (x[:, j] - x[:, i]), np.inf).min(axis=1))
    return side * best


def _gap_points(fingers: dict[str, np.ndarray], tool: np.ndarray) -> np.ndarray:
    """The gap's ray targets at one gripper angle (fingers: finger_tris'), in the gripper's x-z plane through the tool
    point, between the fingers (ruling P9). Rows run RAY_GRID apart from the tool point's z down to
    P.CAMERA_GAP_PAST below the lower of the tool point and the fingers' lowest point (and that end). Along each row,
    each finger bounds the span at its innermost x (_inner_x), inset RAY_GRID / 2:
    - a row whose band (its z, +- RAY_GRID / 2) meets the finger: the finger's surface in that band;
    - a row whose band lies below the finger: its tip, its surface within RAY_GRID of its lowest point;
    - a row above the finger (no surface): no bound from it.
    Every row is also capped at P.CAMERA_GAP_HALF either side of the tool point's x. Points run RAY_GRID apart (and the
    far end); a row whose span is empty has none. (n, 3)."""
    g = RAY_GRID / 2
    tris = {f: _tris(t) for f, t in fingers.items()}
    lows = {f: float(t[..., 2].min()) for f, t in tris.items() if len(t)}
    rows = np.array(_steps(tool[2], min(tool[2], min(lows.values(), default=math.inf)) - P.CAMERA_GAP_PAST))
    lo = np.full(len(rows), tool[0] - P.CAMERA_GAP_HALF)
    hi = np.full(len(rows), tool[0] + P.CAMERA_GAP_HALF)
    for f, low in lows.items():
        t, side = tris[f], _finger_side(f)
        z0, z1 = t[..., 2].min(axis=1), t[..., 2].max(axis=1)
        reach = t[(z1 >= rows[-1] - g) & (z0 <= rows[0] + g)]
        inner = _inner_x(reach, rows - g, rows + g, side)
        tip = _inner_x(t[z0 <= low + RAY_GRID], [low], [low + RAY_GRID], side)[0]
        inner = np.where(rows + g < low, tip, inner)
        if side > 0:
            hi = np.minimum(hi, inner - g)
        else:
            lo = np.maximum(lo, inner + g)
    pts = [(x, tool[1], z) for z, a, b in zip(rows, lo, hi) if b >= a for x in _steps(a, b)]
    return np.array(pts, dtype=float).reshape(-1, 3)


def _faces(tris: np.ndarray) -> np.ndarray:
    """A finger's faces (ruling P12): its triangles (n, 3, 3, gripper frame) lying wholly outside the gear band, every
    corner at y > P.TWIN_GEAR_Y + FACE_Y_MARGIN."""
    tris = _tris(tris)
    return tris[(tris[..., 1] > P.TWIN_GEAR_Y + FACE_Y_MARGIN).all(axis=1)]


def _apart(fingers: dict[str, np.ndarray]) -> bool:
    """Whether the two fingers (finger_tris') are apart (rulings P8, P12): their faces (_faces) at least APART_MM
    apart by finray_fit.mesh_distance. Exact: two face centroids nearer than APART_MM settle it as no (each lies on its
    face); else cad.twin_jaw._touch decides it with that gap (only the facet pairs whose boxes come within it are
    measured). A finger with no faces is apart from the other."""
    from scipy.spatial import cKDTree

    from cad import twin_jaw
    a, b = (_faces(t) for t in fingers.values())
    if not len(a) or not len(b):
        return True
    if (cKDTree(a.mean(axis=1)).query(b.mean(axis=1), distance_upper_bound=APART_MM)[0] < APART_MM).any():
        return False
    return not twin_jaw._touch(a, b, APART_MM)


def gap_points(deg: float) -> np.ndarray:
    """The gap's ray targets (_gap_points) at gripper angle deg, gripper frame, mm; none where the fingers aren't apart
    (_apart; rulings P8, P12)."""
    fingers = {f: _tris(t) for f, t in finger_tris(float(deg)).items()}
    return _gap_points(fingers, _tool_mm()) if _apart(fingers) else np.zeros((0, 3))


def _ray_starts(pose: CameraPose) -> np.ndarray:
    """Where each lens's rays start (3, 3), gripper frame, mm: its centre (lens_points) RAY_START out along the optical
    axis. The RGB lens, then the depth imagers at camera -x and +x."""
    return lens_points(pose) + RAY_START * pose_matrix(pose)[:3, 2]


def _rays(starts: np.ndarray, points: np.ndarray) -> tuple[np.ndarray, np.ndarray]:
    """(starts, ends): each start's ray to every point, the starts outermost (a lens's rays together, in its order)."""
    return np.repeat(starts, len(points), axis=0), np.tile(points, (len(starts), 1))


@dataclass(frozen=True)
class _RaySet:
    """Ray targets (n, 3) and the rays every lens casts to them (_rays: a lens's n rays together, the lenses in turn),
    gripper frame, mm."""
    targets: np.ndarray
    starts: np.ndarray
    ends: np.ndarray


def _grasp_ray_sets(pose: CameraPose) -> tuple[Iterator[tuple[float, dict[str, np.ndarray], bool, _RaySet]],
                                               list[_RaySet]]:
    """The rays grasp_view casts from the camera at pose, each lens's from _ray_starts: (gaps, items), the one source
    of them (grasp_view iterates them, grasp_rays concatenates them).
    - gaps, an iterator over gripper_degrees(): (the degree, the fingers' triangles there (finger_tris), whether they
      are apart (_apart; rulings P8, P12), the gap's set: _gap_points' targets where they are apart, none where not);
    - items, per pick (_item_boxes' order): its set, _item_points' targets (the item's faces toward the RGB lens)."""
    starts, rgb, tool = _ray_starts(pose), lens_points(pose)[0], _tool_mm()

    def ray_set(targets: np.ndarray) -> _RaySet:
        return _RaySet(targets, *_rays(starts, targets))

    def gaps() -> Iterator[tuple[float, dict[str, np.ndarray], bool, _RaySet]]:
        for deg in gripper_degrees():
            fingers = {f: _tris(t) for f, t in finger_tris(float(deg)).items()}
            apart = _apart(fingers)
            yield float(deg), fingers, apart, ray_set(_gap_points(fingers, tool) if apart else np.zeros((0, 3)))
    return gaps(), [ray_set(_item_points(box, rgb)) for box in _item_boxes()]


def grasp_rays(pose: CameraPose) -> tuple[np.ndarray, np.ndarray]:
    """(starts, ends), gripper frame, mm: every ray grasp_view casts from the camera at pose (_grasp_ray_sets): each
    lens's to the gap's targets at every degree of gripper_degrees() where the fingers are apart, then to every pick's
    item targets; within each set the lenses in turn."""
    gaps, items = _grasp_ray_sets(pose)
    sets = [ray_set for *_, ray_set in gaps] + items
    return np.concatenate([r.starts for r in sets]), np.concatenate([r.ends for r in sets])


def _meets(tris: np.ndarray, box) -> bool:
    """Whether a finger's triangles meet the item box: a vertex inside it, or finray_fit.mesh_distance 0 between them
    and its faces (taken on the triangles whose boxes, in the item's axes, touch it: no other can touch it)."""
    from cad.finray_fit import mesh_distance
    if not len(tris):
        return False
    _, centre, axes, half = box
    local = (tris - centre) @ axes
    if (np.abs(local.reshape(-1, 3)) < half).all(axis=1).any():
        return True
    near = ((local.min(axis=1) <= half) & (local.max(axis=1) >= -half)).all(axis=1)
    return bool(near.any()) and mesh_distance(local[near], _box_tris(-half, half)) <= 0.0


def grasp_view(pose: CameraPose) -> GraspView:
    """The grasp view (spec C3) from the camera at pose. Rays go from each lens (lens_points), starting RAY_START out
    along the optical axis, to the targets; a lens's field of view is P.CAMERA_RGB_FOV_DEG or P.CAMERA_DEPTH_FOV_DEG.
    - The gap: at each degree of gripper_degrees() where the fingers are apart (_apart; rulings P8, P12), the targets of
      _gap_points; the fingers (finger_tris) may hide at most P.CAMERA_RGB_HIDE_MAX of the RGB lens's rays to them at
      any one degree (gap_hidden, M4), and each must be inside each lens's field of view (R4, P10). The palm's
      (gripper_tris') share of each such degree's gap rays is reported (R5).
    - The item, at each pick pose (_item_boxes): the targets on its faces that face the RGB lens (_item_points). It
      fits at the first degree of gripper_degrees() at which neither finger meets the box (_meets); one that never fits
      fails. From there to the open end the fingers may hide at most P.CAMERA_RGB_HIDE_MAX of the RGB lens's rays to
      it at any one degree, each pick on its own (item_hidden, M4). At the grip, the degree before the fit (the closed
      end if it fits there; R6), the palm and both fingers may block at most P.CAMERA_GRIP_BLOCK_MAX of the pick's item
      rays, the three lenses' pooled (R5). The item targets outside each lens's field of view are reported
      (item_out_of_view, P10); they don't bear on ok.
    - The depth imagers' hidden shares, and every lens's shares pooled over the degrees (the *_all fields), are
      reported; so are the blocked counts.
    ok needs no gap ray out of view, the RGB lens's gap_hidden and item_hidden within P.CAMERA_RGB_HIDE_MAX, and
    grip_block within P.CAMERA_GRIP_BLOCK_MAX."""
    axes = pose_matrix(pose)[:3, :3]
    lenses = lens_points(pose)
    fovs = (P.CAMERA_RGB_FOV_DEG, P.CAMERA_DEPTH_FOV_DEG, P.CAMERA_DEPTH_FOV_DEG)
    degs, palm = gripper_degrees(), _tris(gripper_tris())

    def outside(points: np.ndarray) -> list[int]:
        return [int((~in_view((points - lens) @ axes, fov)).sum()) for lens, fov in zip(lenses, fovs)]

    boxes = _item_boxes()
    gap_sets, item_sets = _grasp_ray_sets(pose)
    targets = [r.targets for r in item_sets]
    items = [(r.starts, r.ends) for r in item_sets]
    corners = [box[1] + (CORNER_SIGNS * box[3]) @ box[2].T for box in boxes]
    depths = [float(((c - lenses[0]) @ axes[:, 2]).min()) for c in corners]
    every = np.concatenate(corners)
    reach = (every.min(axis=0), every.max(axis=0))     # a box round every pick's item box
    item_out_of_view = tuple(int(n) for n in np.sum([outside(t) for t in targets], axis=0)) if targets else (0, 0, 0)
    out_of_view = 0
    palm_items = np.split(segments_hit(np.concatenate([s for s, _ in items]), np.concatenate([e for _, e in items]),
                                       palm), np.cumsum([len(s) for s, _ in items])[:-1])
    fit: list[int | None] = [None] * len(boxes)
    grip: list[tuple[float, float, int]] = []          # (share, degree, pick) per pick that fits
    gap_rays, gap_counts, item_counts = [], [], []     # the gap's rays per degree; (degree, hidden per lens, targets);
                                                       # (pick, degree, hidden per lens, targets)

    def per_lens(hits: np.ndarray) -> np.ndarray:      # a ray set's hits, counted per lens
        return hits.reshape(len(lenses), -1).sum(axis=1)
    prev = None
    for i, (deg, fingers, apart, gap) in enumerate(gap_sets):
        both = np.concatenate(list(fingers.values()))
        gap_targets, gs, ge = gap.targets, gap.starts, gap.ends
        out_of_view += sum(outside(gap_targets))
        if apart:
            gap_rays.append((gs, ge))
        if any(f is None for f in fit):
            near = [t[((t.min(axis=1) <= reach[1]) & (t.max(axis=1) >= reach[0])).all(axis=1)]
                    for t in fingers.values()]
            for k, box in enumerate(boxes):
                if fit[k] is None and not any(_meets(t, box) for t in near):
                    fit[k] = i
                    blocked = palm_items[k] | segments_hit(*items[k], both if i == 0 else prev)
                    grip.append((float(blocked.mean()) if len(blocked) else 0.0, float(degs[max(i - 1, 0)]), k))
        open_ = [k for k in range(len(boxes)) if fit[k] is not None]
        hits = segments_hit(np.concatenate([gs] + [items[k][0] for k in open_]),
                            np.concatenate([ge] + [items[k][1] for k in open_]), both)
        if apart:
            gap_counts.append((float(deg), per_lens(hits[:len(gs)]), len(gap_targets)))
        for k, part in zip(open_, np.split(hits[len(gs):], np.cumsum([len(items[k][0]) for k in open_])[:-1])):
            item_counts.append((k, float(deg), per_lens(part), len(targets[k])))
        prev = both
    never = [k for k in range(len(boxes)) if fit[k] is None]
    palm_gap = np.split(segments_hit(np.concatenate([s for s, _ in gap_rays]), np.concatenate([e for _, e in gap_rays]),
                                     palm), np.cumsum([len(s) for s, _ in gap_rays])[:-1]) if gap_rays else []
    palm_block = max((float(h.mean()) for h in palm_gap if len(h)), default=0.0)
    gap_blocked = sum(int(h.sum()) for _, h, _ in gap_counts)
    item_blocked = sum(int(h.sum()) for *_, h, _ in item_counts) + sum(len(items[k][0]) for k in never)
    gap_hidden, gap_hidden_all = _hidden_shares([(h, n) for _, h, n in gap_counts])
    item_hidden, item_hidden_all = _hidden_shares([(h, n) for *_, h, n in item_counts],
                                                  lost=sum(len(targets[k]) for k in never))
    if never:       # set here, not counted in _hidden_shares: a pick that never fits counts 1.0 even with no targets
        item_hidden = (1.0, 1.0, 1.0)
    grip_block = max((share for share, *_ in grip), default=0.0)

    def depth_text(at_worst: Shares, pooled: Shares) -> str:      # the depth imagers' shares, for worst
        return (f"; depth {at_worst[1]:.3f} and {at_worst[2]:.3f}, each at its own worst degree, {pooled[1]:.3f} and "
                f"{pooled[2]:.3f} over all")
    worst = []
    if any(n for *_, n in gap_counts):
        deg, h, n = max((c for c in gap_counts if c[2]), key=lambda c: c[1][0] / c[2])
        worst.append(f"gap: RGB {h[0] / n:.3f} hidden at gripper {deg:g} deg" + depth_text(gap_hidden, gap_hidden_all))
    if never:
        worst.append(f"item: never fits at pick {', '.join(boxes[k][0] for k in never)}")
    if any(n for *_, n in item_counts):
        k, deg, h, n = max((c for c in item_counts if c[3]), key=lambda c: c[2][0] / c[3])
        worst.append(f"item: RGB {h[0] / n:.3f} hidden at pick {boxes[k][0]}, gripper {deg:g} deg"
                     + depth_text(item_hidden, item_hidden_all))
    if out_of_view:
        worst.append(f"view: {out_of_view} gap rays out of view")
    grip_deg = math.nan
    if grip:
        share, grip_deg, k = max(grip, key=lambda g: g[0])
        worst.append(f"grip: {share:.3f} blocked at pick {boxes[k][0]}, gripper {grip_deg:g} deg")
    if any(item_out_of_view):
        worst.append("item view (reported): {} RGB, {} and {} depth targets out of view".format(*item_out_of_view))
    ok = (not out_of_view and gap_hidden[0] <= P.CAMERA_RGB_HIDE_MAX and item_hidden[0] <= P.CAMERA_RGB_HIDE_MAX
          and grip_block <= P.CAMERA_GRIP_BLOCK_MAX)
    return GraspView(ok, out_of_view, gap_blocked, item_blocked, grip_block, palm_block, (min(depths), max(depths)),
                     "; ".join(worst), item_out_of_view, grip_deg, gap_hidden=gap_hidden, item_hidden=item_hidden,
                     gap_hidden_all=gap_hidden_all, item_hidden_all=item_hidden_all)


def _hidden_shares(counts: list[tuple[np.ndarray, int]], lost: int = 0) -> tuple[Shares, Shares]:
    """Per lens, from counts [(the rays hidden per lens, the targets each lens casts to)]: the largest share hidden over
    the counts, and the share hidden of all their rays pooled, `lost` more rays per lens counted in the pool, all
    hidden (the items that never fit); 0 where there are no rays."""
    worst, hidden, total = np.zeros(3), np.full(3, float(lost)), lost
    for h, n in counts:
        if n:
            worst, hidden, total = np.maximum(worst, h / n), hidden + h, total + n
    pooled = hidden / total if total else np.zeros(3)
    return tuple(float(v) for v in worst), tuple(float(v) for v in pooled)


# --- the camera's pose (spec C2, C3: the raised SO-101-style mount, M1 to M5, M8) ---

Z_STEP = 0.5             # mm: the pose search lowers the package from the wrist-flex axis by this until the roll clears
Z_SCAN = 60.0            # mm: ... down to this far under it; a combination still short there fails
BAND_STEP_DEG = 0.5      # deg: stow_band_mm takes the wrist roll's range every this, ends included
OPEN_VIEW_STEP_DEG = 0.5   # deg: open_view_hidden's frame grid (_frame_grid) spans each lens's whole field of view,
                           # edges included, evenly, at most this apart along camera x and y (M8; rulings P17, P18)
OPEN_VIEW_RAY = 2000.0   # mm: ... each ray running this far from its lens
OPEN_VIEW_ROLL_STEP = 10.0   # deg: ... and the wrist taken at every whole multiple of this inside roll_window_deg(),
                             # and at both its ends


def flex_axis_z_mm() -> float:
    """mm: the wrist_flex joint's axis's height in the gripper frame (M2): the `wrist` link's origin, on that axis,
    through inv(T_gripper) @ T_wrist at q = 0 (hexapod.arm.link_transforms). The axis lies level in that frame, so the
    height is the same at every wrist roll and all along the axis."""
    t = shared.link_transforms(np.zeros(len(shared.ARM_JOINTS)))
    return float((np.linalg.inv(t["gripper"]) @ t["wrist"])[2, 3] * 1000.0)


def stored_pose() -> CameraPose:
    """The measured pose as cad.params holds it (camera_pose_search; test_camera_pose_is_params): make_pose of
    P.CAMERA_SIDE, P.CAMERA_PORT, P.CAMERA_TILT_DEG and P.CAMERA_POSE's position."""
    return make_pose(P.CAMERA_SIDE, P.CAMERA_PORT, P.CAMERA_TILT_DEG, P.CAMERA_POSE[0])


def _torso_half_width(package: np.ndarray, q_deg) -> float:
    """mm: the largest |y| in the torso frame of package (n, 3, 3, gripper frame, mm), the arm at q_deg (ARM_JOINTS
    order, hexapod.arm.link_transforms)."""
    g = shared.link_transforms(np.radians(np.asarray(q_deg, dtype=float)))["gripper"]
    return float(np.abs(package.reshape(-1, 3) @ g[1, :3] + g[1, 3] * 1000.0).max())


def stow_half_width_mm(pose: CameraPose) -> float:
    """mm: the package's (camera_package) largest |y| in the torso frame, the arm at (cad.arm.STOW_PAN_DEG, 0, 0, 0, 0,
    the closed gripper). Reported, not a search rule (ruling R11): the stow search holds D5's |y| rule."""
    from cad import arm
    return _torso_half_width(camera_package(pose), (arm.STOW_PAN_DEG, 0.0, 0.0, 0.0, 0.0, arm.closed_gripper_deg()))


def stow_band_mm(pose: CameraPose) -> tuple[float, float]:
    """(mm, roll deg): the least, over the wrist roll's range (roll_window_deg, every BAND_STEP_DEG, ends included), of
    the package's (camera_package) largest |y| in the torso frame at the stow's fold, (cad.arm.STOW_PAN_DEG,
    P.ARM_STOW_DEG's shoulder lift, elbow and wrist flex, the roll, the closed gripper), and the roll where it falls
    (the first, on a tie). Reported against D5's P.ARM_STOW_HALF_Y (rulings R11, P14). At pan 0 the lift, elbow and flex turn about axes along the torso's y,
    so they don't change it."""
    from cad import arm
    package = camera_package(pose)
    lo, hi = roll_window_deg()
    rolls = lo + BAND_STEP_DEG * np.arange(int(math.floor((hi - lo) / BAND_STEP_DEG + 1e-9)) + 1)
    if hi - rolls[-1] > 1e-9:
        rolls = np.append(rolls, hi)
    widths = [_torso_half_width(package, (arm.STOW_PAN_DEG, *P.ARM_STOW_DEG[1:4], r, arm.closed_gripper_deg()))
              for r in rolls]
    k = int(np.argmin(widths))
    return widths[k], float(rolls[k])


def _frame_grid(fov_deg: tuple[float, float], step_deg: float = OPEN_VIEW_STEP_DEG) -> np.ndarray:
    """A lens's frame grid (n, 3), unit directions in the camera's axes: (tan a_x, tan a_y, 1) over the whole field of
    view, edges included (ruling P18). Per axis the angles (the ones in_view reads) run evenly from -fov/2 to +fov/2,
    np.linspace's, the fewest that keep them at most step_deg apart."""
    ax, ay = (np.linspace(-a / 2, a / 2, math.ceil(a / step_deg - 1e-9) + 1) for a in fov_deg)
    tx, ty = np.meshgrid(np.tan(np.radians(ax)), np.tan(np.radians(ay)))
    d = np.column_stack([tx.ravel(), ty.ravel(), np.ones(tx.size)])
    return d / np.linalg.norm(d, axis=1, keepdims=True)


def _open_view_rolls() -> list[float]:
    """The wrist rolls (deg) open_view_hidden takes: roll_window_deg()'s ends and every whole multiple of
    OPEN_VIEW_ROLL_STEP between them."""
    lo, hi = roll_window_deg()
    inside = [OPEN_VIEW_ROLL_STEP * k for k in range(math.ceil(lo / OPEN_VIEW_ROLL_STEP),
                                                     math.floor(hi / OPEN_VIEW_ROLL_STEP) + 1)]
    return [lo, *(r for r in inside if lo < r < hi), hi]


def open_view_rays(pose: CameraPose, step_deg: float = OPEN_VIEW_STEP_DEG
                   ) -> tuple[tuple[np.ndarray, np.ndarray], ...]:
    """Per lens (the RGB lens, then the depth imagers at camera -x and +x), (starts, ends) of its frame grid's rays,
    gripper frame, mm (M8; rulings P17, P18): the grid _frame_grid of P.CAMERA_RGB_FOV_DEG or P.CAMERA_DEPTH_FOV_DEG at
    step_deg (the whole field, edges included), each ray from RAY_START out along the optical axis (_ray_starts) to
    OPEN_VIEW_RAY from the lens along its direction."""
    axes = pose_matrix(pose)[:3, :3]
    fovs = (P.CAMERA_RGB_FOV_DEG, P.CAMERA_DEPTH_FOV_DEG, P.CAMERA_DEPTH_FOV_DEG)
    out = []
    for lens, start, fov in zip(lens_points(pose), _ray_starts(pose), fovs):
        grid = _frame_grid(fov, step_deg) @ axes.T
        out.append((np.repeat([start], len(grid), axis=0), lens + OPEN_VIEW_RAY * grid))
    return tuple(out)


def open_view_hidden(pose: CameraPose, step_deg: float = OPEN_VIEW_STEP_DEG) -> Shares:
    """Per lens (the RGB lens, then the depth imagers at camera -x and +x), the share of its frame grid's rays
    (open_view_rays at step_deg) that the open gripper or the wrist covers (M8; rulings P17, P18). The meshes:
    gripper_tris(), both fingers (finger_tris) at the open end (gripper_degrees()[-1]) and wrist_tris() at each roll of
    _open_view_rolls(), moved by inv(T_gripper at that roll) @ T_gripper at roll 0 (hexapod.arm.link_transforms). A ray
    counts once, whatever it meets."""
    rays = open_view_rays(pose, step_deg)
    starts = np.concatenate([s for s, _ in rays])
    ends = np.concatenate([e for _, e in rays])
    q = np.zeros(len(shared.ARM_JOINTS))
    home = shared.link_transforms(q)["gripper"]
    wrist = _tris(wrist_tris())
    parts = [_tris(gripper_tris()), *(_tris(t) for t in finger_tris(float(gripper_degrees()[-1])).values())]
    for roll in _open_view_rolls():
        q[shared.ARM_JOINTS.index(_ROLL_JOINT)] = math.radians(roll)
        rel = np.linalg.inv(shared.link_transforms(q)["gripper"]) @ home
        rel[:3, 3] *= 1000.0
        parts.append(_moved(wrist, rel))
    hits = segments_hit(starts, ends, np.concatenate(parts))
    return tuple(float(h.mean()) for h in np.split(hits, np.cumsum([len(s) for s, _ in rays])[:-1]))


_CABLE_LOOPS = ("wrist_roll", "wrist_flex", "elbow_flex", "shoulder_lift", "shoulder_pan")   # a slack loop at each
_CABLE_LINKS = ("gripper", "wrist", "lower_arm", "upper_arm", "shoulder")   # the links the cable runs along, tip first


def cable_route() -> list[tuple[str, float]]:
    """The USB cable's route from the camera's port to the Jetson (spec C9), as (label, mm) legs, in order:
    - "port to the gripper": from the port out along the right-angle head's length to its back end, then the straight
      run (both from _plug_boxes, ruling P14), then Manhattan from the run's end to the gripper origin, at
      stored_pose(), gripper frame;
    - "link: <link>" for each of gripper, wrist, lower_arm, upper_arm, shoulder: 1000 x |link.pos|;
    - "base to its rear exit": Manhattan from the pan joint at the mount (P.ARM_PAD_X, 0, BODY_TOP_Z + ARM_BASE_PAN_Z)
      to (P.ARM_BASE_REAR_X, 0, BODY_TOP_Z);
    - "loop: <joint>" for wrist_roll, wrist_flex, elbow_flex, shoulder_lift and shoulder_pan: the joint's range in rad
      (shared.joint_limits(), the pan clipped) x P.CAMERA_CABLE_LOOP_R;
    - "deck to the Jetson": Manhattan from the exit to the Jetson's placed bounding box's farthest top corner (cad.body
      places it by COMPONENT_POS), which errs long."""
    from build123d import Location  # noqa: F401  (the placed bounding box below needs build123d loaded)
    from cad import body, vendor_parts
    head, run = _plug_boxes()
    port = np.array(P.CAMERA_USB_PORT)
    head_end, run_end = head.reshape(-1, 3), run.reshape(-1, 3)
    run_tip = np.array([run_end[:, 0].mean(), run_end[:, 1].mean(), run_end[:, 2].min()])
    straight = float(port[2] - run_tip[2])      # the head's length, then the run, both along -z
    origin = (np.linalg.inv(pose_matrix(stored_pose())) @ np.array([0.0, 0.0, 0.0, 1.0]))[:3]
    first = straight + float(np.abs(run_tip - origin).sum())
    legs = [("port to the gripper", first)]
    links = {l.name: l for l in so101.links()}
    legs += [(f"link: {n}", 1000.0 * float(np.linalg.norm(links[n].pos))) for n in _CABLE_LINKS]
    pan = np.array([P.ARM_PAD_X, 0.0, P.BODY_TOP_Z + P.ARM_BASE_PAN_Z])
    exit_ = np.array([P.ARM_BASE_REAR_X, 0.0, P.BODY_TOP_Z])
    legs.append(("base to its rear exit", float(np.abs(pan - exit_).sum())))
    lim = shared.joint_limits()
    for joint in _CABLE_LOOPS:
        lo, hi = lim[shared.ARM_JOINTS.index(joint)]
        legs.append((f"loop: {joint}", float((hi - lo) * P.CAMERA_CABLE_LOOP_R)))
    bb = vendor_parts.load("jetson").solid.moved(body.component_location("jetson")).bounding_box()
    corners = [np.array([x, y, bb.max.Z]) for x in (bb.min.X, bb.max.X) for y in (bb.min.Y, bb.max.Y)]
    legs.append(("deck to the Jetson", max(float(np.abs(c - exit_).sum()) for c in corners)))
    return legs


def cable_length_mm() -> float:
    """mm: the cable's length, the sum of cable_route's legs."""
    return float(sum(v for _, v in cable_route()))


@dataclass(frozen=True)
class _Tried:
    """One (port, tilt) of camera_pose_search: the pose it reached, the step that failed there (0: none, it passes)
    with that step's numbers, and its grasp view where step 7 ran."""
    pose: CameraPose
    step: int
    numbers: str
    view: GraspView | None = None


def _try_pose(port: int, tilt: float) -> _Tried:
    """camera_pose_search's steps for side +1 at (port, tilt)."""
    rot = camera_rotation(1, port, tilt)
    x = float(_tool_mm()[0] - lens_points(make_pose(1, port, tilt, (0.0, 0.0, 0.0)))[1:, 0].mean())
    y = float(P.CAMERA_STANDOFF_Y - (hull_tris().reshape(-1, 3) @ rot.T)[:, 1].min())
    z = flex_axis_z_mm() - float(camera_package(make_pose(1, port, tilt, (x, y, 0.0)), cable=False)[..., 2].max())
    for k in range(int(round(Z_SCAN / Z_STEP)) + 1):
        pose = make_pose(1, port, tilt, (x, y, z - k * Z_STEP))
        package = camera_package(pose)
        roll = wrist_roll_clearance_mm(package)
        if roll >= P.ARM_STOW_CLEAR:
            break
    else:
        return _Tried(pose, 4, f"the roll clearance, {roll:.2f} mm (at least {P.ARM_STOW_CLEAR:g}) {Z_SCAN:g} mm down")
    jaw, deg, finger = jaw_clearance_mm(package, cap=P.ARM_STOW_CLEAR)     # exact under the cap (ruling P16)
    if jaw < P.ARM_STOW_CLEAR:
        return _Tried(pose, 5, f"the jaw clearance, {jaw:.2f} mm (at least {P.ARM_STOW_CLEAR:g}) from {finger} at "
                               f"gripper {deg:g} deg")
    shares = open_view_hidden(pose)
    if shares[0] > 0:
        return _Tried(pose, 6, f"the open view, the RGB lens's frame {shares[0]:.4f} covered with the jaws open (none "
                               f"allowed); depth {shares[1]:.4f} and {shares[2]:.4f}, reported")
    view = grasp_view(pose)
    if not view.ok:
        return _Tried(pose, 7, f"the grasp view, the RGB lens's gap {view.gap_hidden[0]:.3f} and item "
                               f"{view.item_hidden[0]:.3f} hidden (at most {P.CAMERA_RGB_HIDE_MAX:g}), grip block "
                               f"{view.grip_block:.3f} (at most {P.CAMERA_GRIP_BLOCK_MAX:g}), {view.out_of_view} gap "
                               f"rays out of view (none allowed)", view)
    return _Tried(pose, 0, "", view)


@functools.cache
def camera_pose_search() -> CameraPose:
    """The camera's pose on the raised SO-101-style mount (spec C2, C3; M1 to M5, M8), deterministic. Side +1 only (M1),
    away from the gear band. For port -1 and +1, and each whole tilt from 0 to P.CAMERA_TILT_MAX_DEG (_try_pose):
    1. the rotation: camera_rotation(1, port, tilt);
    2. x: the depth imagers' midpoint (lens_points' last two) on the tool point's x, the jaws' mirror plane (M1);
    3. y: the hull's least y, its inner face at this tilt, at P.CAMERA_STANDOFF_Y (M3);
    4. z: the package's top without the cable's run (camera_package(cable=False): the hull, the plug's head and the
       slab; ruling P15) at flex_axis_z_mm() (M2), lowered by Z_STEP until wrist_roll_clearance_mm of the whole
       package is P.ARM_STOW_CLEAR or more; still short Z_SCAN down, the combination fails;
    5. jaw_clearance_mm of the whole package (the plug's head and the cable's run included) P.ARM_STOW_CLEAR or more;
    6. clear when open (M8; rulings P17, P18): open_view_hidden(pose)[0] == 0, the RGB lens's whole field at
       OPEN_VIEW_STEP_DEG, edges included; the depth imagers' shares reported only;
    7. grasp_view(pose).ok.
    Every combination is tried. Of those that pass, the first by (M5): the fewest item points out of view,
    sum(item_out_of_view); then the smallest max(item_hidden[1], item_hidden[2]), the worst share either depth imager
    loses; then the smaller tilt; then port -1. If none passes, ValueError with a line per port: the tilt that got
    furthest (the lowest of them, on a tie), the step that failed there and its numbers. Cached: up to 62 grasp
    views, minutes."""
    tries = {(port, float(tilt)): _try_pose(port, float(tilt))
             for port in (-1, 1) for tilt in range(int(math.floor(P.CAMERA_TILT_MAX_DEG)) + 1)}
    passing = [(sum(t.view.item_out_of_view), max(t.view.item_hidden[1:]), tilt, port, t.pose)
               for (port, tilt), t in tries.items() if t.step == 0]
    if passing:
        return min(passing, key=lambda p: p[:4])[4]
    lines = []
    for port in (-1, 1):
        tilt, t = max(((tilt, t) for (p, tilt), t in tries.items() if p == port), key=lambda pt: (pt[1].step, -pt[0]))
        lines.append(f"port {port:+d}: tilt {tilt:g} got furthest, failing step {t.step}, {t.numbers}")
    raise ValueError("camera_pose_search: no pose passes (side +1):\n" + "\n".join(lines))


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
