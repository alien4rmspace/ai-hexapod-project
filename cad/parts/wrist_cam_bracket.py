"""The wrist camera's bracket (Task C4 of the 2026-12-03 wrist-camera plan; spec C2, C5, [M6], [M8]): the printed
part that holds the Orbbec Gemini 336 at its stored pose (cad.wrist_camera.stored_pose) on the twin-jaw gripper's palm,
screwed to the palm's two bosses (cad.parts.gripper_palm.camera_bosses, P.CAMERA_BOSSES). Built in the `gripper`
link's frame, mm, so its mesh pose is the identity; ASA at the palm's print class (the user printed it in ASA,
2026-12-07; PETG until then, ruling R10).

The solid, three pieces in one:
- the plate, P.CAMERA_PLATE_T thick on the camera's back face (the face toward the wrist), over the two back holes
  (P.CAMERA_BACK_HOLES) with MIN_WALL round each hole's counterbore (_PLATE_HALF), and in from the housing's -y_cam
  side (toward the palm) by SIDE_GAP. Two M3 x 6 into the camera's threads (P.CAMERA_HOLE_THREAD), their heads sunk
  P.CAMERA_HEAD_SINK into it, on counterbores' floors P.CAMERA_BRACKET_T off the back face: the plate and the heads
  stand no taller than the pose search's slab;
- the foot, P.CAMERA_BRACKET_T thick on the bosses' tops, M3_CLEAR + 2 MIN_WALL round each boss's screw (an M3 down
  into its nut, gripper_palm.camera_boss_screw);
- the web between them, one side profile in the camera's y-z plane (the gripper's y-z plane: the camera's x is the
  gripper's) between the two boss screws' heads (HEAD_ROOM off each), so a driver reaches them along -y:
  - from the foot it runs level out along y at the foot's top and bottom;
  - its lower edge, from the foot's bottom, follows FRAME_CLEAR outside the -y_cam edge of the widest lens's frame
    (P.CAMERA_DEPTH_FOV_DEG's y): every lens starts its rays from one point of that plane (the lenses differ only in
    camera x), so nothing past that line meets a ray, to the gap, the item or the open frame, from any lens;
  - its outer face, from where that edge meets it, stands SIDE_GAP off the housing's -y_cam side, down to the back
    face, where it turns along the plate (inside the web's width, the plate's section is the web's);
  - its top runs on the plate's top face COLUMN_W in past that outer face, then back down to SHOULDER out past the
    foot, and level over the foot's top: that edge keeps ARM_STOW_CLEAR off the wrist's roll.
Clearances, rays and strength are the tests' (tests/cad/test_wrist_cam_bracket.py): ARM_STOW_CLEAR from both jaws over
the gripper's range and from the wrist over the roll's (ruling P2), no ray hidden, the colour frame clear when open
([M8]), the plug's head and cable run untouched (P14), under the slab package's top, and the root (ROOT_PLANE) within
ASA_STRENGTH_MPA / 2 at P.CAMERA_BRACKET_G_LOAD (root_stress_mpa).

Print pose: on the plate's top face, the camera's -z down (up is the camera's +z): the web rises from the bed beside
the housing, its lower edge 32.5 deg off vertical, its top edge 5 deg; the foot's wings either side of the web overhang
and print on supports. The counterbores open on the bed: their floors bridge P.CAMERA_HEAD_SINK up.
"""
from __future__ import annotations

import functools
import math

import numpy as np
from build123d import Axis, Box, GeomType, Location, Part, Plane, Polyline, Vector, extrude, make_face

from cad import params as P
from cad import twin_jaw, wrist_camera
from cad.fasteners import counterbore
from cad.part import BuiltPart, Probe, effective_density, ring
from cad.parts import gripper_palm

NAME = "wrist_cam_bracket"
SIDE_GAP = 0.5            # mm: the web's outer face and the plate's inner edge stand this far off the housing's -y_cam
                          # side (CAMERA_HOUSING's y over 2)
FRAME_CLEAR = 0.5         # mm: the web's lower edge stands this far outside the widest lens frame's -y_cam edge
HEAD_ROOM = 0.75          # mm: the web stands this far off each boss screw's head (M3_HEAD_D), for the driver
SHOULDER = 2.0            # mm: the web's top runs level this far out past the foot before it climbs (the wrist's
                          # lowest edge is at the foot)
COLUMN_W = 7.0            # mm: the web's top on the plate's top face reaches this far in past its outer face
ROOT_PAST = 0.5           # mm: ROOT_PLANE lies this far out past the foot, in the web
OVER = 1.0                # mm: a hole runs this far past the faces it opens through
EDGE_SAMPLES = 64         # worst_stress_mpa samples a curved edge of the section at this many points
_PROBE_IN = 0.25          # mm: wall probes sit this far inside the wall they check (not a part dimension)

_FOOT_HALF = P.M3_CLEAR / 2 + P.MIN_WALL             # the foot's reach past a hole's axis
_CBORE_R = (P.M3_HEAD_D + P.FIT_SLIP) / 2            # the camera screws' counterbores (cad.fasteners.counterbore)
_PLATE_HALF = max(_FOOT_HALF, _CBORE_R + P.MIN_WALL)  # the plate's reach past a hole's axis: MIN_WALL round the
                                                     # counterbore
_TOP = P.CAMERA_BOSSES[0][1] + P.CAMERA_BOSS_H       # gripper y: the bosses' tops, the foot's seat
_WEB_X = (min(x for x, _, _ in P.CAMERA_BOSSES) + P.M3_HEAD_D / 2 + HEAD_ROOM,
          max(x for x, _, _ in P.CAMERA_BOSSES) - P.M3_HEAD_D / 2 - HEAD_ROOM)
ROOT_PLANE = ((sum(_WEB_X) / 2, _TOP + P.CAMERA_BRACKET_T + ROOT_PAST, P.CAMERA_BOSSES[0][2]), (0.0, 1.0, 0.0))
"""A point and a unit normal, gripper frame, mm: the plane through the web ROOT_PAST out past the foot, where the web
leaves its seat on the bosses and is least (its section the web's width by the foot's height: past it the web
widens). The bosses lie on its -normal side, the camera's holes on its +normal side."""


def camera_screw() -> int:
    """The camera screws' length (M3): the longest stocked that is no longer than the plate under the head
    (P.CAMERA_BRACKET_T, the counterbore's floor) and the camera's thread (P.CAMERA_HOLE_THREAD), so it never bottoms
    out in the camera."""
    return max(n for n in P.M3_LENGTHS if n <= P.CAMERA_BRACKET_T + P.CAMERA_HOLE_THREAD)


def _pose() -> np.ndarray:
    """The camera frame in the gripper frame at the stored pose (4x4, mm). Its x is the gripper's x (or -x): the
    profile's camera y-z plane is the gripper's y-z plane."""
    m = wrist_camera.pose_matrix(wrist_camera.stored_pose())
    if abs(abs(m[0, 0]) - 1.0) > 1e-9:
        raise ValueError("the camera's x isn't along the gripper's x: the bracket's profile needs it")
    return m


def _to_gripper(m: np.ndarray, yc: float, zc: float) -> np.ndarray:
    """A camera (y, z) as the gripper's (y, z)."""
    return m[1:3, 1:3] @ (yc, zc) + m[1:3, 3]


def _meet(p: np.ndarray, d: np.ndarray, q: np.ndarray, e: np.ndarray) -> np.ndarray:
    """Where the lines p + t d and q + s e meet (2D)."""
    t, _ = np.linalg.solve(np.column_stack([d, -e]), q - p)
    return p + t * d


def profile() -> list[tuple[float, float]]:
    """The web's side profile, gripper (y, z), mm, in order (module docstring): the foot's inner top and bottom, the
    lower edge's turn off the foot's bottom, its turn onto the outer face, the outer face at the back face, the plate's
    far end at the back face and at its top, the top's inner end and the shoulder. ValueError where the frame's edge
    passes inside the foot (the bosses too far out or low)."""
    m = _pose()
    _, _, zc = P.CAMERA_BOSSES[0]
    zt, zb = zc + _FOOT_HALF, zc - _FOOT_HALF
    out_y = _TOP + P.CAMERA_BRACKET_T
    back = P.CAMERA_BACK_HOLES[0][2]
    side = -P.CAMERA_HOUSING[1] / 2 - SIDE_GAP           # camera y: the outer face, off the housing's -y_cam side
    far = P.CAMERA_BACK_HOLES[0][1] + _PLATE_HALF         # camera y: the plate's far end
    # the widest frame's -y_cam edge, FRAME_CLEAR out: camera (y, z) from the lenses' ray start
    lens = np.array([P.CAMERA_RGB_LENS, *P.CAMERA_DEPTH_LENSES])
    if np.ptp(lens[:, 1]) > 1e-9 or np.ptp(lens[:, 2]) > 1e-9:
        raise ValueError("the lenses don't share one camera (y, z): the frame's edge isn't one line")
    half = math.radians(max(P.CAMERA_RGB_FOV_DEG[1], P.CAMERA_DEPTH_FOV_DEG[1]) / 2)
    start = np.array([lens[0, 1], lens[0, 2] + wrist_camera.RAY_START])
    normal = np.array([-math.cos(half), -math.sin(half)])        # out of the frame, toward -y_cam
    along = np.array([-math.sin(half), math.cos(half)])          # the edge, away from the lens
    p0 = _to_gripper(m, *(start + FRAME_CLEAR * normal))
    d = m[1:3, 1:3] @ along
    bottom = _meet(p0, d, np.array([out_y, zb]), np.array([1.0, 0.0]))
    if bottom[0] < out_y - 1e-9:
        raise ValueError(f"the frame's edge passes inside the foot: it meets the foot's bottom at y {bottom[0]:.2f}, "
                         f"inside its outer face at {out_y:.2f}")
    turn = _meet(p0, d, _to_gripper(m, side, back), m[1:3, 1:3] @ (0.0, 1.0))
    pts = [(_TOP, zt), (_TOP, zb), tuple(bottom), tuple(turn), tuple(_to_gripper(m, side, back)),
           tuple(_to_gripper(m, far, back)), tuple(_to_gripper(m, far, back - P.CAMERA_PLATE_T)),
           tuple(_to_gripper(m, side - COLUMN_W, back - P.CAMERA_PLATE_T)), (out_y + SHOULDER, zt)]
    return [(float(y), float(z)) for y, z in pts]


def _camera_location(m: np.ndarray, point=(0.0, 0.0, 0.0)) -> Location:
    """The camera frame at the stored pose, as a Location in the gripper frame, its origin moved to `point` (camera
    frame)."""
    origin = m[:3, :3] @ np.asarray(point, dtype=float) + m[:3, 3]
    return Location(Plane(origin=tuple(origin), x_dir=tuple(m[:3, 0]), z_dir=tuple(m[:3, 2])))


def _hole_points(m: np.ndarray) -> list[np.ndarray]:
    """The camera's back holes' axis points on its back face, in the gripper frame."""
    return [m[:3, :3] @ np.asarray(h, dtype=float) + m[:3, 3] for h in P.CAMERA_BACK_HOLES]


@functools.cache
def build() -> BuiltPart:
    m = _pose()
    _, _, zc = P.CAMERA_BOSSES[0]
    t = P.CAMERA_BRACKET_T
    back = P.CAMERA_BACK_HOLES[0][2]
    # the web: the profile in the gripper's y-z plane (sketched as X, Y on a plane whose normal is +x), extruded over
    # _WEB_X
    face = make_face(Polyline(*profile(), close=True))
    web = extrude(face, amount=_WEB_X[1] - _WEB_X[0]).moved(
        Location(Plane(origin=(_WEB_X[0], 0, 0), x_dir=(0, 1, 0), z_dir=(1, 0, 0))))
    # the foot on the bosses' tops, its holes on the bosses' axes
    xs = [x for x, _, _ in P.CAMERA_BOSSES]
    foot = twin_jaw.box(min(xs) - _FOOT_HALF, max(xs) + _FOOT_HALF, _TOP, _TOP + t, zc - _FOOT_HALF, zc + _FOOT_HALF)
    foot_holes = [twin_jaw.along_y(P.M3_CLEAR / 2, x, z, _TOP - OVER, _TOP + t + OVER) for x, _, z in P.CAMERA_BOSSES]
    # the plate on the back face, in the camera frame; each hole's counterbore from its outer face down to
    # CAMERA_BRACKET_T off the back face
    pt = P.CAMERA_PLATE_T
    side = -P.CAMERA_HOUSING[1] / 2 - SIDE_GAP
    far = P.CAMERA_BACK_HOLES[0][1] + _PLATE_HALF
    reach = max(abs(h[0]) for h in P.CAMERA_BACK_HOLES) + _PLATE_HALF
    plate = Box(2 * reach, far - side, pt).moved(_camera_location(m, (0.0, (far + side) / 2, back - pt / 2)))
    plate_holes = [twin_jaw.along_y(P.M3_CLEAR / 2, 0.0, 0.0, -pt / 2 - OVER, pt / 2 + OVER).moved(
        _camera_location(m, (h[0], h[1], back - pt / 2)) * Location((0, 0, 0), (90, 0, 0)))
        for h in P.CAMERA_BACK_HOLES]
    sinks = [counterbore(P.CAMERA_HEAD_SINK + OVER).moved(_camera_location(m, (h[0], h[1], back - pt - OVER)))
             for h in P.CAMERA_BACK_HOLES]
    solid = Part(((web + foot + plate) - twin_jaw._union(foot_holes + plate_holes + sinks)).wrapped)
    # print pose: the camera frame's -z down, the plate's top face on the bed
    turn = _camera_location(m).inverse()
    bb = solid.moved(turn).bounding_box()
    z_cam = tuple(float(v) for v in m[:3, 2])
    datums = {f"camera_hole_{k}": Axis(tuple(float(v) for v in p), z_cam) for k, p in enumerate(_hole_points(m))}
    datums.update({f"boss_{k}": Axis(tuple(b), (0.0, 1.0, 0.0)) for k, b in enumerate(P.CAMERA_BOSSES)})
    boss = gripper_palm.camera_boss_screw()
    return BuiltPart(
        name=NAME, solid=solid, material="ASA", print_class="link",
        print_location=Location((-bb.min.X, -bb.min.Y, -bb.min.Z)) * turn, datums=datums,
        screws=[camera_screw(), camera_screw(), boss, boss], nuts=0, nut_pockets=[])


def wall_probes() -> list[Probe]:
    """MIN_WALL round the four holes (material probes MIN_WALL less _PROBE_IN out from each axis, at the middle of the
    plate under the camera screws' heads or of the foot), each hole open on its axis there; and round each camera
    screw's counterbore (MIN_WALL less _PROBE_IN out from its wall, halfway down it), open on its axis there."""
    m = _pose()
    t = P.CAMERA_BRACKET_T
    r = P.M3_CLEAR / 2 + P.MIN_WALL - _PROBE_IN
    out = []
    for k, p in enumerate(_hole_points(m)):
        c = Location(Plane(origin=tuple(p - t / 2 * m[:3, 2]), x_dir=tuple(m[:3, 0]), z_dir=tuple(m[:3, 2])))
        out += ring(f"camera hole {k}", c, r)
        out.append(Probe(f"camera hole {k} open", c.position, False))
        mid = t + P.CAMERA_HEAD_SINK / 2
        c = Location(Plane(origin=tuple(p - mid * m[:3, 2]), x_dir=tuple(m[:3, 0]), z_dir=tuple(m[:3, 2])))
        out += ring(f"camera counterbore {k}", c, _CBORE_R + P.MIN_WALL - _PROBE_IN)
        out.append(Probe(f"camera counterbore {k} open", c.position, False))
    for k, (x, _, z) in enumerate(P.CAMERA_BOSSES):
        c = Location(Plane(origin=(x, _TOP + t / 2, z), x_dir=(1, 0, 0), z_dir=(0, 1, 0)))
        out += ring(f"boss screw {k}", c, r)
        out.append(Probe(f"boss screw {k} open", c.position, False))
    return out


def mass_g() -> float:
    """g: the bracket at its printed density (cad.part.effective_density, as wrist_camera.camera_inertial takes it)."""
    part = build()
    return effective_density(part) * part.solid.volume * 1e-6


def root_section():
    """The bracket's section by ROOT_PLANE (a Face, gripper frame, mm)."""
    from build123d import Face
    point, normal = ROOT_PLANE
    cut = Face.make_rect(400.0, 400.0, Plane(origin=point, z_dir=normal))
    faces = build().solid.intersect(cut).faces()
    if len(faces) != 1:
        raise ValueError(f"ROOT_PLANE cuts the bracket in {len(faces)} faces, not one")
    return faces[0]


def _outline(section) -> np.ndarray:
    """The section's outline as points (n, 3): each straight edge's ends, each curved edge at EDGE_SAMPLES points."""
    pts = []
    for e in section.edges():
        if e.geom_type == GeomType.LINE:
            pts += [e.start_point(), e.end_point()]
        else:
            pts += [e.position_at(u) for u in np.linspace(0.0, 1.0, EDGE_SAMPLES)]
    return np.array([(p.X, p.Y, p.Z) for p in pts])


def worst_stress_mpa(section, load_at, weight_n: float) -> float:
    """MPa: the largest normal stress over the section's outline (its straight edges' ends, its curved edges sampled)
    for a load of weight_n N at load_at (mm), in its worst direction. The section (a planar Face) takes the load as an
    axial force and a bending moment about its centroid: sigma(s) = N / A + s . C+ (n x M), with n its unit normal, A
    its area, C = integral of s s^T dA over it (s from the centroid; C+ its inverse in the plane, through its principal
    axes) and M the in-plane part of (load_at - centroid) x F. That is linear in the load F, sigma(s) = F . g(s), so
    the worst direction at s is along g(s) and the worst stress there w |g(s)|: exact, no grid of directions."""
    from OCP.BRepGProp import BRepGProp
    from OCP.GProp import GProp_GProps
    props = GProp_GProps()
    BRepGProp.SurfaceProperties_s(section.wrapped, props)
    area = props.Mass()
    c = props.CentreOfMass()
    centre = np.array([c.X(), c.Y(), c.Z()])
    inertia = props.MatrixOfInertia()
    tensor = np.array([[inertia.Value(i + 1, j + 1) for j in range(3)] for i in range(3)])
    second = np.trace(tensor) / 2 * np.eye(3) - tensor           # the integral of s s^T dA
    normal = section.normal_at(section.center())
    n = np.array([normal.X, normal.Y, normal.Z])
    vals, vecs = np.linalg.eigh(second)
    plane = [k for k in range(3) if k != int(np.argmax(np.abs(vecs.T @ n)))]
    inverse = sum(np.outer(vecs[:, k], vecs[:, k]) / vals[k] for k in plane)
    r = np.asarray(load_at, dtype=float) - centre
    s = _outline(section) - centre
    g = np.outer(1.0 / area + s @ inverse @ r, n) - (n @ r) * (s @ inverse)
    return float(weight_n * np.linalg.norm(g, axis=1).max())


def load_point_mm() -> np.ndarray:
    """mm, gripper frame: the mass-weighted centroid of the camera (its kept solids, cad.wrist_camera.camera_solids,
    spread evenly with VENDOR["gemini_336"].mass_g, at the stored pose) and the whole bracket (mass_g): counting all
    of the bracket errs on the safe side."""
    from build123d import CenterOf
    m = _pose()
    solids = wrist_camera.camera_solids()
    vols = np.array([s.volume for s in solids])
    cents = np.array([tuple(s.center(CenterOf.MASS)) for s in solids])
    camera = m[:3, :3] @ (vols @ cents / vols.sum()) + m[:3, 3]
    bracket = np.array(tuple(build().solid.center(CenterOf.MASS)))
    cam_g, own_g = P.VENDOR["gemini_336"].mass_g, mass_g()
    return (cam_g * camera + own_g * bracket) / (cam_g + own_g)


def root_stress_mpa() -> float:
    """MPa: worst_stress_mpa at the root (root_section) for the camera and the bracket at P.CAMERA_BRACKET_G_LOAD:
    (VENDOR["gemini_336"].mass_g + mass_g()) / 1000 x CAMERA_BRACKET_G_LOAD x cad.stiffness.GRAVITY N at
    load_point_mm()."""
    from cad.stiffness import GRAVITY
    w = (P.VENDOR["gemini_336"].mass_g + mass_g()) / 1000.0 * P.CAMERA_BRACKET_G_LOAD * GRAVITY
    return worst_stress_mpa(root_section(), load_point_mm(), w)
