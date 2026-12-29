"""The LeRobot SO-101 follower arm's official model (TheRobotStudio/SO-ARM100, Simulation/SO101/so101_new_calib.xml),
parsed with the standard library only: the kinematic tree, joint ranges, link inertials, mesh placements and sites.
`official_links()` is the XML as parsed; `links()` is the arm as fitted on the hexapod (spec S1 of the 2026-12-02 grip
and STS3250 design): the official model's, with the shoulder's inertial from its parts (the STS3250 for its shoulder
lift among them: P.SHOULDER_INERTIAL), the stock printed links' as the user prints them (P.STOCK_LINK_INERTIALS,
cad.stock_links), the twin-jaw gripper on its gripper links (carrying the wrist camera and its hardware, with the
gripper and wrist roll ranges the twin jaws measured), and the stow's rest pad on the upper arm.
Everything else reads `links()`.

Units are the XML's: metres, radians, kilograms; quaternions are MuJoCo's (w, x, y, z); every position and
orientation is in the parent body's frame. The XML is committed (cad/vendor/so101/); its meshes and the STEP files
are gitignored and come from `python -m cad.vendor_fetch so101`. Parsing needs none of them.

`links()` is the arm as fitted on the hexapod: the shoulder's parts' inertial, and the twin-jaw gripper (the
2026-12-03 twin-jaw design) in place of the stock jaws: `twin_meshes()` on its three links (the palm on `gripper`, jaw A
on `moving_jaw_so101_v1`, and jaw B on the JAW_B link at `jaw_b_pose()`, a mimic of the gripper joint), each jaw with
its TPU claw (the 2026-12-06 claw design). The parts' STLs are built by `python -m cad.twin_jaw` (TWIN_FETCH: the palm
and jaws from the official STEPs, the claw from the params); all are gitignored. The wrist roll's range is the window the twin jaws clear the
wrist over (P.TWIN_WRIST_ROLL_DEG). Likewise `site()` gives the tool point (`gripperframe`) on the jaws' mirror plane
between the fingertips (P.TWIN_TOOL_POS); `official_site()` gives the XML's.

On the shoulder link `links()` carries the pan turntable (the 2026-12-10 arm turntable design, spec 5.6):
`turntable_meshes()`, the new shoulder bracket in the stock one's place and the parts that turn inside the unit, their
STLs built by `python -m cad.turntable` (TURNTABLE_FETCH; the bracket from the official STEPs), gitignored.
"""
from __future__ import annotations

import functools
import math
import xml.etree.ElementTree as ET
from dataclasses import dataclass, replace
from pathlib import Path

import cad.params as P
from hexapod.cad_props import Inertial

VENDOR_DIR = Path(__file__).parent / "vendor"
XML_PATH = VENDOR_DIR / "so101" / "so101_new_calib.xml"
ASSETS_DIR = VENDOR_DIR / "so101" / "assets"
STEP_DIR = VENDOR_DIR / "so101" / "step"
FETCH = "run python -m cad.vendor_fetch so101"     # what writes the official meshes and STEPs

# Mesh name -> its STEP, relative to STEP_DIR. Every mesh of the model except the waveshare mounting plate's (the
# controller board's plate has no STEP). The two STS3215 meshes use the repo's own cad/vendor/STS3215_03a.step, which
# is outside STEP_DIR, so their value climbs out of it: STEP_DIR / value resolves to cad/vendor/STS3215_03a.step.
# The stock base meshes are listed too (fetched and checked by official_steps_present; cad.arm.stock_base places
# them), though the pan turntable unit replaces the stock base on the robot.
# So are the stock jaws' (fetched and checked by official_steps_present, and the twin gripper's parts are cut from
# them), though links() carries the twin jaws in their place.
STEP_FOR_MESH: dict[str, str] = {
    "base_so101_v2": "Base_SO101.step",
    "base_motor_holder_so101_v1": "Base_motor_holder_SO101.step",
    "sts3215_03a_v1": "../../STS3215_03a.step",
    "sts3215_03a_no_horn_v1": "../../STS3215_03a.step",
    "motor_holder_so101_base_v1": "Motor_holder_SO101_Base.step",
    "rotation_pitch_so101_v1": "Rotation_Pitch_SO101.step",
    "upper_arm_so101_v1": "Upper_arm_SO101.step",
    "under_arm_so101_v1": "Under_arm_SO101.step",
    "motor_holder_so101_wrist_v1": "Motor_holder_SO101_Wrist.step",
    "wrist_roll_pitch_so101_v2": "Wrist_Roll_Pitch_SO101.step",
    "wrist_roll_follower_so101_v1": "Wrist_Roll_Follower_SO101.step",
    "moving_jaw_so101_v1": "Moving_Jaw_SO101.step",
}
_CLAW = "gripper_claw"      # the claw's mesh: each twin jaw carries one at its P.TWIN_CLAW_POSES pose (twin_meshes)
_GRIPPER_LINK = "moving_jaw_so101_v1"   # the link that carries the gripper joint
_ROLL_LINK = "gripper"      # the link that turns on the wrist_roll joint: its range is P.TWIN_WRIST_ROLL_DEG (S31)
_TOOL_SITE = "gripperframe"  # the tool point's site, on the gripper body: site() moves it for the twin gripper (G8)
JAW_B = "jaw_b"         # the twin-jaw gripper's second moving jaw's link (spec G1 of the 2026-12-03 twin-jaw design)
GRIPPER_LINKS = (_ROLL_LINK, _GRIPPER_LINK, JAW_B)   # the gripper link and the links it carries, links() order: the
                            # palm, the wrist camera and its bracket ride on the first, each jaw with its claw on the
                            # others. Defined here alone (pre-flight F14): cad.wrist_camera and cad.arm use it
JAW_LINKS = GRIPPER_LINKS[1:]   # the jaw links: both jaws, each with its claw (not the palm, the camera
                            # or its bracket): the stow's |y| band of their own (rule 4, F1; cad.arm.stow_box_problems)
# The twin-jaw gripper's printed parts (spec G3, G4 of the 2026-12-03 twin-jaw design; K2 of the 2026-12-06 claw
# design): the palm, the two jaws and the claw. The palm and jaws each stand in for a stock mesh, in that mesh's frame
# (_TWIN_FOR_STOCK; jaw B in the stock moving jaw's, on JAW_B), each jaw carrying one claw at P.TWIN_CLAW_POSES
# (twin_meshes). Their STLs are built by TWIN_FETCH (the palm and jaws from the official STEPs, the claw from the
# params), into ASSETS_DIR, gitignored; the CAD builds their solids from cad.parts (cad.arm.mesh_solid).
TWIN_MESHES = ("gripper_palm", "gripper_jaw_a", "gripper_jaw_b", _CLAW)
TWIN_FETCH = "run python -m cad.twin_jaw (it builds the gripper's parts from the SO-101 STEPs)"
# The wrist camera's parts (spec C1 of the 2026-12-03 wrist-camera design): the Orbbec Gemini 336 (cad.wrist_camera
# writes its STL from Orbbec's STEP) and its printed bracket. Both STLs are gitignored, in ASSETS_DIR.
CAMERA_MESHES = ("gemini_336", "wrist_cam_bracket")
CAMERA_FETCH = ("save Orbbec's `[3D][STP]Gemini 336 Asm with FOV_V2.0_20241107.stp` (in Gemini336_CAD_Files_V2.0.zip, "
                "from Orbbec's 'Download CAD Files (Gemini 330 Series)' page; ask the user first) as "
                "cad/vendor/gemini_336.step, then run python -m cad.wrist_camera")
# The stowed arm's rest pad (spec "The rest" of the 2026-12-04 arm stow fold design; rulings SR1, S2-2): one printed
# TPU part of two solids, bonded to P.ARM_REST_LINK's two cheeks, built in that link's frame from the official STEPs
# (cad.parts.arm_rest_pad). Its STL is gitignored, in ASSETS_DIR.
REST_MESHES = ("arm_rest_pad",)
REST_FETCH = "run python -m cad.arm_rest (it builds the rest pad from the SO-101 STEPs)"
_TWIN_FOR_STOCK = {"wrist_roll_follower_so101_v1": "gripper_palm", "moving_jaw_so101_v1": "gripper_jaw_a"}
_JAW_B_FOR_STOCK = {"moving_jaw_so101_v1": "gripper_jaw_b"}  # on JAW_B, at the stock moving jaw's mesh pose
# The pan turntable (spec 5.6, 5.11 of the 2026-12-10 arm turntable design): on the shoulder link, the new shoulder
# bracket (the stock Rotation_Pitch_SO101 cut at P.TT_BRACKET_CUT_Z, a flange under it on the hub: built from the
# official STEPs by cad.parts.arm_shoulder_bracket, in the stock bracket's mesh frame and at its pose), then the parts
# that turn with it inside the unit (cad.turntable.TURNING_PARTS, written out here: this module stays stdlib-only), in
# the arm frame. Their STLs are built by TURNTABLE_FETCH into ASSETS_DIR, gitignored.
_SHOULDER = "shoulder"
SHOULDER_BRACKET = "arm_shoulder_bracket"
TURNTABLE_MESHES = (SHOULDER_BRACKET, "arm_pan_hub", "arm_pan_clamp", "arm_pan_spacer", "arm_pan_disc_upper")
TURNTABLE_FETCH = "run python -m cad.turntable (it builds the shoulder bracket from the SO-101 STEPs)"
_TURNTABLE_FOR_STOCK = {"rotation_pitch_so101_v1": SHOULDER_BRACKET}


@dataclass(frozen=True)
class Mesh:
    name: str
    pos: tuple[float, float, float]
    quat: tuple[float, float, float, float]
    collision: bool       # the XML's collision-class geom (False: visual only)


@dataclass(frozen=True)
class Link:
    name: str
    parent: str | None
    pos: tuple[float, float, float]          # body frame in the parent's, at joint angle 0
    quat: tuple[float, float, float, float]
    joint: str | None
    axis: tuple[float, float, float] | None
    range_rad: tuple[float, float] | None
    inertial: Inertial                       # about the CoM, in this body's frame
    meshes: tuple[Mesh, ...]
    mimic: tuple[str, float] | None = None   # (followed joint, multiplier): the joint turns at multiplier x the
                                             # followed one's angle, with no servo of its own (jaw_b_link; R6)


_ORIGIN = (0.0, 0.0, 0.0)
_IDENTITY = (1.0, 0.0, 0.0, 0.0)


def _floats(text: str | None, n: int, default: tuple[float, ...] | None = None) -> tuple[float, ...]:
    if text is None:
        assert default is not None
        return default
    v = tuple(float(x) for x in text.split())
    assert len(v) == n, text
    return v


@functools.lru_cache(maxsize=None)
def _load(path: Path) -> tuple[tuple[Link, ...], dict[str, tuple[str, tuple, tuple]]]:
    root = ET.parse(path).getroot()
    links: list[Link] = []
    sites: dict[str, tuple[str, tuple, tuple]] = {}

    def walk(body: ET.Element, parent: str | None) -> None:
        name = body.get("name")
        joint = body.find("joint")
        inertial = body.find("inertial")
        meshes = tuple(Mesh(g.get("mesh"), _floats(g.get("pos"), 3, _ORIGIN), _floats(g.get("quat"), 4, _IDENTITY),
                            g.get("class") == "collision")
                       for g in body.findall("geom") if g.get("mesh"))
        links.append(Link(
            name, parent, _floats(body.get("pos"), 3, _ORIGIN), _floats(body.get("quat"), 4, _IDENTITY),
            None if joint is None else joint.get("name"),
            None if joint is None else _floats(joint.get("axis"), 3),
            None if joint is None else _floats(joint.get("range"), 2),
            Inertial(float(inertial.get("mass")), _floats(inertial.get("pos"), 3),
                     _floats(inertial.get("fullinertia"), 6)),
            meshes))
        for s in body.findall("site"):
            sites[s.get("name")] = (name, _floats(s.get("pos"), 3, _ORIGIN), _floats(s.get("quat"), 4, _IDENTITY))
        for child in body.findall("body"):
            walk(child, name)

    walk(root.find("worldbody").find("body"), None)
    return tuple(links), sites


def official_links() -> tuple[Link, ...]:
    """The bodies in the official order, `base` first, as the XML gives them (the STS3215 at every joint)."""
    return _load(XML_PATH)[0]


def _combine(a: Inertial, b: Inertial) -> Inertial:
    """a and b as one body (same frame, SI): the total mass, the mass-weighted CoM and the inertia about it (parallel
    axes). fullinertia is Ixx Iyy Izz Ixy Ixz Iyz, the off-diagonals as matrix entries: the rule of
    cad.mass_report.combine (which this file may not import: it needs numpy; test_combine_is_mass_report_combine)."""
    m = a.mass + b.mass
    c = tuple((a.mass * p + b.mass * q) / m for p, q in zip(a.com, b.com))
    t = [[0.0] * 3 for _ in range(3)]
    for i in (a, b):
        xx, yy, zz, xy, xz, yz = i.inertia
        own = ((xx, xy, xz), (xy, yy, yz), (xz, yz, zz))
        d = tuple(p - q for p, q in zip(i.com, c))
        d2 = sum(v * v for v in d)
        for r in range(3):
            for s in range(3):
                t[r][s] += own[r][s] + i.mass * ((d2 if r == s else 0.0) - d[r] * d[s])
    return Inertial(m, c, (t[0][0], t[1][1], t[2][2], t[0][1], t[0][2], t[1][2]))


def _qmul(a: tuple[float, ...], b: tuple[float, ...]) -> tuple[float, float, float, float]:
    """The quaternion product a b (w, x, y, z): b's rotation, then a's."""
    w1, x1, y1, z1 = a
    w2, x2, y2, z2 = b
    return (w1 * w2 - x1 * x2 - y1 * y2 - z1 * z2, w1 * x2 + x1 * w2 + y1 * z2 - z1 * y2,
            w1 * y2 - x1 * z2 + y1 * w2 + z1 * x2, w1 * z2 + x1 * y2 - y1 * x2 + z1 * w2)


def _unit(q: tuple[float, ...]) -> tuple[float, ...]:
    n = sum(c * c for c in q) ** 0.5
    return tuple(c / n for c in q)


def _qrot(q: tuple[float, ...], v: tuple[float, float, float]) -> tuple[float, float, float]:
    """v turned by the quaternion q (w, x, y, z; normalised first, as MuJoCo does)."""
    w, x, y, z = _unit(q)
    t = (2 * (y * v[2] - z * v[1]), 2 * (z * v[0] - x * v[2]), 2 * (x * v[1] - y * v[0]))     # 2 u x v
    return (v[0] + w * t[0] + y * t[2] - z * t[1], v[1] + w * t[1] + z * t[0] - x * t[2],
            v[2] + w * t[2] + x * t[1] - y * t[0])


def _swap_meshes(meshes: tuple[Mesh, ...], swap: dict[str, str], claws: dict[str, tuple]) -> tuple[Mesh, ...]:
    """The meshes with each entry that `swap` names renamed to its part (same pose and class), followed by the part's
    claws (_CLAW) in `claws`, if it has any, at the entry's pose composed with them (mm there): pos = entry pos +
    R(entry quat) claw pos, quat = entry quat claw quat."""
    out = []
    for m in meshes:
        part = swap.get(m.name)
        if part is None:
            out.append(m)
            continue
        out.append(replace(m, name=part))
        for pos_mm, quat in claws.get(part, ()):
            turned = _qrot(m.quat, tuple(v / 1000 for v in pos_mm))
            out.append(Mesh(_CLAW, tuple(a + b for a, b in zip(m.pos, turned)), _unit(_qmul(m.quat, quat)),
                            m.collision))
    return tuple(out)


def _official_link(name: str) -> Link:
    """The official model's link `name` (official_links). ValueError if it has none."""
    link = next((l for l in official_links() if l.name == name), None)
    if link is None:
        raise ValueError(f"the official SO-101 model has no link {name!r}")
    return link


def twin_meshes() -> dict[str, tuple[Mesh, ...]]:
    """The twin-jaw gripper's meshes (spec G3, G4 of the 2026-12-03 twin-jaw design), by link: "gripper" carries the
    palm where the stock follower was; "moving_jaw_so101_v1" jaw A where the stock moving jaw was; JAW_B jaw B, at the
    stock moving jaw's entries' poses in its own link (whose frame mirrors the moving jaw's: jaw_b_pose). Each jaw's
    entry is followed by its claw at P.TWIN_CLAW_POSES (_swap_meshes), and every entry keeps its stock entry's
    class. ValueError naming the official link it needs, if the model lacks it."""
    gripper, moving = _official_link("gripper"), _official_link(_GRIPPER_LINK)
    stock_jaw = tuple(m for m in moving.meshes if m.name in _JAW_B_FOR_STOCK)
    return {"gripper": _swap_meshes(gripper.meshes, _TWIN_FOR_STOCK, P.TWIN_CLAW_POSES),
            _GRIPPER_LINK: _swap_meshes(moving.meshes, _TWIN_FOR_STOCK, P.TWIN_CLAW_POSES),
            JAW_B: _swap_meshes(stock_jaw, _JAW_B_FOR_STOCK, P.TWIN_CLAW_POSES)}


def camera_meshes() -> tuple[Mesh, ...]:
    """The wrist camera's meshes on the `gripper` link (CAMERA_MESHES; spec C6 of the 2026-12-03 wrist-camera design):
    the Gemini 336 at P.CAMERA_POSE (its STL is in the camera frame), then its bracket at the origin (its STL is in the
    gripper frame). Each is listed as a visual and as a collision-class entry, as the XML pairs its meshes."""
    pos, quat = P.CAMERA_POSE
    poses = {"gemini_336": (tuple(v / 1000 for v in pos), tuple(quat)), "wrist_cam_bracket": (_ORIGIN, _IDENTITY)}
    return tuple(Mesh(name, *poses[name], collision) for name in CAMERA_MESHES for collision in (False, True))


def turntable_meshes() -> tuple[Mesh, ...]:
    """The shoulder link's meshes on the turntable (TURNTABLE_MESHES; spec 5.6): the official shoulder's, with the stock
    bracket's entries renamed SHOULDER_BRACKET (same poses and classes: _swap_meshes, no claws), then one visual-only
    entry for each turning part. Their STLs are in the arm frame, so each sits at the arm frame's pose in the shoulder
    link: the base is level, so the arm frame is the base's turned, and that pose is pos 0 and the conjugate of the
    shoulder body's own quat (the pan at 0; R2: test_turning_parts_sit_at_the_arm_frame holds it to cad.arm's frames)."""
    shoulder = _official_link(_SHOULDER)
    w, x, y, z = shoulder.quat
    arm_frame = (w, -x, -y, -z)
    return (*_swap_meshes(shoulder.meshes, _TURNTABLE_FOR_STOCK, {}),
            *(Mesh(name, _ORIGIN, arm_frame, False) for name in TURNTABLE_MESHES[1:]))


def rest_meshes() -> tuple[Mesh, ...]:
    """The rest pad's mesh on P.ARM_REST_LINK (REST_MESHES; rulings SR1, S2-2): its STL is in that link's frame, so it
    sits at the origin with the identity quaternion, listed as a visual and as a collision-class entry, as the XML
    pairs its meshes."""
    return tuple(Mesh(name, _ORIGIN, _IDENTITY, collision) for name in REST_MESHES for collision in (False, True))


@functools.lru_cache(maxsize=None)
def links() -> tuple[Link, ...]:
    """The arm as fitted on the hexapod: official_links() with
    - the pan turntable (spec 5.6, 5.11 of the 2026-12-10 arm turntable design) on the shoulder: turntable_meshes(), the
      new bracket where the stock one was and the parts that turn inside the unit, and its inertial from its parts
      (P.SHOULDER_INERTIAL, cad.turntable.shoulder_inertial: the bracket, the stock holder, the shoulder-lift STS3250
      of spec S1 of the 2026-12-02 grip and STS3250 design, the turning parts, the bearings' inner rings and their
      fasteners), not the official one's;
    - the upper arm's, lower arm's and wrist's inertials as printed at PRINT_SETTINGS["arm_link"]
      (P.STOCK_LINK_INERTIALS, cad.stock_links.link_inertials: the stock parts and their STS3215s), not the XML's;
    - the twin-jaw gripper (spec G8, G9 of the 2026-12-03 twin-jaw design): on `gripper` and `moving_jaw_so101_v1`,
      twin_meshes()' palm and jaw A where the stock follower and moving jaw were, and their inertials from the twin
      parts (P.TWIN_INERTIALS), not the XML's;
    - the gripper joint's range, the twin jaws' measured one (P.TWIN_GRIPPER_RANGE_DEG; spec G5);
    - the wrist camera (spec C6 of the 2026-12-03 wrist-camera design) on `gripper`: camera_meshes() after the palm's,
      and its mass in the link's inertial (P.CAMERA_INERTIAL, with P.TWIN_INERTIALS' parts-only: _combine);
    - the wrist_roll joint's range, the window over which the twin jaws clear the wrist (P.TWIN_WRIST_ROLL_DEG; ruling
      S31: they reach its bracket past it);
    - the rest pad (spec "The rest" of the 2026-12-04 arm stow fold design; rulings SR1, S2-2) on P.ARM_REST_LINK:
      rest_meshes() after the XML's, and its mass in the link's inertial (P.ARM_REST_INERTIAL: _combine);
    - jaw B's link, last (jaw_b_link, from the fitted moving jaw: a mimic of the gripper joint), with its twin_meshes()
      and P.TWIN_INERTIALS.
    Everything else is the XML's."""
    twin = twin_meshes()
    out = []
    for l in official_links():
        if l.name == _SHOULDER:
            l = replace(l, meshes=turntable_meshes(), inertial=Inertial(*P.SHOULDER_INERTIAL))
        if l.name in P.STOCK_LINK_INERTIALS:
            l = replace(l, inertial=Inertial(*P.STOCK_LINK_INERTIALS[l.name]))
        if l.name in twin:
            l = replace(l, meshes=twin[l.name], inertial=Inertial(*P.TWIN_INERTIALS[l.name]))
        if l.name == _ROLL_LINK:
            l = replace(l, meshes=(*l.meshes, *camera_meshes()),
                        inertial=_combine(l.inertial, Inertial(*P.CAMERA_INERTIAL)))
        if l.name == P.ARM_REST_LINK:
            l = replace(l, meshes=(*l.meshes, *rest_meshes()),
                        inertial=_combine(l.inertial, Inertial(*P.ARM_REST_INERTIAL)))
        if l.name == _GRIPPER_LINK:
            l = replace(l, range_rad=tuple(math.radians(d) for d in P.TWIN_GRIPPER_RANGE_DEG))
        if l.name == _ROLL_LINK:
            l = replace(l, range_rad=tuple(math.radians(d) for d in P.TWIN_WRIST_ROLL_DEG))
        out.append(l)
    moving = next(l for l in out if l.name == _GRIPPER_LINK)
    return (*out, jaw_b_link(moving, Inertial(*P.TWIN_INERTIALS[JAW_B]), twin[JAW_B]))


def wrist_cam() -> tuple[str, tuple[float, float, float], tuple[float, float, float, float]]:
    """(body, pos m, quat) of the wrist camera's RGB lens frame (spec C7), in the gripper link's frame: the lens
    (P.CAMERA_RGB_LENS, in the camera's frame) put through P.CAMERA_POSE. The quaternion is CAMERA_POSE's, so the frame's
    axes are the camera's: z along the view, x right, y down (ROS optical). Read when called."""
    pos, quat = P.CAMERA_POSE
    turned = _qrot(quat, tuple(P.CAMERA_RGB_LENS))
    return "gripper", tuple((a + b) / 1000 for a, b in zip(turned, pos)), tuple(quat)


def jaw_b_pose() -> tuple[tuple[float, float, float], tuple[float, float, float, float]]:
    """(pos m, quat) of the twin-jaw gripper's JAW_B link in the gripper's frame, at joint angle 0 (spec G1 of the
    2026-12-03 twin-jaw design): jaw B turns on a pin 2 P.TWIN_PITCH_R along -x from the gripper joint's shaft, so its
    frame is the official moving jaw's moved that far along x and turned as it is (its axis the link's z, as the
    moving jaw's: ruling R6). ValueError if the official model has no moving-jaw link."""
    mj = _official_link(_GRIPPER_LINK)
    return (mj.pos[0] - 2 * P.TWIN_PITCH_R / 1000, mj.pos[1], mj.pos[2]), mj.quat


def jaw_b_link(moving: Link, inertial: Inertial, meshes: tuple[Mesh, ...] = ()) -> Link:
    """The twin-jaw gripper's JAW_B link (spec G1 of the 2026-12-03 twin-jaw design), from the moving jaw's link: on
    its parent (the gripper) at jaw_b_pose(), on its own joint JAW_B about the moving jaw's axis that follows the moving
    jaw's joint at -1 (mimic; ruling R6: the gears turn jaw B at minus the gripper's angle), so its range is the moving
    jaw's mirrored, (-hi, -lo). inertial and meshes are jaw B's own."""
    pos, quat = jaw_b_pose()
    lo, hi = moving.range_rad
    return Link(JAW_B, moving.parent, pos, quat, JAW_B, moving.axis, (-hi, -lo), inertial, meshes,
                mimic=(moving.joint, -1.0))


def joint_names() -> tuple[str, ...]:
    """The servos' joints, links() order: every link's joint but a mimic's (it has no servo)."""
    return tuple(l.joint for l in links() if l.joint is not None and l.mimic is None)


def official_site(name: str) -> tuple[str, tuple[float, float, float], tuple[float, float, float, float]]:
    """(body, pos, quat) of a named site as the XML gives it, in its body's frame."""
    return _load(XML_PATH)[1][name]


def site(name: str) -> tuple[str, tuple[float, float, float], tuple[float, float, float, float]]:
    """(body, pos, quat) of a named site, in its body's frame: the XML's (official_site), but for the tool point,
    `gripperframe`. The twin gripper moves that onto its jaws' mirror plane, midway across the claws and
    P.CLAW_GRIP_DEPTH back from the fingertips (spec G8 of the 2026-12-03 twin-jaw design): at P.TWIN_TOOL_POS (mm
    there), on the official site's body and with its orientation (x the approach axis, z the closing axis). Read when
    called, so a changed params moves it."""
    body, pos, quat = official_site(name)
    if name == _TOOL_SITE:
        pos = tuple(v / 1000 for v in P.TWIN_TOOL_POS)
    return body, pos, quat


def assets_present() -> bool:
    """Every mesh links() names has its STL in ASSETS_DIR: the official ones (cad.vendor_fetch), the twin gripper's
    parts' with its claw (TWIN_FETCH), the wrist camera's (CAMERA_FETCH), the rest pad's (REST_FETCH) and the
    turntable's, the shoulder bracket and the turning parts (TURNTABLE_FETCH). The stock jaws' and the stock shoulder
    bracket's aren't needed: no link carries them."""
    return all((ASSETS_DIR / f"{name}.stl").is_file() for name in {m.name for l in links() for m in l.meshes})


def assets_missing(camera: bool = True) -> str:
    """'' when assets_present(), else which meshes are missing and how to get them: the official ones from FETCH, the
    twin gripper's parts' from TWIN_FETCH, the wrist camera's
    from CAMERA_FETCH (left out with camera=False, for a caller that names it itself), the rest pad's from REST_FETCH,
    the turntable's from TURNTABLE_FETCH."""
    missing = {m.name for l in links() for m in l.meshes if not (ASSETS_DIR / f"{m.name}.stl").is_file()}
    out = []
    if missing - set(TWIN_MESHES) - set(CAMERA_MESHES) - set(REST_MESHES) - set(TURNTABLE_MESHES):
        out.append(f"the SO-101's meshes aren't in cad/vendor/so101/assets: {FETCH}")
    if missing & set(REST_MESHES):
        out.append(f"the rest pad's STL isn't in cad/vendor/so101/assets: {REST_FETCH}")
    if missing & set(TURNTABLE_MESHES):
        out.append(f"the turntable's STLs aren't in cad/vendor/so101/assets: {TURNTABLE_FETCH}")
    if camera and missing & set(CAMERA_MESHES):
        out.append(f"the wrist camera's STLs aren't in cad/vendor/so101/assets: {CAMERA_FETCH}")
    if missing & set(TWIN_MESHES):
        out.append(f"the twin-jaw gripper's STLs aren't in cad/vendor/so101/assets: {TWIN_FETCH}")
    return "; ".join(out)


def camera_present() -> bool:
    """The wrist camera's two STLs (CAMERA_MESHES) are in ASSETS_DIR."""
    return all((ASSETS_DIR / f"{name}.stl").is_file() for name in CAMERA_MESHES)


def official_steps_present() -> bool:
    """Every STEP in STEP_FOR_MESH (the STS3215 ones at cad/vendor/STS3215_03a.step): what the stock parts' solids
    need, and all the checks on the stock parts alone (the base, the shoulder) need."""
    return all((STEP_DIR / rel).is_file() for rel in STEP_FOR_MESH.values())


def steps_present() -> bool:
    """What the CAD's arm solids need: the STEPs (official_steps_present; the twin gripper's parts and their claws are
    built from them and from params) and the camera's STLs (camera_present), the camera's solid the hull of its."""
    return official_steps_present() and camera_present()
