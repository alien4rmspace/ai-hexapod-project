"""Generate the hexapod MJCF model from RobotConfig.

Servo model: each joint has a MuJoCo position actuator (P plus D term, set by
servo_damping_ratio) whose force is capped at the servo's stall torque, plus
joint damping equal to stall / no-load speed (the motor's back-EMF). Together
they give the DC-motor torque-speed line: full stall torque at rest, zero
torque at the datasheet no-load speed.

The arm (cfg.arm, spec D9): the SO-101's base fixed on the torso at the mount, then the official chain from cad.so101
(links, joints, inertials, the gripperframe site), its joints on the same servo model (arm_servo, one per joint). Its
actuators and sensors follow the legs' (actuators 18-23). A mimic link (jaw B of the twin-jaw gripper, ruling R6) turns
on a joint with no servo: a joint equality holds it at its multiplier times the joint it follows, and that servo's
armature is shared by the two (R8). Its collision shapes are the ARM_COLLISION primitives, and its links' meshes
(so101.links(): the official ones, the twin jaws with their claws, the camera and the rest pad) are its visuals when
they're present. The stowed forearm's rest is two contact-only geoms and their explicit pair, which meet at the seat
(ruling SR8; _add_arm_rest). cfg.arm_item adds a free item on the ground (cfg.arm_item_shape: the pick's box, or the
carry's can or bottle lying on its side) and a `grasp` weld, off at the start, that Simulation.set_grasp turns on.

The CAD's parts (cfg.cad_visuals, hexapod.cad_visuals): when they're there and current, the torso, the arm base and each
leg link draw them (the arm's links above it keep their own meshes), in group 2 without contact or mass, and the
primitives they stand for (the torso box, the arm base box, the legs' capsules, servo boxes and feet) move to group 3,
which MuJoCo doesn't draw by default. The primitives still collide and, in estimate mode, carry the mass, so the physics
is the same with or without them.
"""

from __future__ import annotations

import dataclasses
import math
import warnings
import xml.etree.ElementTree as ET

import mujoco
import numpy as np

from cad import params as P
from cad import so101

from . import arm as harm
from .cad_visuals import LINKS as CAD_LINKS
from .cad_visuals import MESH_SCALE, CadVisuals
from .config import JOINT_NAMES, GaitParams, RobotConfig, ServoSpec, arm_servo, leg_mounts
from .kinematics import leg_ik

TERRAINS = ("flat", "bumpy")
SPAWN_CLEARANCE = 0.005  # torso spawns this far above its standing height

# Robot geoms touch the floor and the item, never each other; the item touches everything. The arm's touch the legs,
# each other, the floor and the item (5 & 7, 1 & 7, 5 & 1, 3 & 7), so the sim sees the arm hit the robot or itself
# (spec D6, D7, D9); <exclude>s leave out the torso, the payload and each arm link's neighbour (_add_arm_contacts).
_ROBOT_COLLISION = {"contype": "1", "conaffinity": "2"}
_FLOOR_COLLISION = {"contype": "2", "conaffinity": "1"}
_NO_COLLISION = {"contype": "0", "conaffinity": "0"}
_ITEM_COLLISION = {"contype": "3", "conaffinity": "3"}
_ARM_COLLISION = {"contype": "5", "conaffinity": "7"}

_BODY_RGBA = "0.25 0.27 0.30 1"
_SERVO_RGBA = "0.08 0.08 0.08 1"
_LEFT_RGBA = "0.95 0.55 0.15 1"
_RIGHT_RGBA = "0.20 0.55 0.90 1"
_FOOT_RGBA = "0.15 0.15 0.15 1"
_PAYLOAD_RGBA = "0.85 0.75 0.25 1"
_ARM_RGBA = "1 0.82 0.12 1"  # the official model's printed parts; its STS3215s are _SERVO_RGBA
_ITEM_RGBA = "0.80 0.15 0.15 1"
_MM = 1000.0  # mm per m: params.py is in mm
_TRACK_POS = (-0.6, -0.6, 0.4)   # m: the track camera from the CoM it follows, aimed at it (its xyaxes)
_TRACK_ARM_ZOOM = 1.3            # with the arm, the camera this much further out along that line: the stowed arm's
                                 # top in frame as well as the feet (the bare robot's camera unchanged)
REST_FACE, REST_SEAT = "arm_rest_face", "arm_rest_seat"   # the rest's two contact-only geoms and their pair (SR8)
REST_FACE_HALF_MM = (15.0, 15.0, 0.5)   # mm: arm_rest_face's half sizes, its z along the rest's normal (ruling SR8; my
                                        # call: small enough to stay inside the pad's footprint)
REST_SEAT_R_MM = 5.0                    # mm: arm_rest_seat's radius, the forearm's contact sphere (ruling SR8; my call)


def _fmt(*values: float) -> str:
    return " ".join(f"{float(v):.10g}" for v in values)


def stand_pose(cfg: RobotConfig, gait_params: GaitParams) -> np.ndarray:
    """18 joint angles with every foot at its neutral spot on the ground."""
    foot = np.array([gait_params.stance_reach, 0.0, -gait_params.body_height + cfg.foot_radius])
    angles, ok = leg_ik(foot, cfg)
    if not ok:
        raise ValueError("neutral stance is out of the leg's reach; check stance_reach/body_height")
    return np.tile(angles, 6)


def _terrain_elevation(seed: int, n: int, half_size: float) -> np.ndarray:
    """Smooth random bumps normalised to [0, 1], flat near the spawn point and at the edges."""
    rng = np.random.default_rng(seed)
    coords = np.linspace(-half_size, half_size, n)
    xx, yy = np.meshgrid(coords, coords)
    height = np.zeros_like(xx)
    for _ in range(int(60 * (half_size / 1.5) ** 2)):
        cx, cy = rng.uniform(-half_size, half_size, size=2)
        sigma = rng.uniform(0.05, 0.20)
        amp = rng.uniform(0.3, 1.0)
        height += amp * np.exp(-((xx - cx) ** 2 + (yy - cy) ** 2) / (2 * sigma**2))
    centre = np.clip((np.hypot(xx, yy) - 0.35) / 0.25, 0.0, 1.0)
    edge = np.clip((half_size - np.maximum(np.abs(xx), np.abs(yy))) / 0.3, 0.0, 1.0)
    height *= centre * edge
    return height / height.max()


def _add_assets(root: ET.Element, cfg: RobotConfig, terrain: str, seed: int, visuals: CadVisuals | None) -> None:
    asset = ET.SubElement(root, "asset")
    ET.SubElement(asset, "texture", name="skybox", type="skybox", builtin="gradient",
                  rgb1="0.35 0.55 0.75", rgb2="0 0 0", width="512", height="3072")
    ET.SubElement(asset, "texture", name="grid", type="2d", builtin="checker",
                  rgb1="0.22 0.30 0.38", rgb2="0.15 0.22 0.30", width="512", height="512",
                  mark="edge", markrgb="0.7 0.7 0.7")
    ET.SubElement(asset, "material", name="grid", texture="grid", texrepeat="4 4",
                  texuniform="true", reflectance="0.1")
    if terrain == "bumpy":
        n, half = 121, 3.0  # 6 m x 6 m patch, 5 cm grid
        elevation = _terrain_elevation(seed, n, half)
        ET.SubElement(asset, "hfield", name="terrain", nrow=str(n), ncol=str(n),
                      size=_fmt(half, half, 0.03, 0.05),
                      elevation=" ".join(f"{v:.5f}" for v in elevation.ravel()))
    if cfg.arm and so101.assets_present():
        for name in sorted({mesh.name for _, mesh in _arm_visuals()}):
            ET.SubElement(asset, "mesh", name=f"arm_{name}", file=(so101.ASSETS_DIR / f"{name}.stl").as_posix())
    if visuals is not None:
        for link in _cad_links(cfg):
            for i, mesh in enumerate(visuals.links[link]):
                ET.SubElement(asset, "mesh", name=f"cad_{link}_{i}", file=mesh.path.as_posix(),
                              scale=_fmt(*[MESH_SCALE] * 3))


def _cad_links(cfg: RobotConfig) -> tuple[str, ...]:
    """The CAD visuals' links the model draws: the arm base's only with the arm."""
    return tuple(link for link in CAD_LINKS if cfg.arm or link != "arm_base")


def _usable_visuals(cfg: RobotConfig) -> CadVisuals | None:
    """cfg.cad_visuals, or None when there are none or they're out of date with params.py (with a warning)."""
    visuals = cfg.cad_visuals
    if visuals is not None and visuals.is_stale():
        warnings.warn("cad/out/sim_visuals is out of date: rebuild the CAD (python -m cad.build); the sim draws its "
                      "own shapes meanwhile", UserWarning, stacklevel=3)
        return None
    return visuals


def _add_cad_visuals(body: ET.Element, visuals: CadVisuals, link: str, prefix: str = "") -> None:
    """The CAD link's meshes on body (in its frame), drawn only: group 2, no contact, no mass."""
    for i, mesh in enumerate(visuals.links[link]):
        ET.SubElement(body, "geom", name=f"{prefix}cad_{link}_{i}", type="mesh", mesh=f"cad_{link}_{i}", group="2",
                      density="0", rgba=_fmt(*mesh.rgba), **_NO_COLLISION)


def _inertial(body: ET.Element, inertial) -> None:
    ET.SubElement(body, "inertial", pos=_fmt(*inertial.com), mass=_fmt(inertial.mass),
                  fullinertia=_fmt(*inertial.inertia))


def _add_servo(actuator: ET.Element, sensor: ET.Element, name: str, servo: ServoSpec, lo: float, hi: float,
               cfg: RobotConfig) -> None:
    """The servo on joint `name`: a position actuator (ctrl range lo..hi rad) and its pos, vel and load sensors."""
    ET.SubElement(actuator, "position", name=name, joint=name,
                  kp=_fmt(servo.stall_torque / math.radians(cfg.servo_stall_error_deg)),
                  forcerange=_fmt(-servo.stall_torque, servo.stall_torque),
                  forcelimited="true", ctrlrange=_fmt(lo, hi),
                  dampratio=_fmt(cfg.servo_damping_ratio))
    ET.SubElement(sensor, "jointpos", name=f"{name}_pos", joint=name)
    ET.SubElement(sensor, "jointvel", name=f"{name}_vel", joint=name)
    # Drive output (P + D, capped at stall): what the STS "present load" register reports,
    # scaled to N*m. Motor torque = load - back-EMF damping * velocity (servo_torques()).
    ET.SubElement(sensor, "actuatorfrc", name=f"{name}_load", actuator=name)


def _add_leg(torso: ET.Element, cfg: RobotConfig, mount, index: int, visuals: CadVisuals | None) -> None:
    rgba = _LEFT_RGBA if mount.name.startswith("L") else _RIGHT_RGBA
    c, f, t = cfg.coxa_length, cfg.femur_length, cfg.tibia_length
    ranges = cfg.joint_ranges_deg()
    servos = cfg.servos()
    hide = {"group": "3"} if visuals is not None else {}  # the CAD's parts are drawn in their place

    def draw(body: ET.Element, link: str) -> None:
        if visuals is not None:
            _add_cad_visuals(body, visuals, link, prefix=f"{mount.name}_")

    def joint(body: ET.Element, j: int, axis: str) -> None:
        servo = servos[j]
        lo, hi = ranges[j]
        ET.SubElement(body, "joint", name=f"{mount.name}_{JOINT_NAMES[j]}", axis=axis,
                      range=_fmt(math.radians(lo), math.radians(hi)),
                      damping=_fmt(servo.stall_torque / servo.no_load_speed),
                      armature=_fmt(cfg.servo_armature))

    # Coxa servo housing sits on the body at the hip.
    ET.SubElement(torso, "geom", name=f"{mount.name}_coxa_servo", type="box",
                  pos=_fmt(mount.hip_xy[0], mount.hip_xy[1], 0), euler=_fmt(0, 0, mount.yaw),
                  size=_fmt(0.020, 0.012, 0.018), mass=_fmt(cfg.coxa_servo.mass),
                  rgba=_SERVO_RGBA, **hide, **_NO_COLLISION)

    coxa = ET.SubElement(torso, "body", name=f"{mount.name}_coxa",
                         pos=_fmt(mount.hip_xy[0], mount.hip_xy[1], 0), euler=_fmt(0, 0, mount.yaw))
    joint(coxa, 0, "0 0 1")
    if cfg.mass_props is not None:
        _inertial(coxa, cfg.mass_props.coxa)
    ET.SubElement(coxa, "geom", type="capsule", fromto=_fmt(0, 0, 0, c, 0, 0), size="0.012",
                  mass=_fmt(cfg.coxa_link_mass), rgba=rgba, **hide, **_ROBOT_COLLISION)
    ET.SubElement(coxa, "geom", type="box", pos=_fmt(c, 0, 0), size=_fmt(0.018, 0.020, 0.012),
                  mass=_fmt(cfg.femur_servo.mass), rgba=_SERVO_RGBA, **hide, **_NO_COLLISION)
    draw(coxa, "coxa")

    femur = ET.SubElement(coxa, "body", name=f"{mount.name}_femur", pos=_fmt(c, 0, 0))
    joint(femur, 1, "0 -1 0")
    if cfg.mass_props is not None:
        _inertial(femur, cfg.mass_props.femur)
    ET.SubElement(femur, "geom", type="capsule", fromto=_fmt(0, 0, 0, f, 0, 0), size="0.012",
                  mass=_fmt(cfg.femur_link_mass), rgba=rgba, **hide, **_ROBOT_COLLISION)
    ET.SubElement(femur, "geom", type="box", pos=_fmt(f, 0, 0), size=_fmt(0.018, 0.020, 0.012),
                  mass=_fmt(cfg.tibia_servo.mass), rgba=_SERVO_RGBA, **hide, **_NO_COLLISION)
    draw(femur, "femur")

    tibia = ET.SubElement(femur, "body", name=f"{mount.name}_tibia", pos=_fmt(f, 0, 0))
    joint(tibia, 2, "0 -1 0")
    if cfg.mass_props is not None:
        _inertial(tibia, cfg.mass_props.tibia)
    ET.SubElement(tibia, "geom", type="capsule", fromto=_fmt(0, 0, 0, 0, 0, -t), size="0.010",
                  mass=_fmt(cfg.tibia_link_mass), rgba=rgba, **hide, **_ROBOT_COLLISION)
    ET.SubElement(tibia, "geom", name=f"{mount.name}_foot", type="sphere", pos=_fmt(0, 0, -t),
                  size=_fmt(cfg.foot_radius), density="0", friction="1.0 0.02 0.001",
                  rgba=_FOOT_RGBA, **hide, **_ROBOT_COLLISION)
    draw(tibia, "tibia")
    ET.SubElement(tibia, "site", name=f"{mount.name}_foot", pos=_fmt(0, 0, -t), size="0.005")


def _arm_links() -> tuple[so101.Link, ...]:
    """The official links the sim builds, parents first: all but the stock `base`. Ours takes its place and its name
    (body arm_base, at the official base frame), so each link's body is arm_<official name>, its parent's too."""
    return tuple(link for link in so101.links() if link.parent is not None)


def _arm_visuals() -> list[tuple[so101.Link, so101.Mesh]]:
    """The official visual meshes (not their collision-class duplicates) of the links the sim builds."""
    return [(link, mesh) for link in _arm_links() for mesh in link.meshes if not mesh.collision]


def _arm_base_box(cfg: RobotConfig) -> tuple[np.ndarray, np.ndarray]:
    """The arm base's collision box, (centre, half-size) in the torso frame, m: the CAD's, or without it the pad's
    square (ARM_BASE_REAR_X to the pad's front edge, +-ARM_PAD_HALF) from BODY_TOP_Z up to the pan output."""
    mp = cfg.mass_props
    if mp is not None and mp.arm_base_box_center is not None:
        return np.array(mp.arm_base_box_center), np.array(mp.arm_base_box_half)
    lo = np.array([P.ARM_BASE_REAR_X, -P.ARM_PAD_HALF, P.BODY_TOP_Z])
    hi = np.array([P.ARM_PAD_X + P.ARM_PAD_HALF, P.ARM_PAD_HALF, P.BODY_TOP_Z + P.ARM_BASE_PAN_Z])
    return (lo + hi) / 2 / _MM, (hi - lo) / 2 / _MM


def _add_arm_primitive(body: ET.Element, shape: tuple, group: str) -> None:
    """One ARM_COLLISION shape (mm, in its link's frame) in the arm's collision class."""
    style = dict(group=group, rgba=_ARM_RGBA, **_ARM_COLLISION)
    if shape[0] == "box":
        _, half, pos, quat = shape
        ET.SubElement(body, "geom", type="box", size=_fmt(*np.divide(half, _MM)), pos=_fmt(*np.divide(pos, _MM)),
                      quat=_fmt(*quat), **style)
    elif shape[0] == "capsule":
        _, r, p0, p1 = shape
        ET.SubElement(body, "geom", type="capsule", size=_fmt(r / _MM), fromto=_fmt(*np.divide([*p0, *p1], _MM)),
                      **style)
    else:
        raise ValueError(f"unknown ARM_COLLISION shape {shape[0]!r}")


def _add_arm_rest(bodies: dict[str, ET.Element]) -> None:
    """The stowed forearm's rest (ruling SR8) as two contact-only geoms (contype and conaffinity 0: they touch nothing
    else) that meet exactly at P.ARM_REST_SEAT_DEG, from hexapod.arm.rest_points: on the rest link (P.ARM_REST_LINK),
    REST_FACE, a thin box whose outer face (its +z, along the rest's normal) lies on the pad's contact plane, centred on
    the contact point; on the forearm (hexapod.arm.REST_FOREARM), REST_SEAT, a sphere touching that plane at the point
    at the seat. _add_arm_contacts pairs them. The covering boxes can't be the rest: the forearm's stand up to several
    mm proud of its solids, so they would meet the pad's early and the elbow, commanded at the seat, would press into
    them. The pad's ARM_COLLISION boxes still collide with everything that doesn't share a joint with the upper arm.
    Hidden (group 3), with or without the meshes."""
    rest = harm.rest_points()
    half = np.divide(REST_FACE_HALF_MM, _MM)
    turn = np.zeros(4)
    mujoco.mju_quatZ2Vec(turn, rest.normal)
    ET.SubElement(bodies[f"arm_{P.ARM_REST_LINK}"], "geom", name=REST_FACE, type="box", size=_fmt(*half),
                  pos=_fmt(*(rest.pad - half[2] * rest.normal)), quat=_fmt(*turn), group="3", rgba=_ARM_RGBA,
                  **_NO_COLLISION)
    radius = REST_SEAT_R_MM / _MM
    ET.SubElement(bodies[f"arm_{harm.REST_FOREARM}"], "geom", name=REST_SEAT, type="sphere", size=_fmt(radius),
                  pos=_fmt(*(rest.forearm + radius * rest.forearm_normal)), group="3", rgba=_ARM_RGBA,
                  **_NO_COLLISION)


def _add_arm(torso: ET.Element, cfg: RobotConfig, visuals: CadVisuals | None) -> None:
    """The arm base, a fixed child of the torso at the mount (its frame the official `base` frame), then the SO-101's
    links with their joints, inertials, collision primitives, the rest's two contact geoms (_add_arm_rest) and mesh
    visuals (when present), and the arm_tool and arm_grasp sites."""
    mount = harm.mount_transform()[:3, 3]  # a translation: the base frame is level
    base = ET.SubElement(torso, "body", name="arm_base", pos=_fmt(*mount))
    centre, half = _arm_base_box(cfg)
    cad = cfg.mass_props.arm_base if cfg.mass_props is not None else None
    if cad is not None:  # the CAD's inertial, moved from the torso frame to the base's; the box is collision only
        _inertial(base, dataclasses.replace(cad, com=tuple(np.subtract(cad.com, mount))))
        mass = {"density": "0"}
    else:  # estimate mode: the box carries ARM_BASE_EST_G
        mass = {"mass": _fmt(P.ARM_BASE_EST_G / 1000)}
    ET.SubElement(base, "geom", name="arm_base", type="box", size=_fmt(*half), pos=_fmt(*(centre - mount)),
                  rgba=_BODY_RGBA, **({"group": "3"} if visuals is not None else {}), **mass, **_ARM_COLLISION)

    meshes = so101.assets_present()
    limits = dict(zip(harm.ARM_JOINTS, harm.joint_limits()))  # the pan clipped to ARM_PAN_RANGE_DEG
    followed = {link.mimic[0] for link in _arm_links() if link.mimic is not None}
    bodies = {"arm_base": base}
    for link in _arm_links():
        body = bodies[f"arm_{link.name}"] = ET.SubElement(bodies[f"arm_{link.parent}"], "body",
                                                          name=f"arm_{link.name}", pos=_fmt(*link.pos),
                                                          quat=_fmt(*link.quat))
        if link.mimic is not None:  # no servo: its own range, no damping, half its followed servo's armature (R8)
            (lo, hi), damping, armature = link.range_rad, 0.0, cfg.servo_armature / 2
        else:  # a servo's, its armature halved when a mimic joint shares it
            (lo, hi), servo = limits[link.joint], arm_servo(link.joint)
            damping = servo.stall_torque / servo.no_load_speed
            armature = cfg.servo_armature / (2 if link.joint in followed else 1)
        ET.SubElement(body, "joint", name=f"arm_{link.joint}", axis=_fmt(*link.axis), range=_fmt(lo, hi),
                      damping=_fmt(damping), armature=_fmt(armature))
        _inertial(body, link.inertial)
        for shape in P.ARM_COLLISION[link.name]:  # drawn only when the meshes aren't there
            _add_arm_primitive(body, shape, group="3" if meshes else "0")
    _add_arm_rest(bodies)
    if meshes:
        for link, mesh in _arm_visuals():
            ET.SubElement(bodies[f"arm_{link.name}"], "geom", type="mesh", mesh=f"arm_{mesh.name}",
                          pos=_fmt(*mesh.pos), quat=_fmt(*mesh.quat), group="2",
                          rgba=_SERVO_RGBA if mesh.name.startswith("sts3215") else _ARM_RGBA, **_NO_COLLISION)

    # The tool point (so101.site's gripperframe: on the twin jaws' mirror plane, midway across their claws and
    # CLAW_GRIP_DEPTH back from the fingertips) and the grasp point: the held item's centre, hexapod.arm.GRASP_OFFSET
    # on along the tool frame's z, the jaws' closing axis (as cad.arm.held_item_point). The offset is 0: both jaws
    # close on the item, so the grasp point is the tool point.
    link_name, pos, quat = so101.site(harm.TOOL_SITE)
    gripper = bodies[f"arm_{link_name}"]
    ET.SubElement(gripper, "site", name="arm_tool", pos=_fmt(*pos), quat=_fmt(*quat), size="0.004", rgba="0 1 0 1")
    closing = np.zeros(3)
    mujoco.mju_rotVecQuat(closing, np.array([0.0, 0.0, 1.0]), np.divide(quat, np.linalg.norm(quat)))
    grasp = np.add(pos, harm.GRASP_OFFSET * closing)
    ET.SubElement(gripper, "site", name="arm_grasp", pos=_fmt(*grasp), quat=_fmt(*quat), size="0.004",
                  rgba="1 0 1 1")

    # The wrist camera (so101.wrist_cam: the Gemini 336's RGB lens): MuJoCo's camera looks along its -z with +y up, the
    # lens frame's z the view and y down, so the lens quaternion is turned 180 degrees about its own x.
    link_name, pos, quat = so101.wrist_cam()
    flip = np.zeros(4)
    mujoco.mju_mulQuat(flip, np.divide(quat, np.linalg.norm(quat)), np.array([0.0, 1.0, 0.0, 0.0]))
    ET.SubElement(bodies[f"arm_{link_name}"], "camera", name="arm_wrist_cam", pos=_fmt(*pos), quat=_fmt(*flip),
                  fovy=_fmt(P.CAMERA_RGB_FOV_DEG[1]))


def _equality(root: ET.Element) -> ET.Element:
    """The model's one <equality> (made on first use): the arm's mimic joints and the item's grasp weld share it."""
    equality = root.find("equality")
    return equality if equality is not None else ET.SubElement(root, "equality")


def _add_arm_mimics(root: ET.Element, cfg: RobotConfig) -> None:
    """Each mimic link's joint held at its multiplier times the joint it follows (ruling R6): a joint equality named
    for it, MuJoCo's joint1 = polycoef[0] + polycoef[1] joint2 + ..., so "0 <mult> 0 0 0", its solref time constant two
    timesteps (MuJoCo's least) and critically damped."""
    for link in _arm_links():
        if link.mimic is not None:
            followed, mult = link.mimic
            ET.SubElement(_equality(root), "joint", name=f"arm_{link.joint}", joint1=f"arm_{link.joint}",
                          joint2=f"arm_{followed}", polycoef=_fmt(0, mult, 0, 0, 0), solref=_fmt(2 * cfg.timestep, 1))


def _add_arm_contacts(root: ET.Element, cfg: RobotConfig) -> None:
    """Contacts left out (spec D9): the torso (a crude ground shape; the CAD checks the arm's clearance to the body)
    and the payload block (a notional mass on top, where the stowed arm stands) with every arm body, and each pair of
    arm bodies that share a joint (hexapod.arm.adjacent: each with its parent, the arm base with the shoulder too, and
    two links one joint turns, the moving jaw and jaw B: their primitives overlap at their joints), and the wrist with
    each jaw link (hexapod.arm.WRIST_JAW_EXCLUDES: their boxes overlap, their meshes clear over the wrist roll's
    window; rulings S30, S31). Every other arm-arm and arm-leg pair collides (_ARM_COLLISION). One contact is added:
    the rest's explicit pair (REST_FACE on the upper arm, REST_SEAT on the forearm: ruling SR8), which the upper arm's
    and forearm's <exclude> doesn't touch (MuJoCo's excludes filter only the contype/conaffinity pairs)."""
    contact = ET.SubElement(root, "contact")
    links = so101.links()
    for link in links:
        for body in ("torso", "payload") if cfg.payload_mass > 0 else ("torso",):
            ET.SubElement(contact, "exclude", body1=body, body2=f"arm_{link.name}")
    for i, a in enumerate(links):
        for b in links[i + 1:]:
            if harm.adjacent(a.name, b.name):
                ET.SubElement(contact, "exclude", body1=f"arm_{a.name}", body2=f"arm_{b.name}")
    for a, b in harm.WRIST_JAW_EXCLUDES:
        ET.SubElement(contact, "exclude", body1=f"arm_{a}", body2=f"arm_{b}")
    ET.SubElement(contact, "pair", geom1=REST_FACE, geom2=REST_SEAT)


def _item_geom(cfg: RobotConfig) -> tuple[str, np.ndarray, float]:
    """cfg.arm_item_shape's geom: its MuJoCo type, its size (m: a box's half sizes; a cylinder's radius and half
    length) and its centre's height resting on the ground (m). The box is ARM_ITEM_SIZE; the can and the bottle
    (ARM_CARRY_CAN, ARM_CARRY_BOTTLE: diameter, length) lie on their side."""
    if cfg.arm_item_shape == "box":
        half = np.divide(P.ARM_ITEM_SIZE, 2 * _MM)
        return "box", half, float(half[2])
    diameter, length = {"can": P.ARM_CARRY_CAN, "bottle": P.ARM_CARRY_BOTTLE}[cfg.arm_item_shape]
    return "cylinder", np.divide([diameter, length], 2 * _MM), diameter / (2 * _MM)


def _add_item(world: ET.Element, root: ET.Element, cfg: RobotConfig) -> None:
    """The item (_item_geom), a free body resting on the ground at cfg.arm_item, unturned: a cylinder's geom is turned
    a quarter turn about y, so its axis (its z) runs along the body's x, the world's at spawn. Then the `grasp` weld
    from the gripper to it, off."""
    kind, size, rest_z = _item_geom(cfg)
    item = ET.SubElement(world, "body", name="item", pos=_fmt(*cfg.arm_item, rest_z))
    ET.SubElement(item, "freejoint", name="item")
    lying = {} if kind == "box" else {"quat": _fmt(math.cos(math.pi / 4), 0, math.sin(math.pi / 4), 0)}
    ET.SubElement(item, "geom", name="item", type=kind, size=_fmt(*size), mass=_fmt(cfg.arm_item_mass),
                  rgba=_ITEM_RGBA, **lying, **_ITEM_COLLISION)
    # No relpose: Simulation.set_grasp writes the item's pose relative to the gripper when it turns the weld on.
    ET.SubElement(_equality(root), "weld", name="grasp", body1=f"arm_{so101.site(harm.TOOL_SITE)[0]}", body2="item",
                  active="false")


def build_mjcf(cfg: RobotConfig, gait_params: GaitParams, terrain: str = "flat", seed: int = 0) -> str:
    if terrain not in TERRAINS:
        raise ValueError(f"terrain must be one of {TERRAINS}, got {terrain!r}")
    if cfg.mass_props is not None and cfg.mass_props.is_stale():
        warnings.warn("cad/out/mass_properties.json is out of date: rebuild the CAD "
                      "(python -m cad.build)", UserWarning, stacklevel=2)
    visuals = _usable_visuals(cfg)
    hide = {"group": "3"} if visuals is not None else {}  # the CAD's body is drawn in the torso box's place

    root = ET.Element("mujoco", model="hexapod")
    ET.SubElement(root, "compiler", angle="radian", autolimits="true")
    ET.SubElement(root, "option", timestep=_fmt(cfg.timestep), integrator="implicitfast")
    visual = ET.SubElement(root, "visual")
    ET.SubElement(visual, "headlight", ambient="0.4 0.4 0.4", diffuse="0.6 0.6 0.6",
                  specular="0.1 0.1 0.1")
    ET.SubElement(visual, "global", offwidth="1920", offheight="1080", azimuth="135", elevation="-25")
    ET.SubElement(visual, "quality", shadowsize="4096")
    _add_assets(root, cfg, terrain, seed, visuals)

    world = ET.SubElement(root, "worldbody")
    ET.SubElement(world, "light", pos="0 0 3", dir="0 0 -1", directional="true")
    if terrain == "flat":
        ET.SubElement(world, "geom", name="floor", type="plane", size="0 0 0.05",
                      material="grid", **_FLOOR_COLLISION)
    else:
        ET.SubElement(world, "geom", name="floor", type="hfield", hfield="terrain",
                      material="grid", **_FLOOR_COLLISION)
        # Flat ground beyond the bumpy patch (1 mm lower so the two never touch the robot at once).
        ET.SubElement(world, "geom", name="ground_beyond", type="plane", size="0 0 0.05",
                      pos="0 0 -0.001", material="grid", **_FLOOR_COLLISION)

    spawn_z = gait_params.body_height + SPAWN_CLEARANCE
    torso = ET.SubElement(world, "body", name="torso", pos=_fmt(0, 0, spawn_z))
    ET.SubElement(torso, "freejoint", name="root")
    mp = cfg.mass_props
    if mp is not None:
        # The CAD export supplies the torso mass, CoM and inertia; the box is collision only.
        _inertial(torso, mp.torso)
        ET.SubElement(torso, "geom", name="torso", type="box", size=_fmt(*mp.torso_box_half),
                      pos=_fmt(*mp.torso_box_center), density="0", rgba=_BODY_RGBA, **hide, **_ROBOT_COLLISION)
    else:
        half = (cfg.body_length / 2, cfg.body_width / 2, cfg.body_thickness / 2)
        ET.SubElement(torso, "geom", name="torso", type="box", size=_fmt(*half), density="0",
                      rgba=_BODY_RGBA, **hide, **_ROBOT_COLLISION)
        # Body core mass (frame, battery, electronics, payload) at the configured CoM.
        ET.SubElement(torso, "geom", name="torso_mass", type="box", size=_fmt(*half),
                      pos=_fmt(cfg.com_forward, -cfg.com_sideways, 0), mass=_fmt(cfg.body_core_mass()),
                      group="3", rgba="1 0 0 0.3", **_NO_COLLISION)
    if cfg.payload_mass > 0:
        # A child body so the payload's mass counts even when the torso has an explicit <inertial>.
        fwd, side, up = cfg.payload_centre()
        payload = ET.SubElement(torso, "body", name="payload")
        ET.SubElement(payload, "geom", name="payload", type="box",
                      size=_fmt(*(s / 2 for s in cfg.payload_size)), pos=_fmt(fwd, -side, up),
                      mass=_fmt(cfg.payload_mass), rgba=_PAYLOAD_RGBA, **_ROBOT_COLLISION)
    ET.SubElement(torso, "site", name="imu", size="0.01", rgba="0 1 0 1")
    track = tuple(v * _TRACK_ARM_ZOOM for v in _TRACK_POS) if cfg.arm else _TRACK_POS
    ET.SubElement(torso, "camera", name="track", mode="trackcom", pos=_fmt(*track), xyaxes="1 -1 0 0.4 0.4 1.2")
    if visuals is not None:  # the body and the arm base (fixed, in the torso's frame)
        for link in _cad_links(cfg):
            if link in ("base_link", "arm_base"):
                _add_cad_visuals(torso, visuals, link)
    for i, mount in enumerate(leg_mounts(cfg)):
        _add_leg(torso, cfg, mount, i, visuals)
    if cfg.arm:
        _add_arm(torso, cfg, visuals)
        _add_arm_mimics(root, cfg)
        _add_arm_contacts(root, cfg)
    if cfg.arm_item is not None:
        _add_item(world, root, cfg)

    actuator = ET.SubElement(root, "actuator")
    sensor = ET.SubElement(root, "sensor")
    ET.SubElement(sensor, "framequat", name="imu_quat", objtype="site", objname="imu")
    ET.SubElement(sensor, "gyro", name="imu_gyro", site="imu")
    ET.SubElement(sensor, "accelerometer", name="imu_acc", site="imu")
    ranges = cfg.joint_ranges_deg()
    for mount in leg_mounts(cfg):
        for j, (jname, servo) in enumerate(zip(JOINT_NAMES, cfg.servos())):
            lo, hi = ranges[j]
            _add_servo(actuator, sensor, f"{mount.name}_{jname}", servo, math.radians(lo), math.radians(hi), cfg)
    if cfg.arm:
        for name, (lo, hi) in zip(harm.ACTUATORS, harm.joint_limits()):
            _add_servo(actuator, sensor, name, arm_servo(name.removeprefix("arm_")), lo, hi, cfg)

    # Standing on the neutral stance, the arm stowed (its mimic joints where their joints put them, after the six:
    # links() lists jaw B last, so MuJoCo's depth-first body order puts its joint after theirs), the item resting where
    # it was put, unturned.
    pose = stand_pose(cfg, gait_params)
    stow = [*harm.stow_pose()] if cfg.arm else []
    arm = [*stow, *harm.mimic_angles(stow)] if cfg.arm else []
    item = [] if cfg.arm_item is None else [*cfg.arm_item, _item_geom(cfg)[2], 1, 0, 0, 0]
    keyframe = ET.SubElement(root, "keyframe")
    ET.SubElement(keyframe, "key", name="stand", qpos=_fmt(0, 0, spawn_z, 1, 0, 0, 0, *pose, *arm, *item),
                  ctrl=_fmt(*pose, *stow))

    ET.indent(root)
    return ET.tostring(root, encoding="unicode")


def load_model(cfg: RobotConfig = RobotConfig(), gait_params: GaitParams | None = None,
               terrain: str = "flat", seed: int = 0) -> mujoco.MjModel:
    gait_params = gait_params if gait_params is not None else GaitParams()
    return mujoco.MjModel.from_xml_string(build_mjcf(cfg, gait_params, terrain, seed))
